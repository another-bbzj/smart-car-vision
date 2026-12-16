/*
 * Tools/ring_lab/controller.c
 *
 * Host wrapper around the REAL STM32F407 C99 control stack:
 *   Proto_Vision.c + Proto_VisionStatus.c + Track_Fsm.c + Task_Fsm.c + Pid.c
 *
 * Strictly NO ground-truth pose or map data ever enters this module.
 * All vision observations arrive as raw big-endian TYPE=1 / HELLO UART bytes
 * parsed by CarVision_Feed(), and STATUS frames are encoded by VisionStatus_Encode().
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "Board_Config.h"
#include "Drv_Encoder.h"
#include "Pid.h"
#include "Proto_Vision.h"
#include "Proto_VisionStatus.h"
#include "Task_Fsm.h"
#include "Track_Fsm.h"

#ifdef _WIN32
#define RING_API __declspec(dllexport)
#else
#define RING_API __attribute__((visibility("default")))
#endif

typedef struct {
    Car_Core car;
    TrackState track;
    CarVision vision;
    uint16_t status_seq;
    uint8_t motion_epoch;
    uint8_t started;
    float last_gyro_rad_s;
    uint8_t last_gyro_ok;
    uint8_t last_pwm_sat;
} RingController;

typedef struct {
    float target_rpm;
    float turn_pwm;
    float pwm_left;
    float pwm_right;
    float omega_ref;
    float omega_gyro;
    float speed_cmd;
    float yaw_rad;
    float odom_m;
    float curve_cmd;
    float v_meas_mps;
    uint32_t accepted_frames;
    uint32_t rejected_frames;
    uint32_t bad_frames;
    uint16_t last_seq;
    uint16_t lookahead_px;
    uint16_t ring_lookahead_px;
    uint8_t phase;
    uint8_t ring_active;
    uint8_t pwm_sat;
    uint8_t curve_estimated;
    uint8_t have_obs;
    uint8_t obs_element;
    uint8_t last_reject;
    uint8_t motion_epoch;
    uint8_t car_state;
    uint8_t fault;
    uint8_t ring_failsafe;
} RingCtrlStepOut;

static RingController g_ctrl;

static int16_t clamp_i16_f(float v)
{
    if (!isfinite(v)) return 0;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)(v >= 0.0f ? (v + 0.5f) : (v - 0.5f));
}

static int32_t clamp_i32_f(float v)
{
    if (!isfinite(v)) return 0;
    if (v > 2147483520.0f) return 2147483520;
    if (v < -2147483520.0f) return -2147483520;
    return (int32_t)(v >= 0.0f ? (v + 0.5f) : (v - 0.5f));
}

RING_API void ring_ctrl_reset(float cruise_rpm, float ring_rpm, uint8_t lap,
                              uint16_t lookahead_px, uint16_t ring_lookahead_px,
                              uint8_t pure_stanley)
{
    TrackLapProfile lp;
    TrackRingParams rp;
    TrackNavParams np;

    memset(&g_ctrl, 0, sizeof(g_ctrl));
    Car_Init(&g_ctrl.car);
    CarVision_Init(&g_ctrl.vision);
    Track_StartAtLap(&g_ctrl.track, cruise_rpm, lap ? lap : 1U);

    Track_LapDefaults(&lp);
    lp.lap1_rpm = (uint16_t)Track_ClampRpm(cruise_rpm);
    lp.lap2_rpm = (uint16_t)Track_ClampRpm(cruise_rpm);
    lp.lap1_ring_rpm = (uint16_t)Track_ClampRpm(ring_rpm > 0.0f ? ring_rpm : cruise_rpm);
    lp.lap2_ring_rpm = lp.lap1_ring_rpm;
    if (lookahead_px > 0U) {
        lp.lap1_lookahead_px = lookahead_px;
        lp.lap2_lookahead_px = lookahead_px;
    }
    if (ring_lookahead_px > 0U) {
        lp.lap1_ring_lookahead_px = ring_lookahead_px;
        lp.lap2_ring_lookahead_px = ring_lookahead_px;
    }
    Track_SetLapProfile(&g_ctrl.track, &lp);

    Track_RingDefaults(&rp);
    rp.rpm = lp.lap1_ring_rpm;
    rp.rpm_lap2 = lp.lap2_ring_rpm;
    Track_SetRingParams(&g_ctrl.track, &rp);
    Track_SetRingParamsLap2(&g_ctrl.track, &rp);

    Track_NavDefaults(&np);
    np.pure_stanley_enable = pure_stanley ? 1U : 0U;
    /* Keep constant approach speed profile during ring lab unless ring_rpm/decel triggers */
    Track_SetNavParams(&g_ctrl.track, &np);
    Track_SetNavParamsLap2(&g_ctrl.track, &np);

    g_ctrl.motion_epoch = 1U;
    g_ctrl.status_seq = 0U;
    g_ctrl.started = 0U;
}

/* Simulation-only menu overrides. Flash and the production defaults are untouched. */
RING_API int ring_ctrl_gains(float *g, int apply)
{
    TrackState *t = &g_ctrl.track;
    if (!g || g_ctrl.started) return 0;
    if (apply) {
        for (int i=0; i<6; ++i)
            if (!isfinite(g[i]) || g[i]<0 || g[i]>500) return 0;
        Car_ApplySpeedPidLive(&g_ctrl.car, g[0], g[1], g[2]);
        t->yaw_kp = g[3];
        t->yaw_ki = g[4];
        t->nav.gyro_kd_x100 = (uint16_t)lroundf(g[5]*100);
        t->ring.yaw_kp_x100 = (uint32_t)lroundf(g[3]*100);
        t->ring.yaw_ki_x100 = (uint16_t)lroundf(g[4]*100);
        t->ring.gyro_kd_x100 = t->nav.gyro_kd_x100;
    }
    g[0]=g_ctrl.car.pid_avg.kp; g[1]=g_ctrl.car.pid_avg.ki; g[2]=g_ctrl.car.pid_avg.kd;
    g[3]=t->yaw_kp; g[4]=t->yaw_ki; g[5]=t->nav.gyro_kd_x100*0.01f;
    g[6]=t->ring.yaw_kp_x100*0.01f; g[7]=t->ring.yaw_ki_x100*0.01f; g[8]=t->ring.gyro_kd_x100*0.01f;
    g[9]=t->profile.lap1_rpm; g[10]=t->profile.lap1_ring_rpm;
    return 1;
}

RING_API void ring_ctrl_set_curve_slow(uint8_t enable)
{
    g_ctrl.track.nav.curve_slow_enable = enable ? 1U : 0U;
    g_ctrl.track.nav_lap2.curve_slow_enable = enable ? 1U : 0U;
}

RING_API void ring_ctrl_feed_bytes(const uint8_t *bytes, uint32_t len, uint32_t now_ms)
{
    uint32_t i;
    uint8_t allow_hello = (g_ctrl.car.state == CAR_STOP) ? 1U : 0U;
    if (!bytes) return;
    for (i = 0U; i < len; ++i) {
        CarVision_Feed(&g_ctrl.vision, bytes[i], now_ms, allow_hello);
    }
}

RING_API int ring_ctrl_start_race(void)
{
    int ok = Car_StartRace(&g_ctrl.car);
    if (ok) {
        g_ctrl.started = 1U;
    }
    return ok;
}

RING_API void ring_ctrl_step(float dl_m, float dr_m, int32_t enc_dl, int32_t enc_dr,
                             float dt_s, float gyro_rad_s, uint8_t gyro_ok,
                             uint8_t stationary, uint32_t now_ms,
                             RingCtrlStepOut *out)
{
    CarVisionObservation obs;
    uint8_t have_obs;
    TrackDrive drive;
    uint32_t dt_us;
    uint8_t pwm_sat = 0U;

    memset(&obs, 0, sizeof(obs));
    have_obs = CarVision_GetObservation(&g_ctrl.vision, now_ms, &obs);

    drive = Track_Step(&g_ctrl.track, have_obs ? &obs : NULL,
                       dl_m, dr_m, dt_s, gyro_rad_s, gyro_ok, stationary, now_ms);

    if (g_ctrl.car.state == CAR_RUN) {
        if (g_ctrl.track.phase == TRACK_SEGMENT_FINISHED ||
            g_ctrl.track.phase == TRACK_SEGMENT_FAULT) {
            Car_LocalStop(&g_ctrl.car);
        } else {
            Car_RaceDirect(&g_ctrl.car, drive.target_rpm, drive.turn_pwm, drive.rpm);
        }
    }

    dt_us = (uint32_t)(dt_s * 1000000.0f + 0.5f);
    if (dt_us < TASK_MIN_CONTROL_US) dt_us = TASK_MIN_CONTROL_US;
    if (dt_us > TASK_MAX_CONTROL_US) dt_us = TASK_MAX_CONTROL_US;
    Car_TickDt(&g_ctrl.car, enc_dl, enc_dr, dt_us);

    if (fabsf(g_ctrl.track.turn_pwm) >= TRACK_GYRO_PWM_LIMIT - 1.0f ||
        fabsf(g_ctrl.car.output[0]) >= BOARD_PWM_LIMIT - 1.0f ||
        fabsf(g_ctrl.car.output[1]) >= BOARD_PWM_LIMIT - 1.0f) {
        pwm_sat = 1U;
    }
    g_ctrl.last_gyro_rad_s = gyro_rad_s;
    g_ctrl.last_gyro_ok = gyro_ok ? 1U : 0U;
    g_ctrl.last_pwm_sat = pwm_sat;

    if (out) {
        out->target_rpm = drive.target_rpm;
        out->turn_pwm = drive.turn_pwm;
        out->pwm_left = g_ctrl.car.output[0];
        out->pwm_right = g_ctrl.car.output[1];
        out->omega_ref = g_ctrl.track.omega_ref;
        out->omega_gyro = g_ctrl.track.omega_gyro;
        out->speed_cmd = g_ctrl.track.speed_cmd;
        out->yaw_rad = g_ctrl.track.yaw;
        out->odom_m = g_ctrl.track.distance;
        out->curve_cmd = g_ctrl.track.curve_cmd;
        out->v_meas_mps = g_ctrl.track.v_meas_mps;
        out->accepted_frames = g_ctrl.vision.accepted_frames;
        out->rejected_frames = g_ctrl.vision.rejected_frames;
        out->bad_frames = g_ctrl.vision.bad_frames;
        out->last_seq = g_ctrl.track.last_sequence;
        out->lookahead_px = (g_ctrl.track.lap >= 2U)
            ? g_ctrl.track.profile.lap2_lookahead_px
            : g_ctrl.track.profile.lap1_lookahead_px;
        out->ring_lookahead_px = (g_ctrl.track.lap >= 2U)
            ? g_ctrl.track.profile.lap2_ring_lookahead_px
            : g_ctrl.track.profile.lap1_ring_lookahead_px;
        out->phase = (uint8_t)g_ctrl.track.phase;
        out->ring_active = g_ctrl.track.ring_active;
        out->pwm_sat = pwm_sat;
        out->curve_estimated = g_ctrl.track.curve_estimated;
        out->have_obs = have_obs;
        out->obs_element = have_obs ? obs.element : 0U;
        out->last_reject = g_ctrl.vision.last_reject;
        out->motion_epoch = g_ctrl.motion_epoch;
        out->car_state = g_ctrl.car.state;
        out->fault = g_ctrl.car.fault;
        out->ring_failsafe = g_ctrl.track.ring_failsafe;
    }
}

RING_API uint16_t ring_ctrl_encode_status(uint32_t now_ms, uint8_t *out_buf, uint16_t buf_cap)
{
    VisionStatus s;
    CarVisionObservation obs;
    const float mps_per_rpm = 6.2831853f * TRACK_RADIUS_M / 60.0f;
    float v_mmps;

    if (!out_buf || buf_cap < VISION_STATUS_V5_FRAME_SIZE) return 0U;
    memset(&s, 0, sizeof(s));
    s.state = g_ctrl.car.state;
    s.fault = g_ctrl.car.fault;
    s.flags = 0U;
    if (g_ctrl.car.state == CAR_STOP) s.flags |= VISION_STATUS_FLAG_ALLOW_HELLO;
    if (g_ctrl.vision.session_valid) s.flags |= VISION_STATUS_FLAG_SESSION_VALID;
    if (CarVision_GetObservation(&g_ctrl.vision, now_ms, &obs)) {
        s.flags |= VISION_STATUS_FLAG_OBS_FRESH;
        s.obs_age_ms = (uint16_t)(now_ms - obs.received_ms + obs.processing_age_ms);
    } else {
        s.obs_age_ms = 0xFFFFU;
    }
    if (g_ctrl.car.motion == CAR_MOTION_RACE) s.flags |= VISION_STATUS_FLAG_AUTONOMOUS;
    if (CarVision_LinkAlive(&g_ctrl.vision, now_ms)) s.flags |= VISION_STATUS_FLAG_LINK_ALIVE;

    s.reject = g_ctrl.vision.last_reject;
    s.bound_session = g_ctrl.vision.session_valid ? g_ctrl.vision.session : 0U;
    s.accepted = g_ctrl.vision.accepted_frames;
    s.rejected = g_ctrl.vision.rejected_frames;
    s.bad = g_ctrl.vision.bad_frames;
    s.uptime_ms = now_ms;
    v_mmps = 0.5f * (g_ctrl.car.speed[0] + g_ctrl.car.speed[1]) * mps_per_rpm * 1000.0f;
    if (!isfinite(v_mmps) || fabsf(v_mmps) < 1.0f) {
        v_mmps = g_ctrl.track.v_meas_mps * 1000.0f;
    }
    s.speed_mmps = clamp_i16_f(v_mmps);
    s.lap = g_ctrl.track.lap;
    s.tile_mask = 0U;
    s.odom_mm = clamp_i32_f(g_ctrl.track.distance * 1000.0f);
    s.lap1_lookahead_px = g_ctrl.track.profile.lap1_lookahead_px;
    s.lap1_ring_lookahead_px = g_ctrl.track.profile.lap1_ring_lookahead_px;
    s.lap2_lookahead_px = g_ctrl.track.profile.lap2_lookahead_px;
    s.lap2_ring_lookahead_px = g_ctrl.track.profile.lap2_ring_lookahead_px;
    s.sudoku_lookahead_px = g_ctrl.track.profile.sudoku_lookahead_px;
    s.active_flags = g_ctrl.track.ring_active ? VISION_STATUS_ACTIVE_RING : 0U;
    s.seq = g_ctrl.status_seq++;

    s.motion_flags = 0U;
    if (isfinite(g_ctrl.track.yaw) && fabsf(g_ctrl.track.yaw) <= 2000.0f) {
        s.yaw_mrad = clamp_i32_f(g_ctrl.track.yaw * 1000.0f);
        s.motion_flags |= VISION_STATUS_MOTION_YAW_VALID;
    }
    if (g_ctrl.last_gyro_ok && isfinite(g_ctrl.last_gyro_rad_s) && fabsf(g_ctrl.last_gyro_rad_s) <= 32.0f) {
        s.gyro_mrad_s = clamp_i16_f(g_ctrl.last_gyro_rad_s * 1000.0f);
        s.motion_flags |= VISION_STATUS_MOTION_GYRO_FRESH;
    }
    if (isfinite(g_ctrl.track.distance) && fabsf(g_ctrl.track.distance) <= 2000000.0f) {
        s.motion_flags |= VISION_STATUS_MOTION_ODOM_VALID;
    }
    if (g_ctrl.last_pwm_sat) {
        s.motion_flags |= VISION_STATUS_MOTION_PWM_SAT;
    }
    s.motion_epoch = g_ctrl.motion_epoch;
    s.omega_ref_mrad_s = isfinite(g_ctrl.track.omega_ref)
        ? clamp_i16_f(g_ctrl.track.omega_ref * 1000.0f) : 0;
    s.speed_cmd_mmps = isfinite(g_ctrl.track.speed_cmd)
        ? clamp_i16_f(g_ctrl.track.speed_cmd * 1000.0f) : 0;

    return VisionStatus_EncodeV5(&s, out_buf);
}
