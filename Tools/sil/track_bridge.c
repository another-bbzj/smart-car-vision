/*
 * Host build of the real STM32 Track_Fsm control code for closed-loop SIL.
 * Not part of the firmware project.
 */
#include "Track_Fsm.h"
#include "Proto_Vision.h"
#include <math.h>

static TrackState tr;

void sil_start(float rpm)
{
    Track_StartWithRpm(&tr, rpm);
}

void sil_config(float cruise_rpm, float lookahead_px, float ay_mps2, float decel_mps2,
                float accel_mps2, float min_v_mps, float k_psi, float k_y,
                float ff_gain, float heading_kp, float curve_limit_inv_m,
                float omega_limit_rad_s, float yaw_kp, float yaw_ki,
                float yaw_kd_x100, float corner_max_mps)
{
    TrackLapProfile lp;
    TrackNavParams nav, nav2;
    TrackCurveParams slots[TRACK_SLOT_COUNT];
    unsigned s;

    Track_LapDefaults(&lp);
    lp.lap1_rpm = (uint16_t)(cruise_rpm + 0.5f);
    lp.lap2_rpm = lp.lap1_rpm;
    lp.lap1_ring_rpm = lp.lap1_rpm;
    lp.lap2_ring_rpm = lp.lap1_rpm;
    lp.sudoku_rpm = lp.lap1_rpm;
    lp.yellow_rpm = lp.lap1_rpm;
    lp.lap1_lookahead_px = (uint16_t)(lookahead_px + 0.5f);
    lp.lap2_lookahead_px = lp.lap1_lookahead_px;
    lp.lap1_ring_lookahead_px = (uint16_t)(lookahead_px + 0.5f);
    lp.lap2_ring_lookahead_px = lp.lap1_ring_lookahead_px;
    Track_SetLapProfile(&tr, &lp);

    Track_NavDefaults(&nav);
    nav.ay_max_x100 = (uint16_t)(ay_mps2 * 100.0f + 0.5f);
    nav.decel_x100 = (uint16_t)(decel_mps2 * 100.0f + 0.5f);
    nav.accel_x100 = (uint16_t)(accel_mps2 * 100.0f + 0.5f);
    nav.curve_min_outer_rpm = (uint16_t)(min_v_mps * 293.83f + 0.5f);
    nav.k_psi_x100 = (uint32_t)(k_psi * 100.0f + 0.5f);
    nav.k_y_x100 = (uint16_t)(k_y * 100.0f + 0.5f);
    nav.ff_gain_x100 = (uint16_t)(ff_gain * 100.0f + 0.5f);
    nav.heading_kp_x100 = (uint32_t)(heading_kp * 100.0f + 0.5f);
    nav.curve_slow_enable = 1U;
    nav.err_slow_pct = 100U;
    nav.curve_max_outer_rpm = (uint16_t)(corner_max_mps * 293.83f + 0.5f);
    Track_SetNavParams(&tr, &nav);
    nav2 = nav;
    Track_SetNavParamsLap2(&tr, &nav2);

    for (s = 0U; s < TRACK_SLOT_COUNT; ++s)
    {
        Track_CurveDefaults(&slots[s]);
        slots[s].curve_limit_milli = (uint16_t)(curve_limit_inv_m * 1000.0f + 0.5f);
        slots[s].omega_limit_milli = (uint16_t)(omega_limit_rad_s * 1000.0f + 0.5f);
    }
    Track_SetCurveSlots(&tr, slots);

    tr.yaw_enable = 1U;
    tr.yaw_kp = yaw_kp;
    tr.yaw_ki = yaw_ki;
    tr.yaw_kp_lap2 = yaw_kp;
    tr.yaw_ki_lap2 = yaw_ki;
    /* 陀螺 Kd 在 nav/ring 内，nav.gyro_kd 已由默认值设置；用 0 表示保持默认。 */
    if (yaw_kd_x100 >= 0.0f)
    {
        tr.nav.gyro_kd_x100 = (uint32_t)(yaw_kd_x100 + 0.5f);
    }
}

void sil_step(float lateral_m, float heading_rad, float k_near, float k_far,
              float k_track, int far_valid, int vision_valid,
              float gyro, float dt, float dl, float dr, unsigned now_ms,
              float *out_rpm, float *out_omega, float *out_speed_cmd,
              float *out_curve_cmd, float *out_curve_track, float *out_turn_pwm)
{
    static uint16_t seq;
    TrackDrive cmd;
    CarVisionObservation o;

    if (vision_valid)
    {
        o.received_ms = now_ms;
        o.session = 1U;
        o.sequence = ++seq;
        o.processing_age_ms = 20U;
        o.valid_mask = VISION_LATERAL_VALID | VISION_HEADING_VALID |
                       VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
        if (far_valid)
        {
            o.valid_mask |= VISION_FAR_CURVATURE_VALID;
        }
        o.lateral_m = lateral_m;
        o.heading_rad = heading_rad;
        o.curvature_inv_m = k_near;
        o.track_curvature_inv_m = k_track;
        o.far_curvature_inv_m = far_valid ? k_far : 0.0f;
        o.distance_m = 0.0f;
        o.confidence = 1.0f;
        o.element = VISION_ELEMENT_NONE;
        o.tag_id = 255U;
        cmd = Track_Step(&tr, &o, dl, dr, dt, gyro, 1U, 0U, now_ms);
    }
    else
    {
        cmd = Track_Step(&tr, NULL, dl, dr, dt, gyro, 1U, 0U, now_ms);
    }

    *out_rpm = cmd.target_rpm;
    *out_omega = tr.omega_ref;
    *out_speed_cmd = tr.speed_cmd;
    *out_curve_cmd = tr.curve_cmd;
    *out_curve_track = tr.curve_track;
    *out_turn_pwm = tr.turn_pwm;
}
