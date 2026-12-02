/*
 * ============================================================================
 * 文件名称：Track_Fsm.c
 * ============================================================================
 * 模块功能：轻量化巡线状态机与陀螺角速度环（直出差速 PWM）。
 *
 *   单拍数据流（5 ms）：
 *     1. 航向融合（85% 陀螺 + 15% 轮速差）与里程累计；
 *     2. 视觉观测更新（纯跟踪曲率硬限幅直通，无三档低通滤波/斜率延迟）；
 *     3. 赛段状态机（TRACK / GAP / BYPASS / RED / FINISHED / FAULT）；
 *     4. 恒定巡航线速度（无弯道/环岛/十字主动减速，避免内轮停转内切）；
 *     5. 陀螺 Z 轴角速度环（运动学前馈 + P + 轻 I + 测量微分阻尼）
 *        直出差速 turn_pwm，与平均速度 PI 解耦混控。
 * ============================================================================
 */
#include "Track_Fsm.h"
#include "Board_Config.h"
#include <math.h>
#include <string.h>

static float limit(float x, float bound)
{
    return fmaxf(-bound, fminf(bound, x));
}

static uint16_t clamp_u16(uint16_t val, uint16_t lo, uint16_t hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

static void ensure_nav_init(TrackState *r)
{
    if (r->nav.ay_max_x100 == 0U)
    {
        Track_NavDefaults(&r->nav);
    }
}

static float curve_limit_inv_m(const TrackState *r)
{
    const uint16_t milli = r->curve.curve_limit_milli;
    return (milli >= TRACK_CURVE_LIMIT_MIN_MILLI && milli <= TRACK_CURVE_LIMIT_MAX_MILLI)
         ? (float)milli * 0.001f : TRACK_CURVE_LIMIT_INV_M;
}

static float omega_limit_rad_s(const TrackState *r)
{
    const uint16_t milli = r->curve.omega_limit_milli;
    return (milli >= TRACK_OMEGA_LIMIT_MIN_MILLI && milli <= TRACK_OMEGA_LIMIT_MAX_MILLI)
         ? (float)milli * 0.001f : TRACK_YAW_COMMAND_LIMIT;
}

static void reset_gyro_loop(TrackState *r)
{
    r->yaw_integral = 0.0f;
    r->gyro_deriv = 0.0f;
    r->gyro_d_init = 0U;
    r->turn_pwm = 0.0f;
    r->omega_ref = 0.0f;
    r->omega_cmd = 0.0f;
    r->speed_cmd = 0.0f;
    r->heading_err = 0.0f;
    r->anchor_valid = 0U;
}

static void history_push(TrackState *r)
{
    unsigned idx = r->hist_idx;

    r->yaw_hist[idx] = r->yaw;
    r->dist_hist[idx] = r->distance;
    idx++;
    if (idx >= TRACK_YAW_HIST_LEN) idx = 0U;
    r->hist_idx = (uint8_t)idx;
    if (r->hist_fill < TRACK_YAW_HIST_LEN) r->hist_fill++;
}

static void anchor_from_history(TrackState *r, uint16_t age_ms)
{
    uint32_t delay_ms;
    unsigned delay_ticks;
    unsigned past_idx;

    ensure_nav_init(r);
    delay_ms = (uint32_t)age_ms + (uint32_t)r->nav.vision_lag_ms;
    delay_ticks = (unsigned)((delay_ms + 2U) / 5U);

    if (r->hist_fill == 0U)
    {
        r->anchor_yaw = r->yaw;
        r->anchor_dist = r->distance;
        r->anchor_valid = 1U;
        return;
    }
    if (delay_ticks >= (unsigned)r->hist_fill)
    {
        delay_ticks = (unsigned)r->hist_fill - 1U;
    }
    past_idx = ((unsigned)r->hist_idx + TRACK_YAW_HIST_LEN - 1U - delay_ticks) % TRACK_YAW_HIST_LEN;
    r->anchor_yaw = r->yaw_hist[past_idx];
    r->anchor_dist = r->dist_hist[past_idx];
    r->anchor_valid = 1U;
}

void Track_Start(TrackState *r)
{
    memset(r, 0, sizeof(*r));
    r->lap = 1U;
    r->target_rpm = TRACK_MPS_TO_RPM(0.55f);
    r->last_gap = r->last_action = -100.0f;
    Track_CurveDefaults(&r->curve);
    Track_NavDefaults(&r->nav);
    r->yaw_kp = TRACK_YAW_KP;
    r->yaw_ki = TRACK_YAW_KI;
    r->yaw_enable = 1U;
}

void Track_SetNavParams(TrackState *r, const TrackNavParams *p)
{
    if (!r || !p) return;
    if (p->ay_max_x100 == 0U)
    {
        Track_NavDefaults(&r->nav);
        return;
    }
    r->nav.stanley_enable  = p->stanley_enable ? 1U : 0U;
    r->nav.vision_lag_ms   = (uint8_t)clamp_u16(p->vision_lag_ms, 0U, 80U);
    r->nav.gyro_kd_x100    = clamp_u16(p->gyro_kd_x100, 0U, 10000U);
    r->nav.k_psi_x100      = clamp_u16(p->k_psi_x100, 0U, 2000U);
    r->nav.k_y_x100        = clamp_u16(p->k_y_x100, 0U, 1500U);
    r->nav.ff_gain_x100    = clamp_u16(p->ff_gain_x100, 0U, 200U);
    r->nav.vis_alpha_x100  = clamp_u16(p->vis_alpha_x100, 5U, 100U);
    r->nav.v0_x100         = clamp_u16(p->v0_x100, 5U, 100U);
    r->nav.ay_max_x100     = clamp_u16(p->ay_max_x100, 50U, 600U);
    r->nav.heading_kp_x100 = clamp_u16(p->heading_kp_x100, 0U, 2000U);
    r->nav.decel_x100        = clamp_u16(p->decel_x100, 50U, 1000U);
    r->nav.accel_x100        = clamp_u16(p->accel_x100, 50U, 1000U);
    r->nav.curve_slow_enable = p->curve_slow_enable ? 1U : 0U;
    if (p->err_slow_pct == 0U) r->nav.err_slow_pct = 0U;
    else if (p->err_slow_pct <= 45U) r->nav.err_slow_pct = 30U;
    else if (p->err_slow_pct <= 80U) r->nav.err_slow_pct = 60U;
    else r->nav.err_slow_pct = 100U;
    r->nav.curve_min_v_x100  = clamp_u16(p->curve_min_v_x100 ? p->curve_min_v_x100 : 20U, 20U, 95U);
}

void Track_SetCurveParams(TrackState *r, const TrackCurveParams *p)
{
    if (!r || !p) return;
    if (p->curve_limit_milli < TRACK_CURVE_LIMIT_MIN_MILLI ||
        p->curve_limit_milli > TRACK_CURVE_LIMIT_MAX_MILLI ||
        p->omega_limit_milli < TRACK_OMEGA_LIMIT_MIN_MILLI ||
        p->omega_limit_milli > TRACK_OMEGA_LIMIT_MAX_MILLI)
    {
        Track_CurveDefaults(&r->curve);
        return;
    }
    Track_CurveDefaults(&r->curve);
    r->curve.curve_limit_milli = p->curve_limit_milli;
    r->curve.omega_limit_milli = p->omega_limit_milli;
}

float Track_ClampRpm(float target_rpm)
{
    float hi = fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);

    if (!isfinite(target_rpm)) return (float)TRACK_DEFAULT_RPM;
    if (target_rpm < (float)TRACK_MIN_RPM) return (float)TRACK_MIN_RPM;
    if (target_rpm > hi) return hi;
    return target_rpm;
}

void Track_StartWithRpm(TrackState *r, float target_rpm)
{
    Track_Start(r);
    r->target_rpm = Track_ClampRpm(target_rpm);
}

static void enter(TrackState *r, TrackPhase phase, uint32_t now)
{
    r->phase = phase;
    r->entry = r->distance;
    r->entry_yaw = r->yaw;
    r->offset = 0.0f;
    r->entered_ms = now;
    r->last_road_ms = now;
    r->last_curve_ms = now;
    r->clear_frames = 0U;
    r->anchor_valid = 0U;
    r->heading_err = 0.0f;
    r->est_pose_valid = 0U;
    r->speed_ramp_init = 0U;
}

/*
 * 陀螺 Z 轴角速度环（直出差速 PWM，左减右加）：
 *   1) 运动学前馈 FF·ω_ref：零延迟响应，陀螺离线或旁路时仍能准确转向；
 *   2) 比例项 (Kp·100)·(ω_ref - gyro)：快速跟踪角速度并抵抗万向轮侧滑扰动；
 *   3) 轻积分项 ∫(Ki·100)·e·dt：消除左右电机/轮径不对称；转向反向时立即清零，
 *      防止 S 弯和进出环岛出现积分拖尾；输出饱和时条件抗饱和冻结；
 *   4) 测量微分阻尼 -Kd_pwm·d(gyro)/dt（15 ms 低通）：无设定点冲击，强力抑制
 *      高 RPM 画龙和万向轮翻转甩尾。
 */
static float gyro_turn_pwm(TrackState *r, float ref_raw, float gyro,
                           uint8_t gyro_ok, float v, float dt)
{
    float cap = omega_limit_rad_s(r);
    float ref = limit(ref_raw, cap);
    float pwm_ff = TRACK_GYRO_FF_PWM * ref;
    float e, raw_d, d_alpha, kp_pwm, ki_pwm, p_term, d_term, integ, raw_pwm, out_pwm;

    if (!(dt > 0.0f)) dt = 0.005f;
    r->omega_ref = ref;
    r->omega_gyro = (gyro_ok && isfinite(gyro)) ? gyro : 0.0f;

    if (!r->yaw_enable || !gyro_ok || !isfinite(gyro) || v < TRACK_YAW_MIN_SPEED_MPS)
    {
        r->yaw_integral = 0.0f;
        r->gyro_deriv = 0.0f;
        r->gyro_last = r->omega_gyro;
        r->gyro_d_init = 0U;
        out_pwm = limit(pwm_ff, TRACK_GYRO_PWM_LIMIT);
        r->turn_pwm = out_pwm;
        r->omega_cmd = out_pwm / TRACK_GYRO_FF_PWM;
        return out_pwm;
    }

    e = ref - gyro;

    /* 期望转向方向翻转时清积分，S 弯切换无历史拖尾。 */
    if (ref * r->yaw_integral < 0.0f)
    {
        r->yaw_integral = 0.0f;
    }

    raw_d = r->gyro_d_init ? ((gyro - r->gyro_last) / dt) : 0.0f;
    r->gyro_last = gyro;
    r->gyro_d_init = 1U;
    d_alpha = dt / (TRACK_GYRO_D_TAU_S + dt);
    r->gyro_deriv += d_alpha * (raw_d - r->gyro_deriv);

    ensure_nav_init(r);
    kp_pwm = r->yaw_kp * TRACK_GYRO_PWM_SCALE;
    ki_pwm = r->yaw_ki * TRACK_GYRO_PWM_SCALE;
    p_term = kp_pwm * e;
    d_term = -((float)r->nav.gyro_kd_x100 * 0.01f) * r->gyro_deriv;
    integ = limit(r->yaw_integral + ki_pwm * e * dt, TRACK_GYRO_I_LIMIT_PWM);

    raw_pwm = pwm_ff + p_term + integ + d_term;
    out_pwm = limit(raw_pwm, TRACK_GYRO_PWM_LIMIT);

    if (raw_pwm != out_pwm && e * out_pwm > 0.0f)
    {
        out_pwm = limit(pwm_ff + p_term + r->yaw_integral + d_term, TRACK_GYRO_PWM_LIMIT);
    }
    else
    {
        r->yaw_integral = integ;
    }

    r->turn_pwm = out_pwm;
    r->omega_cmd = out_pwm / TRACK_GYRO_FF_PWM;
    return out_pwm;
}

/* 汇总解耦输出（target_rpm + turn_pwm）与运动学等效左右轮目标 rpm。 */
static TrackDrive make_drive(TrackState *r, float v, float omega_ref,
                             float gyro, uint8_t gyro_ok, float dt)
{
    TrackDrive out;
    float factor = 60.0f / (6.2831853f * TRACK_RADIUS_M);
    float half, peak;

    r->speed_cmd = v;
    out.turn_pwm = gyro_turn_pwm(r, omega_ref, gyro, gyro_ok, v, dt);

    out.target_rpm = v * factor;
    if (out.target_rpm > BOARD_RPM_LIMIT) out.target_rpm = BOARD_RPM_LIMIT;
    if (out.target_rpm < -BOARD_RPM_LIMIT) out.target_rpm = -BOARD_RPM_LIMIT;

    /* 运动学等效左右轮 rpm（内轮不反转 + 等比限幅），用于旧仿真/单测及参考显示。 */
    half = limit(0.5f * TRACK_WIDTH_M * r->omega_ref, fabsf(v));
    out.rpm[0] = (v - half) * factor;
    out.rpm[1] = (v + half) * factor;
    peak = fmaxf(fabsf(out.rpm[0]), fabsf(out.rpm[1]));
    if (peak > BOARD_RPM_LIMIT)
    {
        out.rpm[0] *= BOARD_RPM_LIMIT / peak;
        out.rpm[1] *= BOARD_RPM_LIMIT / peak;
    }
    return out;
}

TrackDrive Track_BenchStep(TrackState *r, float v, float curvature,
                           float gyro, uint8_t gyro_ok, float dt)
{
    float k = limit(curvature, curve_limit_inv_m(r));

    r->curve_pp = curvature;
    r->curve_target = k;
    r->curve_cmd = k;
    return make_drive(r, v, v * k, gyro, gyro_ok, dt);
}

TrackDrive Track_Step(TrackState *r, const CarVisionObservation *o,
                      float dl, float dr, float dt,
                      float gyro, uint8_t gyro_ok, uint8_t stationary, uint32_t now)
{
    TrackDrive stop = {{0.0f, 0.0f}, 0.0f, 0.0f};
    float ds = 0.5f * (dl + dr);
    float dyaw = (dr - dl) / TRACK_WIDTH_M;
    float s, speed, heading, target, error, along;
    float v_target, lap_v;
    int road, measured_road, new_frame, in_window;
    int action_ready, yellow;
    int curve_lost = 0;

    if (r->phase == TRACK_SEGMENT_FINISHED || r->phase == TRACK_SEGMENT_FAULT)
    {
        reset_gyro_loop(r);
        return stop;
    }

    if (!(dt >= 0.001f && dt <= 0.0151f))
    {
        r->fault_reason = TRACK_FAULT_PERIOD;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
    ensure_nav_init(r);

    /* 航向融合：陀螺短时更可信（85%），轮速差在丢陀螺时兜底（15%）。 */
    if (gyro_ok && isfinite(gyro)) dyaw = 0.85f * gyro * dt + 0.15f * dyaw;
    r->yaw += dyaw;
    r->distance += ds;
    history_push(r);

    {
        float v_inst = ds / dt;
        r->v_meas_mps += (dt / (0.015f + dt)) * (v_inst - r->v_meas_mps);
    }
    if (r->est_pose_valid)
    {
        float k_path = (r->track_curve_valid && isfinite(r->curve_track))
                     ? limit(r->curve_track, curve_limit_inv_m(r))
                     : (r->have_curve && isfinite(r->curve_cmd) ? limit(r->curve_cmd, curve_limit_inv_m(r)) : 0.0f);
        float prev_hdg = r->est_heading_rad;
        r->est_heading_rad = limit(prev_hdg + dyaw - k_path * ds, 1.57f);
        r->est_lateral_m = limit(r->est_lateral_m + ds * sinf(0.5f * (prev_hdg + r->est_heading_rad)), 1.0f);
    }

    r->lap = r->distance >= TRACK_LAP_M ? 2U : 1U;
    if (r->distance >= TRACK_FINISH_M)
    {
        r->phase = TRACK_SEGMENT_FINISHED;
        reset_gyro_loop(r);
        return stop;
    }

    /* ---- 视觉观测解析：硬限幅直通，无曲率低通延迟 ---- */
    if (!r->have_step_time)
    {
        r->have_step_time = 1U;
        r->last_road_ms = now;
        r->last_curve_ms = now;
    }
    new_frame = 0;
    road = 0;
    measured_road = 0;
    if (o)
    {
        new_frame = !r->have_sequence || o->sequence != r->last_sequence;
        r->last_sequence = o->sequence;
        r->have_sequence = 1U;

        road = (o->valid_mask & VISION_CURVATURE_VALID) && o->confidence >= 0.35f;
        measured_road = road && !(o->valid_mask & VISION_CURVATURE_ESTIMATED);
#if TRACK_ESTIMATED_CURVE_MAX_MS > 0
        if (measured_road || (road && r->phase == TRACK_SEGMENT_TRACK &&
                              (uint32_t)(now - r->last_road_ms) < TRACK_ESTIMATED_CURVE_MAX_MS))
#else
        if (measured_road || (road && r->phase == TRACK_SEGMENT_TRACK))
#endif
        {
            r->curve_pp = o->curvature_inv_m;
            r->last_curve = limit(o->curvature_inv_m, curve_limit_inv_m(r));
            r->curve_estimated = (o->valid_mask & VISION_CURVATURE_ESTIMATED) ? 1U : 0U;
            r->have_curve = 1U;
            r->last_curve_ms = now;
            if (new_frame)
            {
                anchor_from_history(r, o->processing_age_ms);
            }
        }
        if (new_frame)
        {
            if (o->valid_mask & VISION_TRACK_CURVATURE_VALID)
            {
                r->curve_track = o->track_curvature_inv_m;
                r->track_curve_valid = 1U;
            }
            else
            {
                r->track_curve_valid = 0U;
            }

            if ((o->valid_mask & VISION_LATERAL_VALID) &&
                (o->valid_mask & VISION_HEADING_VALID) &&
                !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
                o->confidence >= 0.35f)
            {
                float ds_lag, dyaw_lag, k_path, vis_hdg_now, vis_lat_now;

                anchor_from_history(r, o->processing_age_ms);
                ds_lag = fmaxf(0.0f, r->distance - r->anchor_dist);
                dyaw_lag = r->yaw - r->anchor_yaw;
                k_path = (o->valid_mask & VISION_TRACK_CURVATURE_VALID)
                       ? limit(o->track_curvature_inv_m, curve_limit_inv_m(r))
                       : (r->have_curve && isfinite(r->last_curve) ? r->last_curve : 0.0f);
                vis_hdg_now = limit(o->heading_rad + dyaw_lag - k_path * ds_lag, 1.57f);
                vis_lat_now = limit(o->lateral_m + ds_lag * sinf(0.5f * (o->heading_rad + vis_hdg_now)), 1.0f);

                if (!r->est_pose_valid)
                {
                    r->est_heading_rad = vis_hdg_now;
                    r->est_lateral_m = vis_lat_now;
                    r->est_pose_valid = 1U;
                }
                else
                {
                    float vis_alpha = (float)r->nav.vis_alpha_x100 * 0.01f;
                    r->est_heading_rad += vis_alpha * (vis_hdg_now - r->est_heading_rad);
                    r->est_lateral_m += vis_alpha * (vis_lat_now - r->est_lateral_m);
                }
                r->last_pose_ms = now;
            }
            else if (road)
            {
                r->est_pose_valid = 0U;
            }
        }
        if (measured_road)
        {
            r->last_measured_curve = r->last_curve;
            r->last_road_ms = now;
        }
        if (new_frame && o->element != r->held_element &&
            r->distance - r->last_action > 0.8f)
        {
            r->held_element = 0U;
        }
    }

    r->degraded = 0U;

    /* ---- TRACK 段：根据视觉元素切到 GAP / BYPASS / RED ---- */
    if (r->phase == TRACK_SEGMENT_TRACK)
    {
        along = r->distance - (float)(r->lap - 1U) * TRACK_LAP_M;
        in_window = TRACK_GAP_ENTRY_M <= 0.0f || fabsf(along - TRACK_GAP_ENTRY_M) < 1.0f;

        action_ready = measured_road && (o->valid_mask & VISION_DISTANCE_VALID) &&
                       o->element != r->held_element && o->confidence >= 0.50f;
        yellow = action_ready && o->element == VISION_ELEMENT_YELLOW &&
                 o->distance_m <= 0.80f;

        if (!yellow)
        {
            r->yellow_frames = 0U;
        }
        else if (new_frame)
        {
            if ((uint32_t)(now - r->last_yellow_ms) > VIS_MAX_AGE_MS)
            {
                r->yellow_frames = 0U;
            }
            r->last_yellow_ms = now;
            if (r->yellow_frames < 0xFFU) r->yellow_frames++;
        }

        if (!road)
        {
            if (o && o->element == VISION_ELEMENT_GAP && in_window &&
                r->distance - r->last_gap > TRACK_LAP_M * 0.75f &&
                (TRACK_GAP_ENTRY_M > 0.0f || r->straight_m >= 0.10f))
            {
                enter(r, TRACK_SEGMENT_GAP, now);
                r->last_gap = r->distance;
            }
        }
        else if (action_ready)
        {
            if (yellow && r->yellow_frames >= TRACK_YELLOW_CONFIRM_FRAMES)
            {
                enter(r, TRACK_SEGMENT_BYPASS, now);
                r->obstacle_m = fmaxf(0.08f, o->distance_m);
                r->goal_m = r->obstacle_m + 0.42f;
            }
            else if (o->element == VISION_ELEMENT_RED && r->lap == 2U &&
                     o->distance_m <= 0.20f)
            {
                enter(r, TRACK_SEGMENT_RED, now);
                r->timing_stop = 0U;
            }
            if (r->phase != TRACK_SEGMENT_TRACK)
            {
                r->held_element = o->element;
                r->last_action = r->distance;
            }
        }
    }

    s = r->distance - r->entry;

#if TRACK_CURVE_LOST_DECAY_MS > 0 || TRACK_ESTIMATED_CURVE_MAX_MS > 0
    /* 曲率长期失效兜底：按设定超时平滑回零；均为 0 时保持原有曲率运行。 */
    if (r->phase == TRACK_SEGMENT_TRACK && !measured_road && r->have_curve)
    {
        int expired = 0;
#if TRACK_CURVE_LOST_DECAY_MS > 0
        if ((uint32_t)(now - r->last_curve_ms) >= TRACK_CURVE_LOST_DECAY_MS) expired = 1;
#endif
#if TRACK_ESTIMATED_CURVE_MAX_MS > 0
        if ((uint32_t)(now - r->last_road_ms) >= TRACK_ESTIMATED_CURVE_MAX_MS) expired = 1;
#endif
        if (expired)
        {
            const float step = TRACK_CURVE_LOST_DECAY_INV_M_S * dt;
            curve_lost = 1;
            if (r->last_curve > step) r->last_curve -= step;
            else if (r->last_curve < -step) r->last_curve += step;
            else r->last_curve = 0.0f;
        }
    }
#endif

    /* 曲率直通（只做安全硬限幅，零滤波相位滞后）。 */
    r->curve_target = r->have_curve ? limit(r->last_curve, curve_limit_inv_m(r)) : 0.0f;
    r->curve_cmd = r->curve_target;

    /* ---- RED 段：静止 5 s 放行，12 s 未完成判故障 ---- */
    if (r->phase == TRACK_SEGMENT_RED)
    {
        if (!stationary) r->timing_stop = 0U;
        else if (!r->timing_stop) { r->timing_stop = 1U; r->still_ms = now; }
        else if (now - r->still_ms >= 5000U)
        {
            r->phase = TRACK_SEGMENT_TRACK;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        if (now - r->entered_ms > 12000U)
        {
            r->fault_reason = TRACK_FAULT_RED;
            r->phase = TRACK_SEGMENT_FAULT;
        }
        reset_gyro_loop(r);
        return stop;
    }

    heading = r->yaw - r->entry_yaw;

    /* ---- GAP 段：盲走航向保持，复用同一套陀螺角速度直出差速 PWM ---- */
    if (r->phase == TRACK_SEGMENT_GAP)
    {
        if (s > 1.95f || now - r->entered_ms > 12500U)
        {
            r->fault_reason = TRACK_FAULT_GAP;
            r->phase = TRACK_SEGMENT_FAULT;
            reset_gyro_loop(r);
            return stop;
        }
        if (new_frame)
        {
            if (s >= 1.30f && measured_road) ++r->clear_frames;
            else r->clear_frames = 0U;
        }
        if (r->clear_frames < 3U)
        {
            return make_drive(r, 0.22f, limit(-3.0f * heading, 1.2f), gyro, gyro_ok, dt);
        }
        r->phase = TRACK_SEGMENT_TRACK;
        r->straight_m = 0.0f;
        r->last_road_ms = now;
        r->last_curve_ms = now;
    }

    /* ---- BYPASS 段：横向偏移绕障，复用同一套陀螺角速度直出差速 PWM ---- */
    if (r->phase == TRACK_SEGMENT_BYPASS)
    {
        r->offset += ds * sinf(heading);
        r->goal_m -= ds * cosf(heading);
        along = r->obstacle_m + 0.42f - r->goal_m;

        if (now - r->entered_ms > 12000U || fabsf(heading) > 1.55f || r->goal_m < -0.25f)
        {
            r->fault_reason = TRACK_FAULT_BYPASS;
            r->phase = TRACK_SEGMENT_FAULT;
            reset_gyro_loop(r);
            return stop;
        }

        target = TRACK_BYPASS_SIDE * TRACK_BYPASS_OFFSET_M;
        if (along > r->obstacle_m + 0.10f) target *= fmaxf(0.0f, r->goal_m / 0.32f);

        if (r->goal_m <= 0.02f && measured_road && fabsf(r->offset) < 0.075f)
        {
            r->phase = TRACK_SEGMENT_TRACK;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        else
        {
            error = atanf(5.5f * (target - r->offset));
            return make_drive(r, 0.18f, limit(4.5f * (error - heading), 2.5f), gyro, gyro_ok, dt);
        }
    }

    /* ---- 正常巡线：直道/缓弯全速巡航，急弯（|κ|>2.2 /m）自适应降速并保持角速度收紧转弯半径 ---- */
    r->degraded = (uint8_t)(r->phase == TRACK_SEGMENT_TRACK && !measured_road);
#if TRACK_VISION_LOST_STOP_MS > 0
    if (r->degraded && r->have_curve &&
        now - r->last_road_ms >= TRACK_VISION_LOST_STOP_MS)
    {
        r->fault_reason = TRACK_FAULT_VISION;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
#endif
    r->straight_m = fabsf(r->last_measured_curve) < 1.75f ? r->straight_m + fmaxf(0.0f, ds) : 0.0f;

    v_target = (isfinite(r->target_rpm) && r->target_rpm > 0.0f)
             ? TRACK_RPM_TO_MPS(Track_ClampRpm(r->target_rpm)) : 0.55f;
    lap_v = (r->lap == 1U) ? v_target
          : fminf(v_target, fmaxf(0.32f, v_target * (0.32f / 0.55f)));
    speed = curve_lost ? (lap_v * TRACK_CURVE_LOST_SPEED_FACTOR) : lap_v;

    /*
     * 串级角度外环（延迟对齐航向锁）：
     *   - 急弯自动降低前向线速度、保留较多角速度以收紧等效曲率 k_eff；
     *   - 期望沿有效弧线从拍照时刻走到现在的航向变化 = k_eff · (distance - anchor_dist)
     *   - 实测 200 Hz 陀螺航向变化 = yaw - anchor_yaw，实时修正万向轮甩尾、过冲与帧间漂移。
     */
    r->heading_err = 0.0f;
    if (r->nav.stanley_enable && r->est_pose_valid && r->track_curve_valid && !curve_lost &&
        (uint32_t)(now - r->last_pose_ms) < TRACK_CURVE_HOLD_ANCHOR_MS)
    {
        float k_track = limit(r->curve_track, curve_limit_inv_m(r));
        float k_ff = k_track;
        if (fabsf(r->curve_cmd) > fabsf(k_track) + 0.8f && fabsf(r->curve_cmd) > 1.8f)
        {
            k_ff = limit(r->curve_cmd, curve_limit_inv_m(r));
        }
        float k_plan = fmaxf(fabsf(k_ff), fabsf(r->curve_cmd));
        float min_v_cfg = (float)r->nav.curve_min_v_x100 * 0.01f;
        float min_v = fminf(speed, min_v_cfg);
        float v_des = speed;
        float ay_max = (float)r->nav.ay_max_x100 * 0.01f;
        float accel_up = (float)r->nav.accel_x100 * 0.01f;
        float decel_down = (float)r->nav.decel_x100 * 0.01f;
        float err_scale = (float)r->nav.err_slow_pct * 0.01f;
        float k_y = (float)r->nav.k_y_x100 * 0.01f;
        float v0 = (float)r->nav.v0_x100 * 0.01f;
        float ff_gain = (float)r->nav.ff_gain_x100 * 0.01f;
        float k_psi = (float)r->nav.k_psi_x100 * 0.01f;
        float v_for_ctrl, theta_lat, angle_err, omega_target;

        if (r->nav.curve_slow_enable)
        {
            if (k_plan > 0.3f)
            {
                float v_grip = sqrtf(ay_max / k_plan);
                float v_omega = (omega_limit_rad_s(r) * TRACK_OMEGA_MARGIN_RATIO) / k_plan;
                if (v_grip < v_des) v_des = v_grip;
                if (v_omega < v_des) v_des = v_omega;
            }
            if (err_scale > 0.0f)
            {
                float err_denom = 1.0f
                                + err_scale * (TRACK_ERR_SLOW_PSI_GAIN * fabsf(r->est_heading_rad)
                                             + TRACK_ERR_SLOW_LAT_GAIN * fabsf(r->est_lateral_m));
                float v_err = speed / err_denom;
                if (v_err < v_des) v_des = v_err;
            }
            v_des = fmaxf(min_v, v_des);
        }

        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            float max_up = accel_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;

        v_for_ctrl = (r->v_meas_mps > 0.15f) ? r->v_meas_mps : fmaxf(0.15f, speed);
        theta_lat = limit(
            atanf((k_y * r->est_lateral_m) / (v_for_ctrl + v0)),
            TRACK_STANLEY_LAT_ANG_MAX);
        angle_err = limit(r->est_heading_rad + theta_lat, TRACK_HEADING_ERR_LIMIT_RAD);
        omega_target = ff_gain * v_for_ctrl * k_ff - k_psi * angle_err;
        r->heading_err = -angle_err;
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }
    {
        float abs_k = fabsf(r->curve_cmd);
        float v_des = speed;
        float min_v_cfg = (float)r->nav.curve_min_v_x100 * 0.01f;
        float err_scale = (float)r->nav.err_slow_pct * 0.01f;
        float accel_up = (float)r->nav.accel_x100 * 0.01f;
        float decel_down = (float)r->nav.decel_x100 * 0.01f;
        float omega_v;
        float omega_target;

        if (r->nav.curve_slow_enable && err_scale > 0.0f && abs_k > TRACK_CURVE_SLOW_START_INV_M)
        {
            float scale = 1.0f / (1.0f + (err_scale * TRACK_CURVE_SLOW_GAIN) * (abs_k - TRACK_CURVE_SLOW_START_INV_M));
            float curved_v = lap_v * scale;
            float min_v = fminf(lap_v, min_v_cfg);
            if (curved_v < min_v) curved_v = min_v;
            if (curved_v < v_des) v_des = curved_v;
        }
        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            float max_up = accel_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;
        omega_v = r->nav.curve_slow_enable
                ? (TRACK_CURVE_OMEGA_KEEP_RATIO * lap_v + (1.0f - TRACK_CURVE_OMEGA_KEEP_RATIO) * speed)
                : speed;
        omega_target = omega_v * r->curve_cmd;
#if TRACK_HEADING_LOCK_ENABLE
        if (curve_lost ||
            (!road && r->have_curve &&
             (uint32_t)(now - r->last_curve_ms) >= TRACK_CURVE_HOLD_ANCHOR_MS))
        {
            r->anchor_valid = 0U;
        }
        else if (r->anchor_valid && r->yaw_enable && gyro_ok &&
                 isfinite(gyro) && speed >= TRACK_YAW_MIN_SPEED_MPS)
        {
            float k_eff = (speed > 0.05f) ? (omega_v / speed) * r->curve_cmd : r->curve_cmd;
            float ds_since = fmaxf(0.0f, r->distance - r->anchor_dist);
            float ideal_dyaw = k_eff * ds_since;
            float actual_dyaw = r->yaw - r->anchor_yaw;
            float heading_kp = (float)r->nav.heading_kp_x100 * 0.01f;
            r->heading_err = limit(ideal_dyaw - actual_dyaw, TRACK_HEADING_ERR_LIMIT_RAD);
            omega_target += heading_kp * r->heading_err;
        }
#endif
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }
}
