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

/*
 * 三阶贝塞尔变道 S 曲线求值（参考 CSDN cfan927/104649623）：
 *   控制点 P0=(0,y0), P1=(L/3,y0), P2=(2L/3,y1), P3=(L,y1)
 *   由于 x(u) = L·u 严格线性，纵向进度 s 直接对应参数 u = s/L，无需迭代求解：
 *     y(u)   = y0 + dy·u²(3 - 2u)
 *     y'(x)  = 6·dy·u(1 - u) / L     （起止斜率均为 0，C1 切线连续）
 *     y''(x) = 6·dy·(1 - 2u) / L²
 *     κ(u)   = y''(x) / (1 + y'(x)²)^(3/2)
 */
static void bezier_s_eval(float u_raw, float length, float y0, float y1,
                          float *y_ref, float *dy_dx, float *kappa_ref)
{
    float u = fmaxf(0.0f, fminf(1.0f, u_raw));
    float L = fmaxf(0.12f, length);
    float dy = y1 - y0;
    float s1 = 6.0f * dy * u * (1.0f - u) / L;
    float s2 = 6.0f * dy * (1.0f - 2.0f * u) / (L * L);
    float denom = 1.0f + s1 * s1;

    *y_ref = y0 + dy * (u * u * (3.0f - 2.0f * u));
    *dy_dx = s1;
    *kappa_ref = s2 / (denom * sqrtf(denom));
}

static void ensure_nav_init(TrackState *r)
{
    if (r->nav.ay_max_x100 == 0U)
    {
        Track_NavDefaults(&r->nav);
    }
}

static void ensure_ring_init(TrackState *r)
{
    if (r->ring.rpm == 0U)
    {
        Track_RingDefaults(&r->ring);
    }
}

static float active_lap_speed_mps(const TrackState *r)
{
    float active_rpm = (r->lap >= 2U && isfinite(r->target_rpm_lap2) && r->target_rpm_lap2 > 0.0f)
                     ? r->target_rpm_lap2 : r->target_rpm;
    return (isfinite(active_rpm) && active_rpm > 0.0f)
         ? TRACK_RPM_TO_MPS(Track_ClampRpm(active_rpm)) : 0.55f;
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

/* 数独区刹车减速度下限；未在数独区时返回 0，交给各分支原有 decel。 */
static float sudoku_decel_floor(const TrackState *r)
{
#if TRACK_SUDOKU_ZONE_ENABLE
    return r->sudoku_zone_active ? TRACK_SUDOKU_DECEL_MPS2 : 0.0f;
#else
    (void)r;
    return 0.0f;
#endif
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
    r->lap = (TRACK_START_LAP >= 2U) ? 2U : 1U;
    r->lap2_start_m = 0.0f;
    r->target_rpm = TRACK_MPS_TO_RPM(0.55f);
    r->last_gap = r->last_action = -100.0f;
    r->zebra_last_dist = -100.0f;
    Track_CurveDefaults(&r->curve);
    Track_NavDefaults(&r->nav);
    Track_RingDefaults(&r->ring);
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
    r->nav.pure_stanley_enable = p->pure_stanley_enable ? 1U : 0U;
}

void Track_SetRingParams(TrackState *r, const TrackRingParams *p)
{
    uint16_t rpm_hi;
    if (!r || !p) return;
    if (p->rpm == 0U)
    {
        Track_RingDefaults(&r->ring);
        return;
    }
    rpm_hi = (uint16_t)fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);
    r->ring.rpm          = clamp_u16(p->rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->ring.yaw_kp_x100  = clamp_u16(p->yaw_kp_x100, 0U, 2000U);
    r->ring.yaw_ki_x100  = clamp_u16(p->yaw_ki_x100, 0U, 50000U);
    r->ring.gyro_kd_x100 = clamp_u16(p->gyro_kd_x100, 0U, 10000U);
    r->ring.k_psi_x100   = clamp_u16(p->k_psi_x100, 0U, 2000U);
    r->ring.k_y_x100     = clamp_u16(p->k_y_x100, 0U, 1500U);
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
    r->target_rpm_lap2 = r->target_rpm;
}

void Track_SetLapRpms(TrackState *r, float lap1_rpm, float lap2_rpm)
{
    if (!r) return;
    r->target_rpm = Track_ClampRpm(lap1_rpm);
    r->target_rpm_lap2 = Track_ClampRpm(lap2_rpm);
}

void Track_StartAtLap(TrackState *r, float target_rpm, uint8_t start_lap)
{
    Track_StartWithRpm(r, target_rpm);
    r->lap = (start_lap >= 2U) ? 2U : 1U;
    r->lap2_start_m = 0.0f;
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
    r->gap_frames = 0U;
    r->bypass_stage = TRACK_BYPASS_NONE;
    r->obs_approach = TRACK_APPROACH_NONE;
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
    ensure_ring_init(r);
    if (r->ring_active)
    {
        kp_pwm = ((float)r->ring.yaw_kp_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        ki_pwm = ((float)r->ring.yaw_ki_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        d_term = -((float)r->ring.gyro_kd_x100 * 0.01f) * r->gyro_deriv;
    }
    else
    {
        kp_pwm = r->yaw_kp * TRACK_GYRO_PWM_SCALE;
        ki_pwm = r->yaw_ki * TRACK_GYRO_PWM_SCALE;
        d_term = -((float)r->nav.gyro_kd_x100 * 0.01f) * r->gyro_deriv;
    }
    p_term = kp_pwm * e;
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
    float v_target, base_v;
    int road, measured_road, new_frame, in_window;
    int pure_stanley;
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
    ensure_ring_init(r);
    pure_stanley = r->nav.pure_stanley_enable ? 1 : 0;

    /* 航向融合：陀螺短时更可信（85%），轮速差在丢陀螺时兜底（15%）。 */
    if (gyro_ok && isfinite(gyro)) dyaw = 0.85f * gyro * dt + 0.15f * dyaw;
    r->yaw += dyaw;
    r->distance += ds;

    /* ---- 车体完全越过斑马线：5 ms 编码器里程判定 ----
     * 视觉只给“最后一次可靠远边距离”；这里用当天线/参考点走过的里程
     * 判断车尾是否越过远边。判定放 F407 的原因：里程每 5 ms 更新，
     * 而 STATUS 每 100 ms 才回一次，Pi 侧最多滞后 25 cm。 */
    if (r->zebra_seen_valid)
    {
        const float need = r->zebra_seen_far_m + TRACK_ZEBRA_REAR_M + TRACK_ZEBRA_CROSS_MARGIN_M;
        if ((r->distance - r->zebra_seen_odom) >= need &&
            (r->zebra_cross_count == 0U ||
             (r->distance - r->zebra_cross_odom) >= TRACK_ZEBRA_CROSS_COOLDOWN_M))
        {
            r->zebra_seen_valid = 0U;
            if (r->zebra_cross_count < 0xFFU) r->zebra_cross_count++;
            r->zebra_cross_odom = r->distance;
#if TRACK_LAP_EVENT_ENABLE
            if (r->lap < 2U && r->distance >= TRACK_ZEBRA_LAP2_RATIO * TRACK_LAP_M)
            {
                r->lap = 2U;
                r->lap2_start_m = r->distance;
            }
            else if (r->lap >= 2U &&
                     (r->distance - r->lap2_start_m) >= TRACK_ZEBRA_LAP2_RATIO * TRACK_LAP_M)
            {
                /* 第 3 次完全过线且距第二圈起点足够：终点候选成立，立即停车。 */
                r->phase = TRACK_SEGMENT_FINISHED;
                r->bypass_stage = TRACK_BYPASS_NONE;
                r->obs_approach = TRACK_APPROACH_NONE;
                reset_gyro_loop(r);
                return stop;
            }
#endif
        }
    }

    /* 数独区低速保持到期：按里程或时间任一满足即退出。 */
#if TRACK_SUDOKU_ZONE_ENABLE
    if (r->sudoku_zone_active &&
        (r->distance >= r->sudoku_zone_until_odom ||
         (uint32_t)(now - r->sudoku_zone_entry_ms) >= TRACK_SUDOKU_HOLD_MS))
    {
        r->sudoku_zone_active = 0U;
    }
#endif

    history_push(r);

    {
        float v_inst = ds / dt;
        r->v_meas_mps += (dt / (0.015f + dt)) * (v_inst - r->v_meas_mps);
    }
    if (r->est_pose_valid)
    {
        float k_path = pure_stanley ? 0.0f
                     : ((r->track_curve_valid && isfinite(r->curve_track))
                        ? limit(r->curve_track, curve_limit_inv_m(r))
                        : (r->have_curve && isfinite(r->curve_cmd) ? limit(r->curve_cmd, curve_limit_inv_m(r)) : 0.0f));
        float prev_hdg = r->est_heading_rad;
        r->est_heading_rad = limit(prev_hdg + dyaw - k_path * ds, 1.57f);
        r->est_lateral_m = limit(r->est_lateral_m + ds * sinf(0.5f * (prev_hdg + r->est_heading_rad)), 1.0f);
    }

    /* 圈次里程兜底：斑马线事件丢失时仍能进第二圈/完赛。
     * TRACK_LAP2_FALLBACK_M 已包含起步点到斑马线的偏移 d0，并比事件晚约 1 m，
     * 避免兜底先于事件触发而提前停车。 */
    if (r->lap < 2U && r->distance >= TRACK_LAP2_FALLBACK_M)
    {
        r->lap = 2U;
        r->lap2_start_m = r->distance;
    }
    if (r->lap >= 2U && (r->distance - r->lap2_start_m) >= TRACK_LAP_M)
    {
        r->phase = TRACK_SEGMENT_FINISHED;
        r->bypass_stage = TRACK_BYPASS_NONE;
        r->obs_approach = TRACK_APPROACH_NONE;
        reset_gyro_loop(r);
        return stop;
    }

    /* ---- 视觉观测解析：硬限幅直通，无曲率低通延迟 ---- */
    if (!r->have_step_time)
    {
        r->have_step_time = 1U;
        r->last_road_ms = now;
        r->last_curve_ms = now;
        r->last_yellow_ms = now;
        r->last_red_ms = now;
        r->last_zebra_ms = now;
        r->last_ring_ms = now;
        r->last_gap_ms = now;
    }
    new_frame = 0;
    road = 0;
    measured_road = 0;
    if (pure_stanley)
    {
        /* 纯斯坦利模式：彻底屏蔽曲率接收与缓存，仅依赖视觉横向误差+航向角。 */
        r->curve_pp = 0.0f;
        r->last_curve = 0.0f;
        r->last_measured_curve = 0.0f;
        r->curve_target = 0.0f;
        r->curve_cmd = 0.0f;
        r->curve_track = 0.0f;
        r->track_curve_valid = 0U;
        r->have_curve = 0U;
        r->curve_estimated = 0U;
    }

    if (o)
    {
        new_frame = !r->have_sequence || o->sequence != r->last_sequence;
        r->last_sequence = o->sequence;
        r->have_sequence = 1U;

        if (pure_stanley)
        {
            road = ((o->valid_mask & VISION_LATERAL_VALID) != 0U) &&
                   ((o->valid_mask & VISION_HEADING_VALID) != 0U) &&
                   !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
                   o->confidence >= 0.35f;
            measured_road = road;
            if (new_frame && road)
            {
                float ds_lag, dyaw_lag, vis_hdg_now, vis_lat_now;

                anchor_from_history(r, o->processing_age_ms);
                ds_lag = fmaxf(0.0f, r->distance - r->anchor_dist);
                dyaw_lag = r->yaw - r->anchor_yaw;
                vis_hdg_now = limit(o->heading_rad + dyaw_lag, 1.57f);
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
            if (measured_road)
            {
                r->last_road_ms = now;
            }
        }
        else
        {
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
        }
        if (new_frame && o->element == VISION_ELEMENT_RING)
        {
            r->ring_active = 1U;
            r->last_ring_ms = now;
        }
        if (new_frame && r->held_element != 0U && o->element != r->held_element)
        {
            float rearm_m = (r->held_element == VISION_ELEMENT_RED)
                          ? TRACK_RED_REARM_DIST_M : TRACK_OBS_REARM_DIST_M;
            if (r->distance - r->last_action > rearm_m)
            {
                r->held_element = 0U;
            }
        }
    }

    r->degraded = 0U;
    if (r->ring_active && (uint32_t)(now - r->last_ring_ms) > TRACK_RING_HOLD_MS)
    {
        r->ring_active = 0U;
    }

    /* ---- 斑马线信号确认、视觉过线计圈与低速窗口保持 ---- */
    if (r->phase == TRACK_SEGMENT_TRACK && o && new_frame)
    {
        int zebra_el = (o->element == VISION_ELEMENT_ZEBRA ||
                        o->element == VISION_ELEMENT_FINISH);
        int zebra_dist_ok = !(o->valid_mask & VISION_DISTANCE_VALID) ||
                            o->distance_m <= TRACK_ZEBRA_TRIGGER_DIST_M;
        int zebra_hit = zebra_el && o->confidence >= TRACK_ZEBRA_MIN_CONF && zebra_dist_ok;

        if (zebra_hit)
        {
            if ((uint32_t)(now - r->last_zebra_ms) > TRACK_ZEBRA_CONFIRM_TIMEOUT_MS)
            {
                r->zebra_frames = 0U;
            }
            r->last_zebra_ms = now;
            if (r->zebra_frames < 0xFFU) r->zebra_frames++;
            if (r->zebra_frames >= TRACK_ZEBRA_CONFIRM_FRAMES)
            {
                r->zebra_active = 1U;
                r->zebra_last_dist = r->distance;
                r->zebra_last_active_ms = now;
                /* 记录最后一次可靠远边距离；完全过线由函数开头的 5 ms 里程判定。
                 * 旧版在这里直接改 lap 的逻辑已删除：圈数只由物理过线事件或里程兜底决定。 */
                if (o->valid_mask & VISION_DISTANCE_VALID)
                {
                    /* 距离是拍照时刻测的：把里程回退到同一时刻，避免把处理/传输
                     * 延迟算成“车已经多走了几厘米”，否则过线事件会系统性偏晚。 */
                    const float lag_s = ((float)o->processing_age_ms +
                                         (float)(uint32_t)(now - o->received_ms) +
                                         (float)r->nav.vision_lag_ms) * 0.001f;
                    const float lag_m = fmaxf(0.0f, r->v_meas_mps) * lag_s;
                    r->zebra_seen_odom = r->distance - lag_m;
                    r->zebra_seen_far_m = o->distance_m;
                    r->zebra_seen_valid = 1U;
                }
            }
        }
        else if (r->zebra_frames > 0U)
        {
            /* 漏桶递减：抗斑马线横条反光造成的单帧闪烁，连续非斑马线帧再退零。 */
            r->zebra_frames--;
        }

#if TRACK_SUDOKU_ZONE_ENABLE
        /* 数独区：只要 Tag 还在视野里，就不断刷新低速保持窗口；
         * Tag 消失后再按 TRACK_SUDOKU_HOLD_DIST_M / HOLD_MS 保持一段，
         * 保证整个数独板通过期间都在限速，而不是进入后固定 1 m 就提前恢复。 */
        if (r->lap >= TRACK_SUDOKU_LAP_MIN &&
            o->element == VISION_ELEMENT_TAG &&
            (!(o->valid_mask & VISION_DISTANCE_VALID) ||
             o->distance_m <= TRACK_SUDOKU_TRIGGER_DIST_M))
        {
            r->sudoku_zone_active = 1U;
            r->sudoku_zone_entry_odom = r->distance;
            r->sudoku_zone_until_odom = r->distance + TRACK_SUDOKU_HOLD_DIST_M;
            r->sudoku_zone_entry_ms = now;
        }
#endif
    }
    if (r->zebra_frames > 0U &&
        (uint32_t)(now - r->last_zebra_ms) > TRACK_ZEBRA_CONFIRM_TIMEOUT_MS)
    {
        r->zebra_frames = 0U;
    }
    if (r->zebra_active && !r->zebra_latched &&
        ((r->distance - r->zebra_last_dist) >= TRACK_ZEBRA_HOLD_DIST_M ||
         (uint32_t)(now - r->zebra_last_active_ms) >= TRACK_ZEBRA_HOLD_MS))
    {
        r->zebra_active = 0U;
    }

    /* ---- TRACK 段：多帧防抖识别黄/红路障与断路，切到 GAP / BYPASS / RED ---- */
    if (r->phase == TRACK_SEGMENT_TRACK)
    {
        along = (r->lap >= 2U) ? (r->distance - r->lap2_start_m) : r->distance;
        in_window = TRACK_GAP_ENTRY_M <= 0.0f || fabsf(along - TRACK_GAP_ENTRY_M) < 1.0f;

        /* 仅在超窗时清理路障确认计数，不在 5 ms 轮询空拍或单拍无帧时误清零。 */
        if ((r->yellow_frames > 0U || r->yellow_approach_frames > 0U) &&
            (uint32_t)(now - r->last_yellow_ms) > VIS_MAX_AGE_MS)
        {
            r->yellow_frames = 0U;
            r->yellow_approach_frames = 0U;
        }
        else if (r->yellow_approach_frames > 0U && ds > 0.0f)
        {
            /* 帧间 200 Hz 编码器距离递推：消除相机帧率与滤波带来的触发滞后。 */
            r->yellow_dist_m = fmaxf(0.0f, r->yellow_dist_m - ds);
        }
        if ((r->red_frames > 0U || r->red_approach_frames > 0U) &&
            (uint32_t)(now - r->last_red_ms) > VIS_MAX_AGE_MS)
        {
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
        }
        else if (r->red_approach_frames > 0U && ds > 0.0f)
        {
            r->red_dist_m = fmaxf(0.0f, r->red_dist_m - ds);
        }

        if (o && new_frame)
        {
            int has_dist = (o->valid_mask & VISION_DISTANCE_VALID) != 0U;
            int obs_conf_ok = has_dist ? (o->confidence >= TRACK_OBS_MIN_CONF)
                                       : (o->confidence >= TRACK_OBS_NODIST_MIN_CONF);
            int yellow_seen = (o->element == VISION_ELEMENT_YELLOW) &&
                              (o->element != r->held_element) && obs_conf_ok &&
                              (!has_dist || o->distance_m <= TRACK_YELLOW_APPROACH_DIST_M);
            int red_seen = (r->lap >= 2U) && (o->element == VISION_ELEMENT_RED) &&
                           (o->element != r->held_element) && obs_conf_ok &&
                           (!has_dist || o->distance_m <= TRACK_RED_APPROACH_DIST_M);

            if (yellow_seen)
            {
                if ((uint32_t)(now - r->last_yellow_ms) > VIS_MAX_AGE_MS)
                {
                    r->yellow_frames = 0U;
                    r->yellow_approach_frames = 0U;
                }
                r->last_yellow_ms = now;
                if (has_dist)
                {
                    /* 逼近方向零滞后直跟，远跳噪声平滑抑制。 */
                    r->yellow_dist_m = (r->yellow_approach_frames == 0U ||
                                        o->distance_m <= r->yellow_dist_m)
                                     ? o->distance_m
                                     : (0.5f * o->distance_m + 0.5f * r->yellow_dist_m);
                }
                else
                {
                    r->yellow_dist_m = TRACK_YELLOW_DEFAULT_DIST_M;
                }
                if (r->yellow_approach_frames < 0xFFU) r->yellow_approach_frames++;
                if (!has_dist || r->yellow_dist_m <= TRACK_YELLOW_TRIGGER_DIST_M)
                {
                    if (r->yellow_frames < 0xFFU) r->yellow_frames++;
                }
                else
                {
                    r->yellow_frames = 0U;
                }
            }
            else
            {
                r->yellow_frames = 0U;
                r->yellow_approach_frames = 0U;
            }

            if (red_seen)
            {
                if ((uint32_t)(now - r->last_red_ms) > VIS_MAX_AGE_MS)
                {
                    r->red_frames = 0U;
                    r->red_approach_frames = 0U;
                }
                r->last_red_ms = now;
                if (has_dist)
                {
                    r->red_dist_m = (r->red_approach_frames == 0U ||
                                     o->distance_m <= r->red_dist_m)
                                  ? o->distance_m
                                  : (0.5f * o->distance_m + 0.5f * r->red_dist_m);
                }
                else
                {
                    r->red_dist_m = 0.0f;
                }
                if (r->red_approach_frames < 0xFFU) r->red_approach_frames++;
                if (r->red_frames < 0xFFU) r->red_frames++;
            }
            else
            {
                r->red_frames = 0U;
                r->red_approach_frames = 0U;
            }
        }

        if (r->gap_frames > 0U &&
            (uint32_t)(now - r->last_gap_ms) > TRACK_GAP_CONFIRM_TIMEOUT_MS)
        {
            r->gap_frames = 0U;
        }
        if (o && new_frame)
        {
            int gap_straight_ok = (!r->have_curve || fabsf(r->last_curve) < TRACK_GAP_MAX_ENTRY_CURVE) &&
                                  (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO);
            int gap_seen = !road && !r->zebra_active && !r->ring_active &&
                           o->element == VISION_ELEMENT_GAP && gap_straight_ok;
            if (gap_seen)
            {
                if ((uint32_t)(now - r->last_gap_ms) > TRACK_GAP_CONFIRM_TIMEOUT_MS)
                {
                    r->gap_frames = 0U;
                }
                r->last_gap_ms = now;
                if (r->gap_frames < 0xFFU) r->gap_frames++;
            }
            else
            {
                r->gap_frames = 0U;
            }
        }

        if (r->gap_frames >= TRACK_GAP_CONFIRM_FRAMES && in_window &&
            r->distance - r->last_gap > TRACK_LAP_M * 0.75f &&
            (TRACK_GAP_ENTRY_M > 0.0f || r->straight_m >= TRACK_GAP_MIN_STRAIGHT_M))
        {
            enter(r, TRACK_SEGMENT_GAP, now);
            r->last_gap = r->distance;
        }
#if TRACK_YELLOW_BYPASS_ENABLE
        else if (r->yellow_frames >= TRACK_YELLOW_CONFIRM_FRAMES)
        {
            float obs_d = fmaxf(0.08f, r->yellow_dist_m);
            enter(r, TRACK_SEGMENT_BYPASS, now);
            r->obstacle_m = obs_d;
            r->goal_m = obs_d + TRACK_BYPASS_AFTER_M;
            r->bypass_stage = TRACK_BYPASS_OUT;
            r->yellow_frames = 0U;
            r->yellow_approach_frames = 0U;
            r->held_element = VISION_ELEMENT_YELLOW;
            r->last_action = r->distance;
        }
#endif
        else if (r->lap >= 2U && r->red_frames >= TRACK_RED_CONFIRM_FRAMES &&
                 r->red_dist_m <= TRACK_RED_STOP_DIST_M)
        {
            enter(r, TRACK_SEGMENT_RED, now);
            r->timing_stop = 0U;
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
            r->held_element = VISION_ELEMENT_RED;
            r->last_action = r->distance;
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

    /* ---- RED 段：第二圈静止 5 s 放行，12 s 未完成判故障；退出时刷新防重触发锁 ---- */
    if (r->phase == TRACK_SEGMENT_RED)
    {
        if (!stationary) r->timing_stop = 0U;
        else if (!r->timing_stop) { r->timing_stop = 1U; r->still_ms = now; }
        else if (now - r->still_ms >= TRACK_RED_DWELL_MS)
        {
            r->phase = TRACK_SEGMENT_TRACK;
            r->last_action = r->distance;
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            r->speed_ramp_init = 0U;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        if (r->phase == TRACK_SEGMENT_RED && now - r->entered_ms > TRACK_RED_TIMEOUT_MS)
        {
            r->fault_reason = TRACK_FAULT_RED;
            r->phase = TRACK_SEGMENT_FAULT;
        }
        reset_gyro_loop(r);
        return stop;
    }

    heading = r->yaw - r->entry_yaw;

    /* ---- GAP 段：盲走航向保持，复用同一套陀螺角速度直出差速 PWM（默认保持巡航不减速） ---- */
    if (r->phase == TRACK_SEGMENT_GAP)
    {
        if (s > 2.20f || now - r->entered_ms > 12500U)
        {
            r->fault_reason = TRACK_FAULT_GAP;
            r->phase = TRACK_SEGMENT_FAULT;
            reset_gyro_loop(r);
            return stop;
        }
        if (!o)
        {
            r->clear_frames = 0U;
        }
        else if (new_frame)
        {
            if (s >= TRACK_GAP_LENGTH_M && measured_road) ++r->clear_frames;
            else r->clear_frames = 0U;
        }
        if (r->clear_frames < 3U)
        {
            float gap_v = active_lap_speed_mps(r);
            if (TRACK_GAP_SPEED_MPS > 0.0f && TRACK_GAP_SPEED_MPS < gap_v)
            {
                gap_v = TRACK_GAP_SPEED_MPS;
            }
            return make_drive(r, gap_v, limit(-3.5f * heading, 1.8f), gyro, gyro_ok, dt);
        }
        r->phase = TRACK_SEGMENT_TRACK;
        r->straight_m = 0.0f;
        r->est_pose_valid = 0U;
        r->anchor_valid = 0U;
        r->speed_ramp_init = 0U;
        r->last_road_ms = now;
        r->last_curve_ms = now;
    }

    /* ---- BYPASS 段：三段式三阶贝塞尔惯导绕障（贝塞尔外切 -> 平行清尾 -> 贝塞尔回切+视觉接管） ---- */
    if (r->phase == TRACK_SEGMENT_BYPASS)
    {
        float side = TRACK_BYPASS_SIDE;
        float peak_y = side * TRACK_BYPASS_OFFSET_M;
        float s_out = fmaxf(0.16f, r->obstacle_m - 0.04f);
        float s_pass = r->obstacle_m + TRACK_BYPASS_CLEAR_M;
        float rem_return = fmaxf(0.14f, TRACK_BYPASS_AFTER_M - TRACK_BYPASS_CLEAR_M);
        float dy_dx = 0.0f, kappa_ref = 0.0f;
        float lat_gain, max_ang, theta_ref, omega_ff;
        int rejoin = 0;

        r->offset += ds * sinf(heading);
        r->goal_m -= ds * cosf(heading);
        along = r->obstacle_m + TRACK_BYPASS_AFTER_M - r->goal_m;

        if (now - r->entered_ms > TRACK_BYPASS_TIMEOUT_MS ||
            fabsf(heading) > 1.55f || r->goal_m < -0.30f)
        {
            r->fault_reason = TRACK_FAULT_BYPASS;
            r->phase = TRACK_SEGMENT_FAULT;
            r->bypass_stage = TRACK_BYPASS_NONE;
            reset_gyro_loop(r);
            return stop;
        }

        if (r->bypass_stage == TRACK_BYPASS_NONE)
        {
            r->bypass_stage = TRACK_BYPASS_OUT;
        }
        if (r->bypass_stage == TRACK_BYPASS_OUT)
        {
            if (along >= s_out || fabsf(r->offset) >= 0.92f * TRACK_BYPASS_OFFSET_M)
            {
                r->bypass_stage = TRACK_BYPASS_PASS;
            }
        }
        if (r->bypass_stage == TRACK_BYPASS_PASS)
        {
            if (along >= s_pass)
            {
                r->bypass_stage = TRACK_BYPASS_RETURN;
                r->clear_frames = 0U;
            }
        }

        if (r->bypass_stage == TRACK_BYPASS_OUT)
        {
            float u = along / s_out;
            bezier_s_eval(u, s_out, 0.0f, peak_y, &target, &dy_dx, &kappa_ref);
        }
        else if (r->bypass_stage == TRACK_BYPASS_PASS)
        {
            target = peak_y;
            dy_dx = 0.0f;
            kappa_ref = 0.0f;
        }
        else
        {
            float u = (along - s_pass) / rem_return;
            bezier_s_eval(u, rem_return, peak_y, 0.0f, &target, &dy_dx, &kappa_ref);

            /* 视觉重捕防漂移：已清障进入回正末段且连续 3 帧双边看到无黄障白路即可提前接管。 */
            if (new_frame)
            {
                int vis_near = (!o || !(o->valid_mask & VISION_LATERAL_VALID))
                             ? (fabsf(r->offset) < 0.11f)
                             : (fabsf(o->lateral_m) < 0.12f);
                if (along >= s_pass + 0.10f &&
                    measured_road && o && o->element != VISION_ELEMENT_YELLOW && vis_near)
                {
                    if (r->clear_frames < 0xFFU) r->clear_frames++;
                }
                else
                {
                    r->clear_frames = 0U;
                }
            }

            if ((r->goal_m <= 0.03f && measured_road && fabsf(r->offset) < 0.085f) ||
                (r->clear_frames >= 3U && r->goal_m <= 0.12f))
            {
                rejoin = 1;
            }
        }

        if (rejoin)
        {
            r->phase = TRACK_SEGMENT_TRACK;
            r->bypass_stage = TRACK_BYPASS_NONE;
            r->clear_frames = 0U;
            r->last_action = r->distance;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            r->speed_ramp_init = 0U;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        else
        {
            int tight_entry = (r->bypass_stage == TRACK_BYPASS_OUT && r->obstacle_m < 0.35f);
            float active_rpm = (r->lap >= 2U && isfinite(r->target_rpm_lap2) && r->target_rpm_lap2 > 0.0f)
                             ? r->target_rpm_lap2 : r->target_rpm;
            float bypass_v = (isfinite(active_rpm) && active_rpm > 0.0f)
                           ? TRACK_RPM_TO_MPS(Track_ClampRpm(active_rpm)) : 0.55f;
            float k_hdg, omega_cap;
            if (TRACK_BYPASS_SPEED_MPS > 0.0f && TRACK_BYPASS_SPEED_MPS < bypass_v)
            {
                bypass_v = TRACK_BYPASS_SPEED_MPS;
            }
            lat_gain = tight_entry ? 7.0f : 5.5f;
            max_ang = tight_entry ? 0.80f : 0.70f;
            theta_ref = atanf(dy_dx);
            error = limit(theta_ref + atanf(lat_gain * (target - r->offset)), max_ang);
            /* 按当前巡航线速度自适应角速度增益与上限，全速绕黄障不限速且不欠转。 */
            k_hdg = fmaxf(4.8f, 12.0f * bypass_v);
            omega_cap = omega_limit_rad_s(r);
            omega_ff = bypass_v * limit(kappa_ref, 8.0f);
            return make_drive(r, bypass_v,
                              limit(omega_ff + k_hdg * (error - heading), omega_cap),
                              gyro, gyro_ok, dt);
        }
    }

    /* ---- 正常巡线：全圈按设定转速巡航（已删第二圈里程减速），叠加斑马线/路障预减速 ---- */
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
    if (pure_stanley)
    {
        r->straight_m = (r->est_pose_valid && fabsf(r->est_heading_rad) < 0.22f &&
                         (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO))
                      ? (r->straight_m + fmaxf(0.0f, ds)) : 0.0f;
    }
    else
    {
        r->straight_m = (fabsf(r->last_measured_curve) < TRACK_GAP_STRAIGHT_CURVE_MAX &&
                         (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO))
                      ? (r->straight_m + fmaxf(0.0f, ds)) : 0.0f;
    }

    v_target = active_lap_speed_mps(r);
    if (r->ring_active && r->ring.rpm > 0U)
    {
        v_target = TRACK_RPM_TO_MPS(Track_ClampRpm((float)r->ring.rpm));
    }
    base_v = v_target;

#if TRACK_ZEBRA_SLOW_ENABLE
    /* 旧行为：斑马线可见即减速。默认关闭，斑马线只参与计圈。 */
    if (r->zebra_active)
    {
        float v_zebra = fminf(base_v,
                              fmaxf(TRACK_ZEBRA_MIN_SPEED_MPS,
                                    fminf(TRACK_ZEBRA_MAX_SPEED_MPS,
                                          base_v * TRACK_ZEBRA_SPEED_RATIO)));
        if (v_zebra < base_v) base_v = v_zebra;
    }
#endif

    if (r->lap >= 2U && r->red_approach_frames >= TRACK_OBS_APPROACH_FRAMES)
    {
        r->obs_approach = TRACK_APPROACH_RED;
        if (TRACK_RED_APPROACH_SPEED_MPS < base_v) base_v = TRACK_RED_APPROACH_SPEED_MPS;
    }
#if TRACK_YELLOW_BYPASS_ENABLE
    else if (r->yellow_approach_frames >= TRACK_OBS_APPROACH_FRAMES)
    {
        r->obs_approach = TRACK_APPROACH_YELLOW;
        if (TRACK_YELLOW_APPROACH_SPEED_MPS > 0.0f && TRACK_YELLOW_APPROACH_SPEED_MPS < base_v)
        {
            base_v = TRACK_YELLOW_APPROACH_SPEED_MPS;
        }
    }
#endif
    else
    {
        r->obs_approach = TRACK_APPROACH_NONE;
    }

#if TRACK_SUDOKU_ZONE_ENABLE
    /* 第二圈数独区：在红/黄预减速之后取更低的限速。
     * GAP/BYPASS/RED 赛段在到达本段之前已经返回，赛段优先。 */
    if (r->sudoku_zone_active && base_v > TRACK_SUDOKU_SPEED_MPS)
    {
        base_v = TRACK_SUDOKU_SPEED_MPS;
    }
#endif

    speed = curve_lost ? (base_v * TRACK_CURVE_LOST_SPEED_FACTOR) : base_v;

    /*
     * 串级角度外环（延迟对齐航向锁）：
     *   - 急弯自动降低前向线速度、保留较多角速度以收紧等效曲率 k_eff；
     *   - 期望沿有效弧线从拍照时刻走到现在的航向变化 = k_eff · (distance - anchor_dist)
     *   - 实测 200 Hz 陀螺航向变化 = yaw - anchor_yaw，实时修正万向轮甩尾、过冲与帧间漂移。
     */
    r->heading_err = 0.0f;
    if (pure_stanley)
    {
        /*
         * 纯斯坦利模式（屏蔽视觉曲率，采用 Hoffmann 2007 + 差速底盘运动学映射）：
         *   θ_lat = clip(atan(k_y * e_y / (v + v0)), ±0.85 rad)
         *   δ     = clip(ψ_e + θ_lat, ±1.15 rad)
         *   ω_ref = -(k_psi * max(v, 0.35) / 0.55) * tan(δ)
         * 直道小误差下 tan(δ)≈δ 避免画龙；急弯大误差下 tan(δ) 提供充足转向角速度。
         */
        float min_v_cfg = (float)r->nav.curve_min_v_x100 * 0.01f;
        float min_v = fminf(speed, min_v_cfg);
        float v_des = speed;
        float accel_up = (float)r->nav.accel_x100 * 0.01f;
        float decel_down = (float)r->nav.decel_x100 * 0.01f;
        float err_scale = (float)r->nav.err_slow_pct * 0.01f;
        float k_y = (float)(r->ring_active ? r->ring.k_y_x100 : r->nav.k_y_x100) * 0.01f;
        float v0 = (float)r->nav.v0_x100 * 0.01f;
        float k_psi = (float)(r->ring_active ? r->ring.k_psi_x100 : r->nav.k_psi_x100) * 0.01f;
        float v_for_ctrl, v_scale, theta_lat, delta, omega_target = 0.0f;

#if TRACK_ZEBRA_SLOW_ENABLE
        if (r->zebra_active)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
#endif
        if (r->obs_approach == TRACK_APPROACH_RED)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));

        if (r->nav.curve_slow_enable && err_scale > 0.0f && r->est_pose_valid)
        {
            float err_denom = 1.0f
                            + err_scale * (TRACK_ERR_SLOW_PSI_GAIN * fabsf(r->est_heading_rad)
                                         + TRACK_ERR_SLOW_LAT_GAIN * fabsf(r->est_lateral_m));
            float v_err = speed / err_denom;
            if (v_err < v_des) v_des = v_err;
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

        if (r->est_pose_valid)
        {
            if ((uint32_t)(now - r->last_pose_ms) < TRACK_CURVE_HOLD_ANCHOR_MS)
            {
                v_for_ctrl = (r->v_meas_mps > 0.15f) ? r->v_meas_mps : fmaxf(0.15f, speed);
                theta_lat = limit(
                    atanf((k_y * r->est_lateral_m) / (v_for_ctrl + v0)),
                    TRACK_PURE_STANLEY_LAT_MAX);
                delta = limit(r->est_heading_rad + theta_lat, TRACK_PURE_STANLEY_STEER_MAX);
                v_scale = fmaxf(v_for_ctrl, TRACK_PURE_STANLEY_MIN_V_SCALE)
                        / TRACK_PURE_STANLEY_REF_V_MPS;
                omega_target = -(k_psi * v_scale) * tanf(delta);
                r->heading_err = -delta;
            }
            else
            {
                /* 姿态超 200 ms 未刷新：绝不回退曲率，用陀螺航向保持稳住车头。 */
                float hdg_hold = limit(r->est_heading_rad, TRACK_HEADING_ERR_LIMIT_RAD);
                omega_target = -k_psi * hdg_hold;
                r->heading_err = -hdg_hold;
            }
        }
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }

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
        float k_y = (float)(r->ring_active ? r->ring.k_y_x100 : r->nav.k_y_x100) * 0.01f;
        float v0 = (float)r->nav.v0_x100 * 0.01f;
        float ff_gain = (float)r->nav.ff_gain_x100 * 0.01f;
        float k_psi = (float)(r->ring_active ? r->ring.k_psi_x100 : r->nav.k_psi_x100) * 0.01f;
        float v_for_ctrl, theta_lat, angle_err, omega_target;

#if TRACK_ZEBRA_SLOW_ENABLE
        if (r->zebra_active)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
#endif
        if (r->obs_approach == TRACK_APPROACH_RED)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));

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

#if TRACK_ZEBRA_SLOW_ENABLE
        if (r->zebra_active)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
#endif
        if (r->obs_approach == TRACK_APPROACH_RED)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));

        if (r->nav.curve_slow_enable && err_scale > 0.0f && abs_k > TRACK_CURVE_SLOW_START_INV_M)
        {
            float scale = 1.0f / (1.0f + (err_scale * TRACK_CURVE_SLOW_GAIN) * (abs_k - TRACK_CURVE_SLOW_START_INV_M));
            float curved_v = base_v * scale;
            float min_v = fminf(base_v, min_v_cfg);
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
                ? (TRACK_CURVE_OMEGA_KEEP_RATIO * base_v + (1.0f - TRACK_CURVE_OMEGA_KEEP_RATIO) * speed)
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
