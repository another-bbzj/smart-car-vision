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
    if (r->nav_lap2_valid && r->nav_lap2.ay_max_x100 == 0U)
    {
        Track_NavDefaults(&r->nav_lap2);
    }
}

static void ensure_ring_init(TrackState *r)
{
    if (r->ring.rpm == 0U)
    {
        Track_RingDefaults(&r->ring);
    }
    if (r->ring.rpm_lap2 == 0U)
    {
        r->ring.rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
    }
    if (r->ring_lap2_valid && r->ring_lap2.rpm == 0U)
    {
        Track_RingDefaults(&r->ring_lap2);
    }
}

static void ensure_profile_init(TrackState *r)
{
    if (r->profile.lap1_lookahead_px == 0U || r->profile.sudoku_rpm == 0U)
    {
        Track_LapDefaults(&r->profile);
    }
}

uint8_t Track_ActiveSlot(const TrackState *r)
{
    if (!r) return TRACK_SLOT_LAP1_NORMAL;
    return (uint8_t)(((r->lap >= 2U) ? 2U : 0U) + (r->ring_active ? 1U : 0U));
}

uint8_t Track_ActiveYawEnable(const TrackState *r)
{
    if (!r) return 1U;
    return (r->lap >= 2U && r->yaw_lap2_valid) ? r->yaw_enable_lap2 : r->yaw_enable;
}

static const TrackNavParams *active_nav_params(const TrackState *r)
{
    return (r->lap >= 2U && r->nav_lap2_valid) ? &r->nav_lap2 : &r->nav;
}

static const TrackRingParams *active_ring_params(const TrackState *r)
{
    return (r->lap >= 2U && r->ring_lap2_valid) ? &r->ring_lap2 : &r->ring;
}

static const TrackCurveParams *active_curve_params(const TrackState *r)
{
    if (r->curve_slots_valid)
    {
        return &r->curve_slot[Track_ActiveSlot(r)];
    }
    return &r->curve;
}

static float active_yaw_kp(const TrackState *r)
{
    return (r->lap >= 2U && r->yaw_lap2_valid) ? r->yaw_kp_lap2 : r->yaw_kp;
}

static float active_yaw_ki(const TrackState *r)
{
    return (r->lap >= 2U && r->yaw_lap2_valid) ? r->yaw_ki_lap2 : r->yaw_ki;
}

static float active_lap_speed_mps(const TrackState *r)
{
    float active_rpm = (r->lap >= 2U && isfinite(r->target_rpm_lap2) && r->target_rpm_lap2 > 0.0f)
                     ? r->target_rpm_lap2 : r->target_rpm;
    return (isfinite(active_rpm) && active_rpm > 0.0f)
         ? TRACK_RPM_TO_MPS(Track_ClampRpm(active_rpm)) : 0.55f;
}

static float active_ring_speed_mps(const TrackState *r)
{
    uint16_t ring_rpm;
    if (r->lap >= 2U)
    {
        ring_rpm = (r->profile.lap2_ring_rpm > 0U) ? r->profile.lap2_ring_rpm
                 : (r->ring.rpm_lap2 > 0U ? r->ring.rpm_lap2 : r->ring.rpm);
    }
    else
    {
        ring_rpm = (r->ring.rpm > 0U) ? r->ring.rpm : r->profile.lap1_ring_rpm;
    }
    return (ring_rpm > 0U) ? TRACK_RPM_TO_MPS(Track_ClampRpm((float)ring_rpm)) : active_lap_speed_mps(r);
}

static float active_sudoku_speed_mps(const TrackState *r)
{
    uint16_t sud_rpm = (r->profile.sudoku_rpm > 0U) ? r->profile.sudoku_rpm : (uint16_t)TRACK_SUDOKU_SPEED_RPM;
    return TRACK_RPM_TO_MPS(Track_ClampRpm((float)sud_rpm));
}

static float active_yellow_speed_mps(const TrackState *r)
{
    uint16_t y_rpm = (r->profile.yellow_rpm >= TRACK_MIN_RPM)
                   ? r->profile.yellow_rpm : (uint16_t)TRACK_YELLOW_DEFAULT_RPM;
    return TRACK_RPM_TO_MPS(Track_ClampRpm((float)y_rpm));
}

static float active_gap_speed_mps(const TrackState *r)
{
    if (r->profile.gap_rpm >= TRACK_MIN_RPM)
    {
        return TRACK_RPM_TO_MPS(Track_ClampRpm((float)r->profile.gap_rpm));
    }
    return active_lap_speed_mps(r);
}

static float curve_limit_inv_m(const TrackState *r)
{
    const uint16_t milli = active_curve_params(r)->curve_limit_milli;
    return (milli >= TRACK_CURVE_LIMIT_MIN_MILLI && milli <= TRACK_CURVE_LIMIT_MAX_MILLI)
         ? (float)milli * 0.001f : TRACK_CURVE_LIMIT_INV_M;
}

static float omega_limit_rad_s(const TrackState *r)
{
    const uint16_t milli = active_curve_params(r)->omega_limit_milli;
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
    delay_ms = (uint32_t)age_ms + (uint32_t)active_nav_params(r)->vision_lag_ms;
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
    unsigned s;
    memset(r, 0, sizeof(*r));
    r->lap = (TRACK_START_LAP >= 2U) ? 2U : 1U;
    r->lap2_start_m = 0.0f;
    r->target_rpm = TRACK_MPS_TO_RPM(0.55f);
    r->last_gap = r->last_action = -100.0f;
    r->zebra_last_dist = -100.0f;
    Track_CurveDefaults(&r->curve);
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s)
    {
        Track_CurveDefaults(&r->curve_slot[s]);
    }
    Track_NavDefaults(&r->nav);
    Track_NavDefaults(&r->nav_lap2);
    Track_RingDefaults(&r->ring);
    Track_RingDefaults(&r->ring_lap2);
    Track_LapDefaults(&r->profile);
    r->yaw_kp = TRACK_YAW_KP;
    r->yaw_ki = TRACK_YAW_KI;
    r->yaw_enable = 1U;
    r->yaw_kp_lap2 = TRACK_YAW_KP;
    r->yaw_ki_lap2 = TRACK_YAW_KI;
    r->yaw_enable_lap2 = 1U;
}

static void copy_nav_clamped(TrackNavParams *dst, const TrackNavParams *p)
{
    if (p->ay_max_x100 == 0U)
    {
        Track_NavDefaults(dst);
        return;
    }
    dst->stanley_enable  = p->stanley_enable ? 1U : 0U;
    dst->vision_lag_ms   = (uint8_t)clamp_u16(p->vision_lag_ms, 0U, 80U);
    dst->gyro_kd_x100    = (p->gyro_kd_x100 > TRACK_GYRO_KD_MAX_X100) ? TRACK_GYRO_KD_MAX_X100 : p->gyro_kd_x100;
    dst->k_psi_x100      = p->k_psi_x100;
    dst->k_y_x100        = clamp_u16(p->k_y_x100, 0U, 1500U);
    dst->ff_gain_x100    = clamp_u16(p->ff_gain_x100, 0U, 200U);
    dst->vis_alpha_x100  = clamp_u16(p->vis_alpha_x100, 5U, 100U);
    dst->v0_x100         = clamp_u16(p->v0_x100, 5U, 100U);
    dst->ay_max_x100     = clamp_u16(p->ay_max_x100, 50U, 600U);
    dst->heading_kp_x100 = p->heading_kp_x100;
    dst->decel_x100        = clamp_u16(p->decel_x100, 50U, 1000U);
    dst->accel_x100        = clamp_u16(p->accel_x100, 50U, 1000U);
    dst->curve_slow_enable = p->curve_slow_enable ? 1U : 0U;
    if (p->err_slow_pct == 0U) dst->err_slow_pct = 0U;
    else if (p->err_slow_pct <= 45U) dst->err_slow_pct = 30U;
    else if (p->err_slow_pct <= 80U) dst->err_slow_pct = 60U;
    else dst->err_slow_pct = 100U;
    dst->curve_min_outer_rpm  = clamp_u16(p->curve_min_outer_rpm ? p->curve_min_outer_rpm : TRACK_CORNER_MIN_OUTER_RPM, 100U, 800U);
    dst->curve_max_outer_rpm  = clamp_u16(p->curve_max_outer_rpm ? p->curve_max_outer_rpm : TRACK_CORNER_MAX_OUTER_RPM, 100U, 900U);
    if (dst->curve_min_outer_rpm > dst->curve_max_outer_rpm)
    {
        dst->curve_max_outer_rpm = dst->curve_min_outer_rpm;
    }
    dst->pure_stanley_enable = p->pure_stanley_enable ? 1U : 0U;
    dst->reserved[0] = 0U;
    dst->reserved[1] = 0U;
    dst->reserved[2] = 0U;
}

void Track_SetNavParams(TrackState *r, const TrackNavParams *p)
{
    if (!r || !p) return;
    copy_nav_clamped(&r->nav, p);
}

void Track_SetNavParamsLap2(TrackState *r, const TrackNavParams *p)
{
    if (!r || !p) return;
    copy_nav_clamped(&r->nav_lap2, p);
    r->nav_lap2_valid = 1U;
}

void Track_SetYawLap2(TrackState *r, uint8_t enable, float kp, float ki)
{
    if (!r || !isfinite(kp) || kp < 0.0f || !isfinite(ki) || ki < 0.0f || ki > 500.0f)
    {
        return;
    }
    r->yaw_enable_lap2 = enable ? 1U : 0U;
    r->yaw_kp_lap2 = kp;
    r->yaw_ki_lap2 = ki;
    r->yaw_lap2_valid = 1U;
}

static void copy_ring_clamped(TrackRingParams *dst, const TrackRingParams *p)
{
    uint16_t rpm_hi;
    if (p->rpm == 0U)
    {
        Track_RingDefaults(dst);
        return;
    }
    rpm_hi = (uint16_t)fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);
    dst->rpm          = clamp_u16(p->rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    dst->yaw_kp_x100  = p->yaw_kp_x100;
    dst->yaw_ki_x100  = clamp_u16(p->yaw_ki_x100, 0U, 50000U);
    dst->gyro_kd_x100 = (p->gyro_kd_x100 > TRACK_GYRO_KD_MAX_X100) ? TRACK_GYRO_KD_MAX_X100 : p->gyro_kd_x100;
    dst->k_psi_x100   = p->k_psi_x100;
    dst->k_y_x100     = clamp_u16(p->k_y_x100, 0U, 1500U);
    dst->rpm_lap2     = (p->rpm_lap2 > 0U)
                      ? clamp_u16(p->rpm_lap2, (uint16_t)TRACK_MIN_RPM, rpm_hi)
                      : (uint16_t)TRACK_RING_LAP2_DEFAULT_RPM;
}

void Track_SetRingParams(TrackState *r, const TrackRingParams *p)
{
    if (!r || !p) return;
    copy_ring_clamped(&r->ring, p);
    ensure_profile_init(r);
    r->profile.lap1_ring_rpm = r->ring.rpm;
    r->profile.lap2_ring_rpm = r->ring.rpm_lap2;
}

void Track_SetRingParamsLap2(TrackState *r, const TrackRingParams *p)
{
    if (!r || !p) return;
    copy_ring_clamped(&r->ring_lap2, p);
    r->ring_lap2_valid = 1U;
}

uint16_t Track_ClampLookaheadPx(uint16_t px, uint16_t max_px)
{
    uint16_t hi = (max_px >= TRACK_LOOKAHEAD_MIN_PX && max_px <= TRACK_LOOKAHEAD_MAX_PX)
                ? max_px : (uint16_t)TRACK_LOOKAHEAD_MAX_PX;
    if (px < TRACK_LOOKAHEAD_MIN_PX) return (uint16_t)TRACK_LOOKAHEAD_MIN_PX;
    if (px > hi) return hi;
    return px;
}

void Track_SetLapProfile(TrackState *r, const TrackLapProfile *p)
{
    uint16_t rpm_hi;
    if (!r || !p) return;
    if (p->lap1_rpm == 0U || p->lap1_lookahead_px == 0U)
    {
        Track_LapDefaults(&r->profile);
        return;
    }
    rpm_hi = (uint16_t)fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);
    r->profile.lap1_rpm               = clamp_u16(p->lap1_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap1_lookahead_px      = Track_ClampLookaheadPx(p->lap1_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    r->profile.lap1_ring_rpm          = clamp_u16(p->lap1_ring_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap1_ring_lookahead_px = Track_ClampLookaheadPx(p->lap1_ring_lookahead_px, TRACK_RING_LOOKAHEAD_MAX_PX);
    r->profile.lap2_rpm               = clamp_u16(p->lap2_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap2_lookahead_px      = Track_ClampLookaheadPx(p->lap2_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    r->profile.lap2_ring_rpm          = clamp_u16(p->lap2_ring_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap2_ring_lookahead_px = Track_ClampLookaheadPx(p->lap2_ring_lookahead_px, TRACK_RING_LOOKAHEAD_MAX_PX);
    r->profile.sudoku_rpm             = clamp_u16(p->sudoku_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.sudoku_lookahead_px    = Track_ClampLookaheadPx(p->sudoku_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    r->profile.yellow_rpm             = clamp_u16(
        (p->yellow_rpm >= TRACK_MIN_RPM ? p->yellow_rpm : (uint16_t)TRACK_YELLOW_DEFAULT_RPM),
        (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.gap_rpm                = (p->gap_rpm >= TRACK_MIN_RPM)
                                      ? clamp_u16(p->gap_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi)
                                      : 0U;
    {
        uint16_t d_out = clamp_u16(p->diff_out_pct, 0U, (uint16_t)TRACK_DIFF_MAX_PCT);
        uint16_t d_in  = clamp_u16(p->diff_in_pct,  0U, (uint16_t)TRACK_DIFF_MAX_PCT);
        if (d_out == 0U && d_in == 0U)
        {
            d_out = TRACK_DIFF_DEFAULT_PCT;
            d_in  = TRACK_DIFF_DEFAULT_PCT;
        }
        r->profile.diff_out_pct = d_out;
        r->profile.diff_in_pct  = d_in;
    }
    r->target_rpm = (float)r->profile.lap1_rpm;
    r->target_rpm_lap2 = (float)r->profile.lap2_rpm;
    ensure_ring_init(r);
    r->ring.rpm = r->profile.lap1_ring_rpm;
    r->ring.rpm_lap2 = r->profile.lap2_ring_rpm;
    r->ring_lap2.rpm = r->profile.lap2_ring_rpm;
    r->ring_lap2.rpm_lap2 = r->profile.lap2_ring_rpm;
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
    r->curve_slot[TRACK_SLOT_LAP1_NORMAL] = r->curve;
}

void Track_SetCurveSlots(TrackState *r, const TrackCurveParams slots[TRACK_SLOT_COUNT])
{
    unsigned s;
    if (!r || !slots) return;
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s)
    {
        Track_CurveDefaults(&r->curve_slot[s]);
        if (slots[s].curve_limit_milli >= TRACK_CURVE_LIMIT_MIN_MILLI &&
            slots[s].curve_limit_milli <= TRACK_CURVE_LIMIT_MAX_MILLI &&
            slots[s].omega_limit_milli >= TRACK_OMEGA_LIMIT_MIN_MILLI &&
            slots[s].omega_limit_milli <= TRACK_OMEGA_LIMIT_MAX_MILLI)
        {
            r->curve_slot[s].curve_limit_milli = slots[s].curve_limit_milli;
            r->curve_slot[s].omega_limit_milli = slots[s].omega_limit_milli;
        }
    }
    r->curve = r->curve_slot[TRACK_SLOT_LAP1_NORMAL];
    r->curve_slots_valid = 1U;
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
    r->zebra_cross_count = (r->lap >= 2U) ? (uint8_t)TRACK_ZEBRA_LAP2_COUNT : 0U;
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
    float e, raw_d, d_alpha, kp_pwm, ki_pwm, kd_val, p_term, d_term, integ, raw_pwm, out_pwm;

    if (!(dt > 0.0f)) dt = 0.005f;
    r->omega_ref = ref;
    r->omega_gyro = (gyro_ok && isfinite(gyro)) ? gyro : 0.0f;

    /* 原地找线扫摆（ring_failsafe==2 && stage==2/3）时允许在 v=0 下启用陀螺闭环克服静摩擦精准转头。 */
    if (!Track_ActiveYawEnable(r) || !gyro_ok || !isfinite(gyro) ||
        (v < TRACK_YAW_MIN_SPEED_MPS &&
         !(r->ring_failsafe == 2U &&
           (r->ring_fs_recover_stage == 2U || r->ring_fs_recover_stage == 3U))))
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

    /* 真正 S 弯大幅反向（|ω_ref|>=0.45 rad/s）才清积分；直道零点附近微小噪声过零绝不硬清积分，消除直道阶跃抽搐。 */
    if (fabsf(ref) >= 0.45f && ref * r->yaw_integral < 0.0f)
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
        const TrackRingParams *rp = active_ring_params(r);
        kp_pwm = ((float)rp->yaw_kp_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        ki_pwm = ((float)rp->yaw_ki_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        kd_val = (float)rp->gyro_kd_x100 * 0.01f;
    }
    else
    {
        const TrackNavParams *np = active_nav_params(r);
        kp_pwm = active_yaw_kp(r) * TRACK_GYRO_PWM_SCALE;
        ki_pwm = active_yaw_ki(r) * TRACK_GYRO_PWM_SCALE;
        kd_val = (float)np->gyro_kd_x100 * 0.01f;
    }

    p_term = kp_pwm * e;
    d_term = limit(-kd_val * r->gyro_deriv, TRACK_GYRO_PWM_LIMIT);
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
    float peak;

    r->speed_cmd = v;
    out.turn_pwm = gyro_turn_pwm(r, omega_ref, gyro, gyro_ok, v, dt);

    out.target_rpm = v * factor;
    if (out.target_rpm > BOARD_RPM_LIMIT) out.target_rpm = BOARD_RPM_LIMIT;
    if (out.target_rpm < -BOARD_RPM_LIMIT) out.target_rpm = -BOARD_RPM_LIMIT;

    /* 运动学等效左右轮 rpm（同步采用外轮增速/内轮减速不对称差速系数，供速度环纯差速模式与遥测参考）。 */
    {
        float k_out = (r->profile.diff_out_pct == 0U && r->profile.diff_in_pct == 0U)
                    ? 1.0f : ((float)r->profile.diff_out_pct * 0.01f);
        float k_in  = (r->profile.diff_out_pct == 0U && r->profile.diff_in_pct == 0U)
                    ? 1.0f : ((float)r->profile.diff_in_pct * 0.01f);
        float abs_half = 0.5f * TRACK_WIDTH_M * fabsf(r->omega_ref);
        float half_out = abs_half * k_out;
        float half_in  = limit(abs_half * k_in, fabsf(v));
        if (r->omega_ref >= 0.0f)
        {
            out.rpm[0] = (v - half_in)  * factor;
            out.rpm[1] = (v + half_out) * factor;
        }
        else
        {
            out.rpm[0] = (v + half_out) * factor;
            out.rpm[1] = (v - half_in)  * factor;
        }
    }
    peak = fmaxf(fabsf(out.rpm[0]), fabsf(out.rpm[1]));
    if (peak > BOARD_RPM_LIMIT)
    {
        out.rpm[0] *= BOARD_RPM_LIMIT / peak;
        out.rpm[1] *= BOARD_RPM_LIMIT / peak;
    }
    return out;
}

/*
 * 函数名称：accel_limit_by_grip
 * 函数功能：按摩擦椭圆限制弯内纵向加速度上限。
 * 参数说明：r        —— 巡线状态（读取实测车速与当前 nav ay_max）；
 *           k_lat    —— 当前参与控制的横向曲率，1/m；
 *           accel_up —— 标定的纵向加速上限，m/s²。
 * 返回参数：允许的纵向加速度，m/s²；侧向已到抓地极限时返回 0。
 * 备注信息：a_long² + a_lat² <= ay²，侧向越满纵向余量越小；减速不受此限。
 */
static float accel_limit_by_grip(const TrackState *r, float k_lat, float accel_up)
{
#if TRACK_FRICTION_ELLIPSE_ENABLE
    const TrackNavParams *np = active_nav_params(r);
    float ay = (float)np->ay_max_x100 * 0.01f * TRACK_AY_PLAN_MARGIN;
    float v = fabsf(r->v_meas_mps);
    float a_lat = v * v * fabsf(k_lat);
    float rem;

    if (!(ay > 0.0f))
    {
        return accel_up;
    }
    rem = ay * ay - a_lat * a_lat;
    if (rem <= 0.0f)
    {
        return 0.0f;
    }
    rem = sqrtf(rem);
    {
        /* 弯中/出弯限用低加速度，抑制出弯速度过冲与摆尾。 */
        float cap = accel_up;
        if (fabsf(k_lat) > TRACK_CORNER_ACCEL_INV_M && TRACK_CORNER_ACCEL_MPS2 < cap)
        {
            cap = TRACK_CORNER_ACCEL_MPS2;
        }
        return (rem < cap) ? rem : cap;
    }
#else
    (void)r;
    (void)k_lat;
    return accel_up;
#endif
}

/*
 * 函数名称：corner_outer_window
 * 函数功能：按“外轮轮速”限制弯道速度窗口。
 * 参数说明：r        —— 巡线状态（读取差速外轮系数）；
 *           np       —— 当前圈导航参数（外轮最低/最高 rpm）；
 *           k_corner —— 当前弯道曲率，1/m；
 *           base_v   —— 当前巡航基速，m/s；
 *           v_des    —— 规划平均速度，m/s。
 * 返回参数：限制后的平均速度，m/s。
 * 备注信息：外轮速度 = v * (1 + 0.5·轮距·|κ|·k_out)；
 *           最低速不会把平均速度抬到基速以上；|κ|>4 时最低外轮轮速降到
 *           160 rpm（发卡弯例外），否则 500 rpm 在 R≈0.08 m 处物理上不可能。
 */
static float corner_outer_window(const TrackState *r, const TrackNavParams *np,
                                 float k_corner, float base_v, float v_des)
{
    float diff_out = 1.0f;
    float ratio, v_outer, min_rpm, max_rpm;

    if (!(r->profile.diff_out_pct == 0U && r->profile.diff_in_pct == 0U))
    {
        diff_out = (float)r->profile.diff_out_pct * 0.01f;
    }
    ratio = 1.0f + 0.5f * TRACK_WIDTH_M * fabsf(k_corner) * diff_out;
    if (ratio < 1.0f) ratio = 1.0f;

    if (k_corner <= 0.3f)
    {
        return v_des;
    }

    min_rpm = (float)np->curve_min_outer_rpm;
    max_rpm = (float)np->curve_max_outer_rpm;
    if (k_corner > TRACK_HAIRPIN_INV_M && min_rpm > (float)TRACK_HAIRPIN_MIN_OUTER_RPM)
    {
        min_rpm = (float)TRACK_HAIRPIN_MIN_OUTER_RPM;
    }

    v_outer = v_des * ratio;
    {
        float base_outer = base_v * ratio;
        float min_mps = TRACK_RPM_TO_MPS(min_rpm);
        if (min_mps > base_outer) min_mps = base_outer;
        if (v_outer < min_mps) v_outer = min_mps;
    }
    if (k_corner > TRACK_CORNER_MAX_INV_M)
    {
        float max_mps = TRACK_RPM_TO_MPS(max_rpm);
        if (v_outer > max_mps) v_outer = max_mps;
    }
    return v_outer / ratio;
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

static TrackDrive gap_line_drive(TrackState *r, float speed, uint8_t explicit_gap_rpm,
                                 float gyro, uint8_t gyro_ok, float dt)
{
    const float target = explicit_gap_rpm ? speed : fminf(speed, 1.05f);
    const float v = fmaxf(target, r->v_meas_mps);
    const float look = fminf(0.68f, fmaxf(0.38f, v * 0.36f));
    const float aim = atan2f(-r->gap_left_m, look);
    const float heading = r->yaw - r->gap_axis_yaw;
    const float omega = 2.0f * v * sinf(aim - heading) / look;
    return make_drive(r, target, limit(omega, 4.0f), gyro, gyro_ok, dt);
}

static uint32_t obs_sample_ms(const CarVisionObservation *o, uint32_t now)
{
    uint32_t ref_ms = now;
    if (o && o->received_ms != 0U && (uint32_t)(now - o->received_ms) <= VIS_MAX_AGE_MS)
    {
        ref_ms = o->received_ms;
    }
    if (o && o->processing_age_ms > 0U)
    {
        return (ref_ms >= (uint32_t)o->processing_age_ms)
             ? (ref_ms - (uint32_t)o->processing_age_ms)
             : 0U;
    }
    return ref_ms;
}

/* 只监测首段转向响应。左正右负，实际转角由融合航向给出，不能用指令积分代替。
 * 普通直道包、重复序号和估计包都不能重新设定起点。 */
static int entry_response_missed(TrackState *r, float ds)
{
    float actual, expected;
    if (!r->entry_watch) return 0;
    r->entry_travel_m += fmaxf(0.0f, ds);
    actual = (r->yaw - r->entry_start_yaw) * (r->entry_k > 0.0f ? 1.0f : -1.0f);
    if (actual >= TRACK_ENTRY_MIN_YAW_RAD)
    {
        r->entry_confirmed = 1U;
        r->entry_watch = r->entry_recover = 0U;
        return 0;
    }
    expected = fabsf(r->entry_k) * r->entry_travel_m;
    if (r->entry_travel_m >= TRACK_ENTRY_RESPONSE_M && actual < 0.5f * expected)
        r->entry_recover = 1U;
    return r->entry_travel_m >= TRACK_ENTRY_MAX_M;
}

TrackDrive Track_Step(TrackState *r, const CarVisionObservation *o,
                      float dl, float dr, float dt,
                      float gyro, uint8_t gyro_ok, uint8_t stationary, uint32_t now)
{
    TrackDrive stop = {{0.0f, 0.0f}, 0.0f, 0.0f};
    float ds = 0.5f * (dl + dr);
    float dyaw = (dr - dl) / TRACK_WIDTH_M;
    float s, speed, heading, along;
    float v_target, base_v;
    int road, measured_road, new_frame, in_window;
    int pure_stanley;
    int curve_lost = 0;
    int gap_align = 0;

    if (r->phase == TRACK_SEGMENT_FINISHED || r->phase == TRACK_SEGMENT_FAULT)
    {
        reset_gyro_loop(r);
        return stop;
    }

    if (!(dt > 0.0f) || !isfinite(dt))
    {
        r->fault_reason = TRACK_FAULT_PERIOD;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
    /* 偶发单拍周期抖动（如 16..50 ms）钳位平滑过渡，不再莫名其妙判赛段故障锁停！ */
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.025f) dt = 0.025f;
    ensure_nav_init(r);
    ensure_ring_init(r);
    ensure_profile_init(r);
    pure_stanley = active_nav_params(r)->pure_stanley_enable ? 1 : 0;

    /* 航向融合：陀螺短时更可信（85%），轮速差在丢陀螺时兜底（15%）。 */
    if (gyro_ok && isfinite(gyro)) dyaw = 0.85f * gyro * dt + 0.15f * dyaw;
    r->yaw += dyaw;
    r->distance += ds;
    if (r->phase == TRACK_SEGMENT_TRACK && entry_response_missed(r, ds))
    {
        r->fault_reason = TRACK_FAULT_RING_ENTRY;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
    if (r->gap_edge_samples)
    {
        const float mid = r->yaw - 0.5f * dyaw - r->gap_axis_yaw;
        r->gap_along_m += ds * cosf(mid);
        r->gap_left_m += ds * sinf(mid);
        if (r->phase != TRACK_SEGMENT_GAP && now - r->gap_edge_ms > TRACK_GAP_CONFIRM_TIMEOUT_MS)
            r->gap_edge_samples = 0U;
    }

    /* ---- 车尾完全越过斑马线最前端：纯斑马线计圈与完赛（无任何里程阈值强制切圈/完赛） ----
     * 摄像头首次确认斑马线即记录参考点到斑马线最前端的距离并锁存目标里程；
     * 5 ms 编码器递推直至车尾完全越过最前端（seen_far + 车尾 + 余量）：
     *   - 第 1 次过斑马线（起跑线）：保持第 1 圈速度与预瞄；
     *   - 第 2 次过斑马线：该拍切入第 2 圈，启用第 2 圈速度与预瞄（过线前绝不提前切速、不减速）；
     *   - 第 3 次过斑马线：该拍立即判定完赛停车！ */
    if (r->zebra_seen_valid)
    {
        const float need = r->zebra_seen_far_m + TRACK_ZEBRA_REAR_M + TRACK_ZEBRA_CROSS_MARGIN_M;
        if ((r->distance - r->zebra_seen_odom) >= need &&
            (r->zebra_cross_count == 0U ||
             (r->distance - r->zebra_cross_odom) >= TRACK_ZEBRA_CROSS_COOLDOWN_M))
        {
            r->zebra_seen_valid = 0U;
            r->zebra_active = 0U;
            r->zebra_frames = 0U;
            if (r->zebra_cross_count < 0xFFU) r->zebra_cross_count++;
            r->zebra_cross_odom = r->distance;
#if TRACK_LAP_EVENT_ENABLE
            if (r->zebra_cross_count >= TRACK_ZEBRA_FINISH_COUNT)
            {
                /* 第 3 次车尾越过斑马线最前端：正式完赛，立即停车。 */
                r->phase = TRACK_SEGMENT_FINISHED;
                r->bypass_stage = TRACK_BYPASS_NONE;
                r->obs_approach = TRACK_APPROACH_NONE;
                reset_gyro_loop(r);
                return stop;
            }
            if (r->lap < 2U && r->zebra_cross_count >= TRACK_ZEBRA_LAP2_COUNT)
            {
                /* 第 2 次车尾越过斑马线最前端：正式切入第二圈并开始使用第二圈速度与预瞄。 */
                r->lap = 2U;
                r->lap2_start_m = r->distance;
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
    /* 黄障回正后的急弯入口缓冲限速到期：按里程或时间任一满足即平滑恢复巡航。 */
    if (r->yellow_post_active &&
        (r->distance >= r->yellow_post_until_odom ||
         (uint32_t)(now - r->yellow_post_entry_ms) >= TRACK_BYPASS_POST_HOLD_MS))
    {
        r->yellow_post_active = 0U;
    }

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

    /* 已彻底删除按里程判定第二圈与按里程判定完赛：仅以过斑马线次数（2 进二圈 / 3 完赛）为准。 */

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
        r->ring_last_measured_ms = now;
        r->ring_last_valid_cmd_ms = now;
        r->ring_last_measured_odom = r->distance;
        r->ring_last_valid_cmd_odom = r->distance;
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
        uint32_t sample_ms = obs_sample_ms(o, now);
        uint8_t obs_fresh_rx = (o->processing_age_ms < TRACK_RING_FS_BLIND_MAX_MS) &&
                               (o->received_ms == 0U || (uint32_t)(now - o->received_ms) < TRACK_RING_FS_BLIND_MAX_MS);
        new_frame = !r->have_sequence || o->sequence != r->last_sequence;
        r->last_sequence = o->sequence;
        r->have_sequence = 1U;

        if (pure_stanley)
        {
            road = o->element != VISION_ELEMENT_GAP &&
                   ((o->valid_mask & VISION_LATERAL_VALID) != 0U) &&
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
                    float vis_alpha = (float)active_nav_params(r)->vis_alpha_x100 * 0.01f;
                    r->est_heading_rad += vis_alpha * (vis_hdg_now - r->est_heading_rad);
                    r->est_lateral_m += vis_alpha * (vis_lat_now - r->est_lateral_m);
                }
                r->last_pose_ms = sample_ms;
            }
            if (new_frame && measured_road)
            {
                r->last_road_ms = sample_ms;
            }
        }
        else
        {
            road = (o->valid_mask & VISION_CURVATURE_VALID) && o->confidence >= 0.35f;
            measured_road = road && !(o->valid_mask & VISION_CURVATURE_ESTIMATED);
#if TRACK_ESTIMATED_CURVE_MAX_MS > 0
            if (measured_road || (road && r->phase == TRACK_SEGMENT_TRACK && r->ring_failsafe < 2U &&
                                  (uint32_t)(now - r->last_road_ms) < TRACK_ESTIMATED_CURVE_MAX_MS))
#else
            if (measured_road || (road && r->phase == TRACK_SEGMENT_TRACK && r->ring_failsafe < 2U))
#endif
            {
                r->curve_pp = o->curvature_inv_m;
                r->last_curve = limit(o->curvature_inv_m, curve_limit_inv_m(r));
                r->curve_estimated = (o->valid_mask & VISION_CURVATURE_ESTIMATED) ? 1U : 0U;
                r->have_curve = 1U;
                if (new_frame)
                {
                    r->last_curve_ms = sample_ms;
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

                /* 远端预瞄曲率（v3）：只用于速度规划提前减速，不进入转向几何。 */
                if (o->valid_mask & VISION_FAR_CURVATURE_VALID)
                {
                    r->curve_far = limit(o->far_curvature_inv_m, curve_limit_inv_m(r));
                    r->far_curve_valid = 1U;
                }
                else
                {
                    r->far_curve_valid = 0U;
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
                        float vis_alpha = (float)active_nav_params(r)->vis_alpha_x100 * 0.01f;
                        r->est_heading_rad += vis_alpha * (vis_hdg_now - r->est_heading_rad);
                        r->est_lateral_m += vis_alpha * (vis_lat_now - r->est_lateral_m);
                    }
                    r->last_pose_ms = sample_ms;
                }
                else if (road)
                {
                    r->est_pose_valid = 0U;
                }
            }
            if (new_frame && measured_road)
            {
                r->last_measured_curve = r->last_curve;
                r->last_road_ms = sample_ms;
            }
        }
        if (new_frame && o->element == VISION_ELEMENT_RING)
        {
            uint8_t was_armed = r->ring_fs_armed;
            r->ring_active = 1U;
            r->last_ring_ms = now;
            if (obs_fresh_rx && measured_road && (o->valid_mask & VISION_DISTANCE_VALID) &&
                o->distance_m > 0.0f && !r->entry_confirmed)
                r->entry_braking = 1U;
            /* Ring + 有效距离 0 表示已到转入点。仅新的实测曲率可启动监测。 */
            if (!r->entry_watch && !r->entry_confirmed && r->phase == TRACK_SEGMENT_TRACK &&
                obs_fresh_rx && measured_road && !pure_stanley &&
                (o->valid_mask & VISION_DISTANCE_VALID) && o->distance_m == 0.0f &&
                fabsf(o->curvature_inv_m) >= 0.65f && (r->entry_braking || ds >= TRACK_ENTRY_FAST_MPS * dt))
            {
                r->entry_watch = 1U;
                r->entry_start_yaw = r->yaw;
                r->entry_travel_m = 0.0f;
                r->entry_k = o->curvature_inv_m;
            }
            r->ring_fs_armed = 1U;
            if (!was_armed) r->ring_fs_recovery_frames = 0U;
            if (!was_armed)
            {
                float anchor_d = r->anchor_valid ? r->anchor_dist : r->distance;
                r->ring_last_measured_ms = measured_road ? sample_ms : (r->have_curve ? r->last_road_ms : sample_ms);
                r->ring_last_measured_odom = measured_road ? anchor_d : r->distance;
                r->ring_last_valid_cmd_ms = (road && obs_fresh_rx) ? now : (r->have_curve ? r->last_curve_ms : now);
                r->ring_last_valid_cmd_odom = (road && obs_fresh_rx) ? r->distance : r->distance;
            }
        }
        if (new_frame && r->ring_fs_armed)
        {
            float anchor_d = r->anchor_valid ? r->anchor_dist : r->distance;
            if (measured_road && obs_fresh_rx)
            {
                if ((r->ring_active || o->element == VISION_ELEMENT_RING) &&
                    fabsf(o->curvature_inv_m) >= 0.35f)
                {
                    r->ring_last_turn_sign = (o->curvature_inv_m > 0.0f) ? 1 : -1;
                }
                r->ring_last_measured_ms = sample_ms;
                r->ring_last_measured_odom = anchor_d;
                r->ring_last_valid_cmd_ms = now;
                r->ring_last_valid_cmd_odom = r->distance;
                if (r->ring_failsafe == 2U)
                {
                    if (r->ring_fs_recovery_frames < 0xFFU) r->ring_fs_recovery_frames++;
                    if (r->ring_fs_recovery_frames >= TRACK_RING_FS_RECOVERY_FRAMES)
                    {
                        r->ring_failsafe = 0U;
                        r->ring_fs_recovery_frames = 0U;
                        r->ring_fs_recover_stage = 0U;
                        r->ring_fs_stop_ms = 0U;
                        r->ring_fs_recover_ms = 0U;
                        r->ring_fs_hint_ms = 0U;
                        if (o->element != VISION_ELEMENT_RING && !r->ring_active)
                        {
                            r->ring_fs_armed = 0U;
                        }
                    }
                }
                else
                {
                    r->ring_failsafe = 0U;
                    r->ring_fs_recover_stage = 0U;
                    r->ring_fs_stop_ms = 0U;
                    r->ring_fs_recover_ms = 0U;
                    r->ring_fs_hint_ms = 0U;
                    if (o->element != VISION_ELEMENT_RING && !r->ring_active)
                    {
                        if (r->ring_fs_recovery_frames < 0xFFU) r->ring_fs_recovery_frames++;
                        if (r->ring_fs_recovery_frames >= TRACK_RING_FS_RECOVERY_FRAMES)
                        {
                            r->ring_fs_armed = 0U;
                            r->ring_fs_recovery_frames = 0U;
                        }
                    }
                    else
                    {
                        r->ring_fs_recovery_frames = 0U;
                    }
                }
            }
            else
            {
                /* 估计包或无效包均不得刷新实测时钟/里程，也不得累加恢复计数。 */
                r->ring_fs_recovery_frames = 0U;
                if (road && obs_fresh_rx)
                {
                    if (r->ring_failsafe < 2U)
                    {
                        r->ring_last_valid_cmd_ms = now;
                        r->ring_last_valid_cmd_odom = r->distance;
                    }
                    else
                    {
                        /* 失效停车后记录新鲜估计方向（如 DRIFT_RECOVER/单边），供静止后受控低速回正脱困。 */
                        r->ring_fs_hint_curve = limit(o->curvature_inv_m, curve_limit_inv_m(r));
                        r->ring_fs_hint_ms = now;
                    }
                }
            }
        }
        /* 使用拍摄时刻的车体航向，减去车头相对赛道的夹角。只有近期直道帧可建立基准。 */
        if (new_frame && r->phase == TRACK_SEGMENT_TRACK && measured_road)
        {
            if (o->element == VISION_ELEMENT_NONE && !r->ring_active &&
                (o->valid_mask & VISION_HEADING_VALID) && isfinite(o->heading_rad) &&
                fabsf(o->heading_rad) <= 0.22f && fabsf(r->last_measured_curve) < TRACK_GAP_STRAIGHT_CURVE_MAX &&
                (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO))
            {
                const float road_yaw = r->anchor_yaw - o->heading_rad;
                if (r->gap_road_samples == 0U || now - r->gap_road_ms > TRACK_GAP_CONFIRM_TIMEOUT_MS ||
                    fabsf(road_yaw - r->gap_road_yaw) > 0.10f)
                {
                    r->gap_road_yaw = road_yaw;
                    r->gap_road_samples = 1U;
                }
                else
                {
                    r->gap_road_yaw += 0.5f * (road_yaw - r->gap_road_yaw);
                    r->gap_road_samples = 2U;
                }
                r->gap_road_ms = now;
            }
            else r->gap_road_samples = 0U;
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
        r->entry_confirmed = 0U;
        r->entry_braking = 0U;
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
                int cooldown_ok = (r->zebra_cross_count == 0U ||
                                   (r->distance - r->zebra_cross_odom) >= TRACK_ZEBRA_CROSS_COOLDOWN_M);
                r->zebra_active = 1U;
                r->zebra_last_dist = r->distance;
                r->zebra_last_active_ms = now;
                /* 首次确认即锁存车体到斑马线最前端（远边）的距离与世界里程坐标；
                 * 仅在斑马线仍完整处于视野中距（0.32..1.35 m）时做温和融合精修，
                 * 近距裁切（<0.32 m）或进入车底盲区后锁定目标里程不再覆盖，由 200Hz 编码器精准过线！ */
                if (cooldown_ok)
                {
                    if (o->valid_mask & VISION_DISTANCE_VALID)
                    {
                        uint32_t rx_age_ms = 0U;
                        if (o->received_ms != 0U)
                        {
                            uint32_t dt_rx = (uint32_t)(now - o->received_ms);
                            if (dt_rx <= VIS_MAX_AGE_MS) rx_age_ms = dt_rx;
                        }
                        const float lag_s = fminf(0.250f,
                            ((float)o->processing_age_ms +
                             (float)rx_age_ms +
                             (float)active_nav_params(r)->vision_lag_ms) * 0.001f);
                        const float lag_m = fmaxf(0.0f, r->v_meas_mps) * lag_s;
                        const float obs_odom = r->distance - lag_m;
                        const float new_far_odom = obs_odom + o->distance_m;
                        if (!r->zebra_seen_valid)
                        {
                            r->zebra_seen_odom = obs_odom;
                            r->zebra_seen_far_m = o->distance_m;
                            r->zebra_seen_valid = 1U;
                        }
                        else if (o->distance_m >= TRACK_ZEBRA_REFINE_MIN_M &&
                                 o->distance_m <= TRACK_ZEBRA_REFINE_MAX_M)
                        {
                            const float old_far_odom = r->zebra_seen_odom + r->zebra_seen_far_m;
                            if (fabsf(new_far_odom - old_far_odom) <= 0.45f)
                            {
                                const float fused_far_odom = 0.65f * old_far_odom + 0.35f * new_far_odom;
                                r->zebra_seen_odom = obs_odom;
                                r->zebra_seen_far_m = fmaxf(0.0f, fused_far_odom - obs_odom);
                            }
                        }
                    }
                    else if (!r->zebra_seen_valid)
                    {
                        r->zebra_seen_odom = r->distance;
                        r->zebra_seen_far_m = TRACK_ZEBRA_DEFAULT_FAR_M;
                        r->zebra_seen_valid = 1U;
                    }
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
            const unsigned pose_bits = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
            if (in_window && !road && !r->ring_active && !r->ring_fs_armed && !r->zebra_active &&
                r->distance - r->last_gap > TRACK_LAP_M * 0.75f &&
                o->element == VISION_ELEMENT_GAP && o->valid_mask == pose_bits &&
                o->confidence >= 0.8f && fabsf(o->heading_rad) <= 1.18f &&
                fabsf(o->lateral_m) <= 0.34f && o->distance_m >= 0.09f && o->distance_m <= 0.60f)
            {
                anchor_from_history(r, o->processing_age_ms);
                const float axis = r->anchor_yaw - o->heading_rad;
                const float lag = r->distance - r->anchor_dist;
                const float mid = o->heading_rad + 0.5f * (r->yaw - r->anchor_yaw);
                const float x = -o->distance_m + lag * cosf(mid);
                const float y = o->lateral_m + lag * sinf(mid);
                const int matches = r->gap_edge_samples && fabsf(axis - r->gap_axis_yaw) < 0.12f &&
                    fabsf(x - r->gap_along_m) < 0.08f && fabsf(y - r->gap_left_m) < 0.065f;
                r->gap_edge_samples = matches ? 2U : 1U;
                r->gap_edge_ms = now;
                r->gap_axis_yaw = axis;
                r->gap_along_m = x;
                r->gap_left_m = y;
                r->anchor_valid = 0U;
            }
            else r->gap_edge_samples = 0U;
            int gap_straight_ok = (!r->have_curve || fabsf(r->last_curve) < TRACK_GAP_MAX_ENTRY_CURVE) &&
                                  (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO);
            int gap_seen = !road && !r->zebra_active && !r->ring_active && !r->ring_fs_armed &&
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

        const int gap_eligible = in_window && r->distance - r->last_gap > TRACK_LAP_M * 0.75f &&
            (TRACK_GAP_ENTRY_M > 0.0f || r->straight_m >= TRACK_GAP_MIN_STRAIGHT_M);
        gap_align = gap_eligible && !road && r->gap_frames > 0U && r->gap_road_samples >= 2U &&
            now - r->gap_road_ms <= TRACK_GAP_CONFIRM_TIMEOUT_MS &&
            fabsf(r->gap_road_yaw - r->yaw) <= 0.22f;
        if (r->gap_edge_samples >= 2U || (r->gap_frames >= TRACK_GAP_CONFIRM_FRAMES && gap_eligible))
        {
            enter(r, TRACK_SEGMENT_GAP, now);
            if (r->gap_edge_samples >= 2U) r->entry_yaw = r->gap_axis_yaw;
            else {
                r->gap_edge_samples = 0U;
                if (gap_align) r->entry_yaw = r->gap_road_yaw;
            }
            r->gap_road_samples = 0U;
            r->last_gap = r->distance;
        }
#if TRACK_YELLOW_BYPASS_ENABLE
        else if (r->yellow_frames >= TRACK_YELLOW_CONFIRM_FRAMES &&
                 (!r->have_curve || fabsf(r->last_curve) < TRACK_BYPASS_MAX_ENTRY_CURVE) &&
                 (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_BYPASS_MAX_ENTRY_GYRO))
        {
            float obs_d = fmaxf(0.25f, fminf(r->yellow_dist_m, 0.80f));
            /* 严格使用入障瞬间的纯陀螺直道航向与零横向偏移（彻底删除 bend_ahead，
             * 杜绝残留弯道曲率把陀螺基准歪向左 40° 导致直碾黄盘后再猛左拐冲进环岛！）。 */
            enter(r, TRACK_SEGMENT_BYPASS, now);
            r->entry_yaw = r->yaw;
            r->offset = 0.0f;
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
            /* 超时直接放行回巡线，不再莫名锁死赛段故障停车。 */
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
        reset_gyro_loop(r);
        return stop;
    }

    heading = r->yaw - r->entry_yaw;

    /* GAP：有端面坐标时跟踪虚拟直线，否则沿用直道航向保持。 */
    if (r->phase == TRACK_SEGMENT_GAP)
    {
        if (r->gap_edge_samples >= 2U) s = r->gap_along_m;
        if (s > 2.20f || now - r->entered_ms > 8000U)
        {
            /* 断路超距/超时直接交回正常巡线重新抓线，绝不锁故障瘫痪！ */
            r->phase = TRACK_SEGMENT_TRACK;
            r->gap_edge_samples = 0U;
            r->straight_m = 0.0f;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            r->speed_ramp_init = 0U;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        else
        {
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
                const uint8_t has_gap_rpm = (uint8_t)(r->profile.gap_rpm >= TRACK_MIN_RPM);
                float gap_v = active_gap_speed_mps(r);
                if (!has_gap_rpm && TRACK_GAP_SPEED_MPS > 0.0f && TRACK_GAP_SPEED_MPS < gap_v)
                {
                    gap_v = TRACK_GAP_SPEED_MPS;
                }
                if (r->gap_edge_samples >= 2U)
                    return gap_line_drive(r, gap_v, has_gap_rpm, gyro, gyro_ok, dt);
                return make_drive(r, gap_v, limit(-3.5f * heading, 1.8f), gyro, gyro_ok, dt);
            }
            r->phase = TRACK_SEGMENT_TRACK;
            r->gap_edge_samples = 0U;
            r->straight_m = 0.0f;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            r->speed_ramp_init = 0U;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
    }

    /* ---- BYPASS 段：200Hz 陀螺仪固定角度 + 编码器里程三段式闭环右绕（全程屏蔽视觉防抓邻道/十字） ----
     *   1) OUT    : 固定右偏航角 (-26°) 精准切出至横向偏移 -0.21 m（右绕远离左侧 15cm 紧邻环岛）；
     *   2) PASS   : 陀螺锁 0° 平行直行清尾越过黄障 (+0.18 m)，完全无视镜头中任何邻道或十字；
     *   3) RETURN : 固定左偏航角 (+24°) 精准回正到原赛道中心线 (offset≈0, heading≈0) 再交回视觉巡线。 */
    if (r->phase == TRACK_SEGMENT_BYPASS)
    {
        float side = TRACK_BYPASS_SIDE;
        float peak_y = side * TRACK_BYPASS_OFFSET_M;
        float s_out = fmaxf(0.26f, r->obstacle_m + 0.04f);
        float s_pass = r->obstacle_m + TRACK_BYPASS_CLEAR_M;
        float theta_des = 0.0f;
        int rejoin = 0;

        r->offset += ds * sinf(heading);
        r->goal_m -= ds * cosf(heading);
        along = r->obstacle_m + TRACK_BYPASS_AFTER_M - r->goal_m;

        /* 超时或超距不再锁死故障，直接平滑交回正常视觉巡线。 */
        if (now - r->entered_ms > TRACK_BYPASS_TIMEOUT_MS ||
            fabsf(heading) > 1.55f || r->goal_m < -0.35f)
        {
            rejoin = 1;
        }
        else
        {
            if (r->bypass_stage == TRACK_BYPASS_NONE)
            {
                r->bypass_stage = TRACK_BYPASS_OUT;
            }
            if (r->bypass_stage == TRACK_BYPASS_OUT)
            {
                if (side * r->offset >= 0.90f * TRACK_BYPASS_OFFSET_M || along >= s_out)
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
                /* 阶段 1：干脆外切右偏航角（-32°，近距自动加大至 -38°），尽快达到安全右偏 0.23 m 并收平。 */
                float lat_err = peak_y - r->offset;
                float out_ang = (r->obstacle_m < 0.48f) ? 0.66f : TRACK_BYPASS_OUT_ANGLE_RAD;
                theta_des = limit(5.0f * lat_err, out_ang);
            }
            else if (r->bypass_stage == TRACK_BYPASS_PASS)
            {
                /* 阶段 2：陀螺航向锁 0° 平行越障清尾（+0.15 m），完全屏蔽镜头邻道/十字干扰。 */
                float lat_err = peak_y - r->offset;
                theta_des = limit(2.5f * lat_err, 0.16f);
            }
            else
            {
                /* 阶段 3（两级回切+严格拉直）：
                 *   3a 远中线（|offset| > 5.5 cm）：干脆回切（+31°）快速收拢；
                 *   3b 近中线（|offset| <= 5.5 cm）：切入强阻尼拉直（限幅 ±8°），必须车头彻底回正（|heading|<4.9°）
                 *      才允许交回视觉，彻底解决“车身还没回正就冲进后方 180° 急弯”的问题！ */
                float lat_err = 0.0f - r->offset;
                if (fabsf(r->offset) <= TRACK_BYPASS_ALIGN_OFFSET_M)
                {
                    theta_des = limit(2.2f * lat_err, 0.14f);
                }
                else
                {
                    theta_des = limit(4.5f * lat_err, TRACK_BYPASS_RET_ANGLE_RAD);
                }

                if (new_frame)
                {
                    int vis_near = (!o || !(o->valid_mask & VISION_LATERAL_VALID))
                                 ? (fabsf(r->offset) < 0.045f)
                                 : (fabsf(o->lateral_m) < 0.065f);
                    if (along >= s_pass + 0.14f &&
                        fabsf(r->offset) < 0.050f &&
                        fabsf(heading) < TRACK_BYPASS_REJOIN_HEADING_RAD &&
                        measured_road && o && o->element != VISION_ELEMENT_YELLOW && vis_near)
                    {
                        if (r->clear_frames < 0xFFU) r->clear_frames++;
                    }
                    else
                    {
                        r->clear_frames = 0U;
                    }
                }

                if ((r->goal_m <= 0.04f && fabsf(r->offset) < 0.045f &&
                     fabsf(heading) < TRACK_BYPASS_REJOIN_HEADING_RAD) ||
                    (r->clear_frames >= 3U && fabsf(r->offset) < 0.050f &&
                     fabsf(heading) < TRACK_BYPASS_REJOIN_HEADING_RAD) ||
                    (r->goal_m <= -0.15f))
                {
                    rejoin = 1;
                }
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
            /* 保留 speed_ramp_init 与速度状态，并开启 0.35 m 出障缓冲限速，平稳把车送进后方 180° 急弯！ */
            r->yellow_post_active = 1U;
            r->yellow_post_until_odom = r->distance + TRACK_BYPASS_POST_HOLD_M;
            r->yellow_post_entry_ms = now;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        else
        {
            float bypass_v = active_lap_speed_mps(r);
            float v_yellow = active_yellow_speed_mps(r);
            float omega_cap = omega_limit_rad_s(r);
            float omega_ref_bypass;
            if (v_yellow < bypass_v) bypass_v = v_yellow;
            if (TRACK_BYPASS_SPEED_MPS > 0.0f && TRACK_BYPASS_SPEED_MPS < bypass_v)
            {
                bypass_v = TRACK_BYPASS_SPEED_MPS;
            }
            /* 平滑斜坡降速至黄障目标转速，防急刹打滑，同时以 8.5 航向增益让车头干脆贴合目标角并彻底拉直。 */
            if (!r->speed_ramp_init)
            {
                r->speed_cmd = bypass_v;
                r->speed_ramp_init = 1U;
            }
            else
            {
                const TrackNavParams *np_b = active_nav_params(r);
                float max_up = ((float)np_b->accel_x100 * 0.01f) * dt;
                float max_down = fmaxf((float)np_b->decel_x100 * 0.01f, TRACK_YELLOW_DECEL_MPS2) * dt;
                if (bypass_v > r->speed_cmd + max_up) r->speed_cmd += max_up;
                else if (bypass_v < r->speed_cmd - max_down) r->speed_cmd -= max_down;
                else r->speed_cmd = bypass_v;
            }
            omega_ref_bypass = limit(8.5f * (theta_des - heading), omega_cap);
            return make_drive(r, r->speed_cmd, omega_ref_bypass, gyro, gyro_ok, dt);
        }
    }

    /* ---- 独立环岛失效保护（仅覆盖环岛保护域，不打开全局丢线停车宏，不串入普通断路盲走） ---- */
    if (r->phase == TRACK_SEGMENT_TRACK && r->ring_fs_armed)
    {
        uint32_t est_age_ms = (now >= r->ring_last_measured_ms) ? (now - r->ring_last_measured_ms) : 0U;
        float est_dist_m = fmaxf(0.0f, r->distance - r->ring_last_measured_odom);
        uint32_t blind_age_ms = (now >= r->ring_last_valid_cmd_ms) ? (now - r->ring_last_valid_cmd_ms) : 0U;
        float blind_dist_m = fmaxf(0.0f, r->distance - r->ring_last_valid_cmd_odom);
        int blind_expired = (blind_age_ms >= TRACK_RING_FS_BLIND_MAX_MS) ||
                            (blind_dist_m >= TRACK_RING_FS_BLIND_MAX_M);
        int est_expired = (est_age_ms >= TRACK_RING_FS_EST_MAX_MS) ||
                          (est_dist_m >= TRACK_RING_FS_EST_MAX_M);
        if (r->ring_failsafe == 2U || blind_expired || est_expired)
        {
            uint8_t link_fresh = (o != NULL &&
                                  o->processing_age_ms < TRACK_RING_FS_BLIND_MAX_MS &&
                                  (o->received_ms == 0U || (uint32_t)(now - o->received_ms) < TRACK_RING_FS_BLIND_MAX_MS) &&
                                  o->element != VISION_ELEMENT_GAP) ? 1U : 0U;
            if (r->ring_failsafe != 2U)
            {
                r->ring_failsafe = 2U;
                r->ring_fs_recover_stage = 0U;
                r->ring_fs_stop_ms = 0U;
                r->ring_fs_recover_ms = 0U;
                r->ring_fs_hint_ms = 0U;
            }
            r->degraded = 1U;
            r->last_curve = 0.0f;
            r->curve_target = 0.0f;
            r->curve_cmd = 0.0f;
            r->anchor_valid = 0U;
            r->est_pose_valid = 0U;
            r->heading_err = 0.0f;
            if (!r->speed_ramp_init)
            {
                r->speed_cmd = fmaxf(0.0f, r->v_meas_mps);
                r->speed_ramp_init = 1U;
            }
            if (r->ring_fs_stop_ms == 0U)
            {
                r->speed_cmd -= TRACK_RING_FS_DECEL_MPS2 * dt;
                if (r->speed_cmd <= 0.01f)
                {
                    r->speed_cmd = 0.0f;
                    r->ring_fs_stop_ms = (now != 0U) ? now : 1U;
                    reset_gyro_loop(r);
                    return stop;
                }
                return make_drive(r, r->speed_cmd, 0.0f, gyro, gyro_ok, dt);
            }
            /* 已完全刹停：若链路断开/过旧、正在等第 2~3 帧实测确认、未满静止确认窗或自救已耗尽，保持纯停车。 */
            if (!link_fresh || r->ring_fs_recovery_frames > 0U ||
                r->ring_fs_recover_stage >= 4U ||
                (uint32_t)(now - r->ring_fs_stop_ms) < TRACK_RING_FS_SETTLE_MS)
            {
                r->speed_cmd = 0.0f;
                reset_gyro_loop(r);
                return stop;
            }
            /* 链路新鲜且车身停稳超过 350 ms：执行受控回正自救（杜绝出环未回正卡死不动需手拨）：
             *   - 阶段 1（有视觉估计指引，如 DRIFT_RECOVER/单边）：0.18 m/s 低速回正爬行（限距 0.38 m / 1.8 s / ±55°）；
             *   - 阶段 2/3（纯蓝无指引）：零前速（v=0）原地陀螺扫摆（先向末次环岛同向 +30°，再反向 -35°，限 2.4 s），
             *     扫到白路即切回阶段 1 或直接连收 3 帧实测恢复巡航，超限进入阶段 4 彻底停稳绝不乱跑！ */
            {
                int has_fresh_hint = (r->ring_fs_hint_ms != 0U &&
                                      (uint32_t)(now - r->ring_fs_hint_ms) <= TRACK_RING_FS_HINT_MAX_AGE_MS);
                if (has_fresh_hint)
                {
                    float omega_rec;
                    if (r->ring_fs_recover_stage != 1U)
                    {
                        r->ring_fs_recover_stage = 1U;
                        r->ring_fs_recover_ms = now;
                        r->ring_fs_recover_yaw0 = r->yaw;
                        r->ring_fs_recover_odom0 = r->distance;
                        reset_gyro_loop(r);
                    }
                    if ((uint32_t)(now - r->ring_fs_recover_ms) >= TRACK_RING_FS_CREEP_MAX_MS ||
                        fabsf(r->distance - r->ring_fs_recover_odom0) >= TRACK_RING_FS_CREEP_MAX_M ||
                        fabsf(r->yaw - r->ring_fs_recover_yaw0) >= 0.96f)
                    {
                        r->ring_fs_recover_stage = 4U;
                        r->speed_cmd = 0.0f;
                        reset_gyro_loop(r);
                        return stop;
                    }
                    omega_rec = limit(r->ring_fs_hint_curve * 0.45f, TRACK_RING_FS_CREEP_OMEGA_MAX);
                    return make_drive(r, TRACK_RING_FS_CREEP_V_MPS, omega_rec, gyro, gyro_ok, dt);
                }
                if (r->ring_fs_recover_stage == 0U || r->ring_fs_recover_stage == 1U)
                {
                    r->ring_fs_recover_stage = 2U;
                    r->ring_fs_recover_ms = now;
                    r->ring_fs_recover_yaw0 = r->yaw;
                    r->ring_fs_recover_odom0 = r->distance;
                    reset_gyro_loop(r);
                }
                if ((uint32_t)(now - r->ring_fs_recover_ms) >= TRACK_RING_FS_SWEEP_MAX_MS)
                {
                    r->ring_fs_recover_stage = 4U;
                    r->speed_cmd = 0.0f;
                    reset_gyro_loop(r);
                    return stop;
                }
                {
                    float dir1 = (r->ring_last_turn_sign != 0) ? (float)r->ring_last_turn_sign : -1.0f;
                    float dyaw_rec = r->yaw - r->ring_fs_recover_yaw0;
                    if (r->ring_fs_recover_stage == 2U)
                    {
                        if (dir1 * dyaw_rec >= TRACK_RING_FS_SWEEP_FIRST_RAD)
                        {
                            r->ring_fs_recover_stage = 3U;
                            reset_gyro_loop(r);
                        }
                        else
                        {
                            return make_drive(r, 0.0f, dir1 * TRACK_RING_FS_SWEEP_OMEGA, gyro, gyro_ok, dt);
                        }
                    }
                    if (r->ring_fs_recover_stage == 3U)
                    {
                        if (-dir1 * dyaw_rec >= TRACK_RING_FS_SWEEP_SECOND_RAD)
                        {
                            r->ring_fs_recover_stage = 4U;
                            r->speed_cmd = 0.0f;
                            reset_gyro_loop(r);
                            return stop;
                        }
                        return make_drive(r, 0.0f, -dir1 * TRACK_RING_FS_SWEEP_OMEGA, gyro, gyro_ok, dt);
                    }
                }
                r->speed_cmd = 0.0f;
                reset_gyro_loop(r);
                return stop;
            }
        }
        else if ((blind_age_ms + TRACK_RING_FS_BRAKE_LEAD_MS >= TRACK_RING_FS_BLIND_MAX_MS) ||
                 (est_age_ms + TRACK_RING_FS_BRAKE_LEAD_MS >= TRACK_RING_FS_EST_MAX_MS) ||
                 (blind_age_ms >= 80U && blind_dist_m >= 0.70f * TRACK_RING_FS_BLIND_MAX_M) ||
                 (est_age_ms >= 120U && est_dist_m >= 0.75f * TRACK_RING_FS_EST_MAX_M))
        {
            r->ring_failsafe = 1U;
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
    if (r->ring_active)
    {
        float v_ring = active_ring_speed_mps(r);
        /* 第 5 节铁律：环岛限速只允许向下限速，绝不得把原本更低的圈速抬高！ */
        if (v_ring < v_target) v_target = v_ring;
    }
    if (r->entry_braking && !r->entry_confirmed) v_target = fminf(v_target, TRACK_ENTRY_FAST_MPS);
    if (r->entry_recover) v_target = fminf(v_target, TRACK_ENTRY_RECOVER_MPS);
    base_v = v_target;
    if (r->ring_failsafe == 1U)
    {
        /* 环岛记忆预算即将耗尽前提前减速留出制动余量。 */
        base_v *= 0.45f;
    }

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
    else if (r->yellow_approach_frames >= TRACK_OBS_APPROACH_FRAMES || r->yellow_post_active)
    {
        float v_yellow = active_yellow_speed_mps(r);
        r->obs_approach = TRACK_APPROACH_YELLOW;
        if (v_yellow < base_v)
        {
            base_v = v_yellow;
        }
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
    /* 第二圈数独区：在红/黄预减速之后取更低的限速（屏幕可独立调节数独区转速）。
     * GAP/BYPASS/RED 赛段在到达本段之前已经返回，赛段优先。 */
    if (r->sudoku_zone_active)
    {
        float v_sudoku = active_sudoku_speed_mps(r);
        if (base_v > v_sudoku) base_v = v_sudoku;
    }
#endif

    speed = curve_lost ? (base_v * TRACK_CURVE_LOST_SPEED_FACTOR) : base_v;
    /* 首帧可见端面时先减速对正，第二帧空间一致才进入盲区控制。 */
    if (r->phase == TRACK_SEGMENT_TRACK && r->gap_edge_samples == 1U &&
        now - r->gap_edge_ms <= 100U && !road)
    {
        const uint8_t has_gap_rpm = (uint8_t)(r->profile.gap_rpm >= TRACK_MIN_RPM);
        float align_v = has_gap_rpm ? active_gap_speed_mps(r) : speed;
        return gap_line_drive(r, align_v, has_gap_rpm, gyro, gyro_ok, dt);
    }
    /* 三帧确认期间已看不到路时，按最近实测直道纠偏，不延续上一弯的转向量。 */
    if (gap_align && r->phase == TRACK_SEGMENT_TRACK)
    {
        float align_v = (r->profile.gap_rpm >= TRACK_MIN_RPM) ? active_gap_speed_mps(r) : speed;
        r->heading_err = r->gap_road_yaw - r->yaw;
        return make_drive(r, align_v, limit(3.5f * r->heading_err, 1.8f), gyro, gyro_ok, dt);
    }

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
        const TrackNavParams *np = active_nav_params(r);
        const TrackRingParams *rp = active_ring_params(r);
        float min_v = fminf(speed, TRACK_RPM_TO_MPS((float)np->curve_min_outer_rpm));
        float v_des = speed;
        float accel_up = (float)np->accel_x100 * 0.01f;
        float decel_down = (float)np->decel_x100 * 0.01f;
        float err_scale = (float)np->err_slow_pct * 0.01f;
        float k_y = (float)(r->ring_active ? rp->k_y_x100 : np->k_y_x100) * 0.01f;
        float v0 = (float)np->v0_x100 * 0.01f;
        float k_psi = (float)(r->ring_active ? rp->k_psi_x100 : np->k_psi_x100) * 0.01f;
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
        else if (r->obs_approach == TRACK_APPROACH_YELLOW)
        {
            decel_down = fmaxf(decel_down, TRACK_YELLOW_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));
        if (r->ring_failsafe == 1U) decel_down = fmaxf(decel_down, TRACK_RING_FS_DECEL_MPS2);

        if (np->curve_slow_enable && err_scale > 0.0f && r->est_pose_valid)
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

    if (active_nav_params(r)->stanley_enable && r->est_pose_valid && r->track_curve_valid && !curve_lost &&
        (uint32_t)(now - r->last_pose_ms) < TRACK_CURVE_HOLD_ANCHOR_MS)
    {
        const TrackNavParams *np = active_nav_params(r);
        const TrackRingParams *rp = active_ring_params(r);
        float k_track = limit(r->curve_track, curve_limit_inv_m(r));
        float k_ff = k_track;
        /* 入弯预瞄前馈：前瞻曲率（MPC/纯跟踪）比近端轨道曲率更急时，按 LEAD 比例
         * 提前给出转向前馈；出弯前瞻先回落，不会提前回正切弯。环岛内仍严格用
         * 近端圆拟合曲率，杜绝前瞻曲率覆写导致稳态内切。 */
#if TRACK_PREVIEW_FF_ENABLE
        if (!r->ring_active)
        {
            float k_prev = limit(r->curve_cmd, curve_limit_inv_m(r));
            float same_dir = ((k_prev * k_track) >= 0.0f) || (fabsf(k_track) < 0.15f);
            /* 纯跟踪/MPC 曲率含“纠正当前横偏”的分量：横偏明显且该分量方向正好在纠偏时，
             * 交给 LQR 反馈处理，不能再次当前馈（否则重复纠正、画龙/内切）。 */
            float corrective = (fabsf(r->est_lateral_m) > TRACK_PREVIEW_FF_ERR_SUPPRESS_M) &&
                               ((r->est_lateral_m * k_prev) < 0.0f);
            if (same_dir && !corrective && fabsf(k_prev) > fabsf(k_track) &&
                fabsf(k_prev) >= TRACK_PREVIEW_FF_MIN_INV_M)
            {
                k_ff = limit(k_track + TRACK_PREVIEW_FF_LEAD * (k_prev - k_track),
                             curve_limit_inv_m(r));
            }
        }
#endif
        /* 速度规划同时看远端预瞄：普通赛道入弯前先降速，转向几何仍只用近端曲率。 */
        float k_plan = fmaxf(fabsf(k_ff), fabsf(r->curve_cmd));
        if (r->far_curve_valid && fabsf(r->curve_far) > k_plan)
        {
            k_plan = fabsf(r->curve_far);
        }
        float v_des = speed;
        float ay_max = (float)np->ay_max_x100 * 0.01f;
        float accel_up = (float)np->accel_x100 * 0.01f;
        float decel_down = (float)np->decel_x100 * 0.01f;
        float err_scale = (float)np->err_slow_pct * 0.01f;
        float k_y = (float)(r->ring_active ? rp->k_y_x100 : np->k_y_x100) * 0.01f;
        float ff_gain = (float)np->ff_gain_x100 * 0.01f;
        float k_psi = (float)(r->ring_active ? rp->k_psi_x100 : np->k_psi_x100) * 0.01f;
        float v_for_ctrl, denom, cos_psi, omega_ff, lqr_k1, lqr_k2, lat_clamped, psi_clamped, omega_target;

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
        else if (r->obs_approach == TRACK_APPROACH_YELLOW)
        {
            decel_down = fmaxf(decel_down, TRACK_YELLOW_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));
        if (r->ring_failsafe == 1U) decel_down = fmaxf(decel_down, TRACK_RING_FS_DECEL_MPS2);

        if (np->curve_slow_enable)
        {
            if (k_plan > 0.3f)
            {
                /* 规划侧留 10% 抓地余量，避免目标速度正好贴着打滑边界。 */
                float v_grip = sqrtf((ay_max * TRACK_AY_PLAN_MARGIN) / k_plan);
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
        }
        /* 弯道窗口按外轮轮速限制（最低 500 / 最高 650 rpm）。 */
        v_des = corner_outer_window(r, np, k_plan, speed, v_des);

        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            /* 弯内加速受摩擦椭圆约束：侧向越接近极限，纵向可加速越小。 */
            float a_up = accel_limit_by_grip(r, k_ff, accel_up);
            float max_up = a_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;

        /* Step 1 零内切 Frenet 精确前馈 + 闭式二阶 LQR：
         *   - 当 (e_y, ψ_e) = (0, 0) 时，ω_target = ff_gain * v * k_ff，对任意大小环岛半径与车速
         *     均严格零稳态内切；
         *   - K2 = sqrt(K_psi^2 + 2 * v * K1) 数学保证阻尼比 ζ > 0.707，全速域无震荡画龙。 */
        v_for_ctrl = (r->v_meas_mps > 0.15f) ? r->v_meas_mps : fmaxf(0.15f, speed);
        /* 轻微内切：弯内把横向目标向弯心偏 2 cm；环岛/直线不偏置。 */
        float inside_target = 0.0f;
#if TRACK_INSIDE_BIAS_ENABLE
        if (!r->ring_active && fabsf(k_ff) > TRACK_INSIDE_BIAS_MIN_INV_M)
        {
            inside_target = (k_ff >= 0.0f) ? TRACK_INSIDE_BIAS_M : -TRACK_INSIDE_BIAS_M;
        }
#endif
        lat_clamped = limit(r->est_lateral_m - inside_target, TRACK_LQR_LAT_LIMIT_M);
        psi_clamped = limit(r->est_heading_rad, TRACK_HEADING_ERR_LIMIT_RAD);
        denom = fmaxf(TRACK_LQR_DENOM_MIN, 1.0f - k_ff * lat_clamped);
        cos_psi = fmaxf(TRACK_LQR_COS_MIN, cosf(psi_clamped));
        omega_ff = ff_gain * (v_for_ctrl * k_ff * cos_psi) / denom;
        lqr_k1 = TRACK_LQR_K1_GAIN_SCALE * k_y;
        lqr_k2 = sqrtf(0.5f * k_psi * k_psi + 2.0f * v_for_ctrl * lqr_k1);
        omega_target = omega_ff - lqr_k1 * lat_clamped - lqr_k2 * psi_clamped;
        r->heading_err = -psi_clamped;
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }
    {
        const TrackNavParams *np = active_nav_params(r);
        float abs_k = fabsf(r->curve_cmd);
        /* 回退分支同样用远端预瞄提前降速，但不改变 steering 使用的 curve_cmd。 */
        float k_slow = (r->far_curve_valid && fabsf(r->curve_far) > abs_k)
                     ? fabsf(r->curve_far) : abs_k;
        float v_des = speed;
        float err_scale = (float)np->err_slow_pct * 0.01f;
        float accel_up = (float)np->accel_x100 * 0.01f;
        float decel_down = (float)np->decel_x100 * 0.01f;
        float omega_v;
        float v_eff;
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
        else if (r->obs_approach == TRACK_APPROACH_YELLOW)
        {
            decel_down = fmaxf(decel_down, TRACK_YELLOW_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));
        if (r->ring_failsafe == 1U) decel_down = fmaxf(decel_down, TRACK_RING_FS_DECEL_MPS2);

        if (np->curve_slow_enable && err_scale > 0.0f && k_slow > TRACK_CURVE_SLOW_START_INV_M)
        {
            float scale = 1.0f / (1.0f + (err_scale * TRACK_CURVE_SLOW_GAIN) * (k_slow - TRACK_CURVE_SLOW_START_INV_M));
            float curved_v = base_v * scale;
            if (curved_v < v_des) v_des = curved_v;
        }
        /* 弯道窗口按外轮轮速限制（最低 500 / 最高 650 rpm）。 */
        v_des = corner_outer_window(r, np, k_slow, base_v, v_des);
        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            float a_up = accel_limit_by_grip(r, abs_k, accel_up);
            float max_up = a_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;
        /* Step 2 MPC 直通 / 退化纯跟踪防打滑掉速内切：正常跑起来后（>=0.15 m）若实测车速低于指令速度，
         * 按实测线速度计算 ω = v_meas * κ，且航向锁参考曲率同步对齐 v_eff，防止 κ_real 被放大内切。 */
        v_eff = (r->distance >= 0.15f && r->v_meas_mps > 0.15f && r->v_meas_mps < speed)
              ? r->v_meas_mps : speed;
        omega_v = np->curve_slow_enable
                ? (TRACK_CURVE_OMEGA_KEEP_RATIO * base_v + (1.0f - TRACK_CURVE_OMEGA_KEEP_RATIO) * v_eff)
                : v_eff;
        omega_target = omega_v * r->curve_cmd;
#if TRACK_HEADING_LOCK_ENABLE
        if (curve_lost ||
            (!road && r->have_curve &&
             (uint32_t)(now - r->last_curve_ms) >= TRACK_CURVE_HOLD_ANCHOR_MS))
        {
            r->anchor_valid = 0U;
        }
        else if (r->anchor_valid && Track_ActiveYawEnable(r) && gyro_ok &&
                 isfinite(gyro) && speed >= TRACK_YAW_MIN_SPEED_MPS)
        {
            float k_eff = (v_eff > 0.05f) ? (omega_v / v_eff) * r->curve_cmd : r->curve_cmd;
            float ds_since = fmaxf(0.0f, r->distance - r->anchor_dist);
            float ideal_dyaw = k_eff * ds_since;
            float actual_dyaw = r->yaw - r->anchor_yaw;
            float heading_kp = (float)(r->ring_active ? active_ring_params(r)->k_psi_x100 : np->heading_kp_x100) * 0.01f;
            r->heading_err = limit(ideal_dyaw - actual_dyaw, TRACK_HEADING_ERR_LIMIT_RAD);
            omega_target += heading_kp * r->heading_err;
        }
#endif
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }
}
