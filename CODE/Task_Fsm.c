/*
 * ============================================================================
 * 文件名称：Task_Fsm.c
 * ============================================================================
 * 模块功能：整车控制核心实现。
 *
 *   单拍执行顺序（Car_TickDt）
 *     1. 校验实测周期，越界 -> CAR_TIMING_FAULT；
 *     2. 蓝牙半帧超时与运行通信看门狗；
 *     3. 双轮压入 2 拍（10 ms）测速窗 + 8 ms 一阶低通 + 累计位置；
 *     4. 若为解耦模式（巡线/台架）：
 *          平均速度 PI（pid_avg）-> pwm_base
 *          叠加陀螺角速度环直出差速 turn_pwm（左减右加）
 *          前进防内轮倒转 + 转向优先防饱和 -> output[0..1]；
 *        否则（蓝牙手动/开环）：
 *          开环 PWM 或左右轮独立速度环 PI -> output[0..1]；
 *     5. 超速 / 堵转 / 方向保护判定。
 * ============================================================================
 */
#include "Task_Fsm.h"

#include <float.h>
#include <string.h>

static float absolute(float x)
{
    return x < 0.0f ? -x : x;
}

static float clamp(float x, float lim)
{
    if (x > lim)
    {
        return lim;
    }
    if (x < -lim)
    {
        return -lim;
    }
    return x;
}

static float wheel_ff_dead_run(unsigned wheel)
{
    return wheel ? PID_FF_DEAD_RUN_RIGHT : PID_FF_DEAD_RUN_LEFT;
}

static float wheel_ff_gain(unsigned wheel)
{
    return wheel ? PID_FF_GAIN_RIGHT : PID_FF_GAIN_LEFT;
}

/* 平均速度环 PI 增益自动与左右轮速度环均值保持同步，菜单/命令 4 调参立即生效。 */
static int sync_avg_pid(Car_Core *c)
{
    float kp = 0.5f * (c->pid_speed[0].kp + c->pid_speed[1].kp);
    float ki = 0.5f * (c->pid_speed[0].ki + c->pid_speed[1].ki);
    float kd = 0.5f * (c->pid_speed[0].kd + c->pid_speed[1].kd);

    return Car_PidInc_init(&c->pid_avg, kp, ki, kd, BOARD_PWM_LIMIT) &&
           Car_PidInc_configure(&c->pid_avg,
                                PID_SETPOINT_WEIGHT,
                                PID_D_TAU_S,
                                TASK_AVG_PID_INTEGRAL_FRACTION,
                                PID_FF_DEAD_RUN_AVG,
                                PID_FF_GAIN_AVG,
                                TASK_AVG_PID_FF_KA);
}

/* 差速系数统一清洗：非法/全零回退 1.0/1.0，混控与积分预算使用同一份结果。 */
static void sanitized_diff_gains(const Car_Core *c, float *out_gain, float *in_gain)
{
    float k_out = c->diff_out_gain;
    float k_in = c->diff_in_gain;

    if (!(k_out >= 0.0f)) k_out = 0.0f;
    if (k_out > 2.0f) k_out = 2.0f;
    if (!(k_in >= 0.0f)) k_in = 0.0f;
    if (k_in > 2.0f) k_in = 2.0f;
    if (k_out <= 1e-4f && k_in <= 1e-4f)
    {
        k_out = 1.0f;
        k_in = 1.0f;
    }
    *out_gain = k_out;
    *in_gain = k_in;
}

static void speed_window_clear(Car_Core *c)
{
    unsigned i;

    for (i = 0; i < 2U; i++)
    {
        c->speed_index[i] = 0U;
        c->speed_fill[i] = 0U;
        memset(c->speed_counts[i], 0, sizeof(c->speed_counts[i]));
        memset(c->speed_dt_us[i], 0, sizeof(c->speed_dt_us[i]));
    }
}

static void speed_window_push(Car_Core *c, unsigned i, int32_t counts, uint32_t dt_us)
{
    unsigned index = c->speed_index[i];

    c->speed_counts[i][index] = counts;
    c->speed_dt_us[i][index] = dt_us;

    index++;
    if (index >= TASK_WINDOW_TICKS)
    {
        index = 0U;
    }
    c->speed_index[i] = (uint8_t)index;

    if (c->speed_fill[i] < TASK_WINDOW_TICKS)
    {
        c->speed_fill[i]++;
    }
}

static float speed_window_rpm(const Car_Core *c, unsigned i)
{
    int32_t counts = 0;
    uint32_t dt_us = 0U;
    unsigned k;

    for (k = 0; k < c->speed_fill[i]; k++)
    {
        counts += c->speed_counts[i][k];
        dt_us += c->speed_dt_us[i][k];
    }

    if (dt_us == 0U)
    {
        return 0.0f;
    }

    return (float)counts * (60.0f * 1000000.0f) / (ENCODER_CPR * (float)dt_us);
}

static void open_loop_clear(Car_Core *c)
{
    unsigned i;

    for (i = 0; i < 2U; i++)
    {
        c->open_loop[i] = 0U;
        c->open_loop_pwm[i] = 0.0f;
        c->open_loop_us[i] = 0U;
    }
}

static void reset_motion(Car_Core *c)
{
    unsigned i;

    speed_window_clear(c);
    open_loop_clear(c);
    c->direct_mix = 0U;
    c->orbit_wheels = 0U;
    c->avg_ref_init = 0U;
    c->target_avg_rpm = 0.0f;
    c->prev_avg_ref = 0.0f;
    c->avg_ref_accel = 0.0f;
    c->turn_pwm = 0.0f;
    Car_PidInc_reset(&c->pid_avg);

    for (i = 0; i < 2U; i++)
    {
        c->target[i] = 0.0f;
        c->reference[i] = 0.0f;
        c->position[i] = 0.0f;
        c->output[i] = 0.0f;
        c->stall_us[i] = 0U;
        c->overspeed_us[i] = 0U;
        c->direction_us[i] = 0U;
        c->slow_speed[i] = absolute(c->speed[i]);
        Car_PidInc_reset(&c->pid_speed[i]);
        Car_PidInc_reset(&c->pid_orbit[i]);
    }
}

/* ========================================================================== */
/*                              初始化与故障                                   */
/* ========================================================================== */

void Car_ClearMotion(Car_Core *c)
{
    reset_motion(c);
}

void Car_OpenLoopClear(Car_Core *c)
{
    open_loop_clear(c);
}

void Car_Init(Car_Core *c)
{
    unsigned i;

    memset(c, 0, sizeof(*c));
    c->diff_out_gain = 1.0f;
    c->diff_in_gain = 1.0f;
#if BOARD_BT_DEFAULT_TEXT
    c->bt_telem_mode = BT_TELEM_TEXT;
#else
    c->bt_telem_mode = BT_TELEM_BINARY;
#endif

    for (i = 0; i < 2U; i++)
    {
        if (!Car_PidInc_init(&c->pid_speed[i],
                             PID_DEFAULT_KP,
                             PID_DEFAULT_KI,
                             PID_DEFAULT_KD,
                             BOARD_PWM_LIMIT) ||
            !Car_PidInc_configure(&c->pid_speed[i],
                                  PID_SETPOINT_WEIGHT,
                                  PID_D_TAU_S,
                                  1.0f,
                                  wheel_ff_dead_run(i),
                                  wheel_ff_gain(i),
                                  PID_FF_KA))
        {
            Car_Fault(c, CAR_CONTROLLER_FAULT);
        }
    }

    if (!sync_avg_pid(c))
    {
        Car_Fault(c, CAR_CONTROLLER_FAULT);
    }
}

void Car_Fault(Car_Core *c, uint8_t fault)
{
    if (c == NULL)
    {
        return;
    }

    if (fault < CAR_FAULT_CODES)
    {
        CarFaultRecord *r = &c->fault_log[fault];

        if (c->fault_hold[fault] == 0U)
        {
            if (r->count == 0U)
            {
                r->first_ms = c->uptime_ms;
            }
            if (r->count < 0xFFFFU)
            {
                r->count++;
            }
        }
        c->fault_hold[fault] = (uint8_t)CAR_FAULT_HOLD_TICKS;
        r->last_ms = c->uptime_ms;
    }

#if CAR_FAULT_DERATE_PERCENT > 0U
    c->fault_derate_us = CAR_FAULT_DERATE_HOLD_MS * 1000U;
#else
    c->fault_derate_us = 0U;
#endif

#if CAR_FAULT_STOP_ENABLE
    c->motion = CAR_MOTION_IDLE;
    if (c->state != CAR_FAULT)
    {
        c->fault = fault;
    }
    reset_motion(c);
    c->state = CAR_FAULT;
    c->parse_state = 0U;
#else
    c->fault = fault;
#endif
}

void Car_ClearFaultLog(Car_Core *c)
{
    if (c == NULL)
    {
        return;
    }
    memset(c->fault_log, 0, sizeof(c->fault_log));
    memset(c->fault_hold, 0, sizeof(c->fault_hold));
    c->fault_derate_us = 0U;
    c->fault = CAR_NO_FAULT;
}

void Car_LocalStop(Car_Core *c)
{
    reset_motion(c);
    c->state = CAR_STOP;
    c->fault = 0U;
    c->parse_state = 0U;
    c->text_len = 0U;
    c->text_us = 0U;
    memset(c->fault_hold, 0, sizeof(c->fault_hold));
    c->fault_derate_us = 0U;
    c->motion = CAR_MOTION_IDLE;
    c->bench_enable = 0U;
    c->bench_lease_ms = 0U;
    c->web_auto_launch = 0U;
    c->bt_start_req = 0U;
    c->link_us = 0U;
}

int Car_StartRace(Car_Core *c)
{
    if (c->state != CAR_STOP)
    {
        return 0;
    }
    Car_LocalStop(c);
    c->motion = CAR_MOTION_RACE;
    c->state = CAR_RUN;
    return 1;
}

uint8_t Car_SetPid(Car_Core *c, unsigned wheel, float kp, float ki, float kd)
{
    Car_PidInc_Struct next;

    if (c->state != CAR_STOP)
    {
        return 1U;
    }
    if (wheel > 1U ||
        !Car_PidInc_init(&next, kp, ki, kd, BOARD_PWM_LIMIT) ||
        !Car_PidInc_configure(&next,
                              PID_SETPOINT_WEIGHT,
                              PID_D_TAU_S,
                              1.0f,
                              wheel_ff_dead_run(wheel),
                              wheel_ff_gain(wheel),
                              PID_FF_KA))
    {
        return 2U;
    }
    c->pid_speed[wheel] = next;
    (void)sync_avg_pid(c);
    return 0U;
}

/* 行进间无扰切换速度环 PID 增益：保留积分/微分与上一拍输出，切圈或进出环岛零顿挫。 */
void Car_ApplySpeedPidLive(Car_Core *c, float kp, float ki, float kd)
{
    unsigned i;

    if (c == NULL || !(kp >= 0.0f && kp <= FLT_MAX) ||
        !(ki >= 0.0f && ki <= 655.35f) ||
        !(kd >= 0.0f && kd <= 655.35f))
    {
        return;
    }
    if (c->pid_speed[0].kp == kp && c->pid_speed[0].ki == ki && c->pid_speed[0].kd == kd &&
        c->pid_speed[1].kp == kp && c->pid_speed[1].ki == ki && c->pid_speed[1].kd == kd &&
        c->pid_avg.kp == kp && c->pid_avg.ki == ki && c->pid_avg.kd == kd)
    {
        return;
    }
    for (i = 0U; i < 2U; i++)
    {
        c->pid_speed[i].kp = kp;
        c->pid_speed[i].ki = ki;
        c->pid_speed[i].kd = kd;
    }
    c->pid_avg.kp = kp;
    c->pid_avg.ki = ki;
    c->pid_avg.kd = kd;
}

uint8_t Car_SetYaw(Car_Core *c, uint8_t enable, float kp, float ki)
{
    if (enable > 1U || !(kp >= 0.0f && kp <= FLT_MAX) ||
        !(ki >= 0.0f && ki <= 500.0f))
    {
        return 2U;
    }
    c->yaw_kp = kp;
    c->yaw_ki = ki;
    c->yaw_enable = enable;
    c->yaw_configured = 1U;
    return 0U;
}

void Car_SetYawStream(Car_Core *c, uint8_t on)
{
    if (on)
    {
        c->yaw_tune_stream = 1U;
        c->yaw_stream_lease_ms = 3000U;
    }
    else
    {
        c->yaw_tune_stream = 0U;
        c->yaw_stream_lease_ms = 0U;
    }
}

uint8_t Car_SetBench(Car_Core *c, uint8_t enable, uint16_t speed_rpm, int16_t curvature_milli)
{
    if (enable > 1U) return 2U;
    if (c->motion == CAR_MOTION_RACE) return 1U;

    if (!enable)
    {
        c->bench_enable = 0U;
        c->bench_lease_ms = 0U;
        Car_LocalStop(c);
        return 0U;
    }

    if (c->state != CAR_RUN) return 1U;
    if (curvature_milli < -15000 || curvature_milli > 15000) return 2U;
    if ((float)speed_rpm > BOARD_RPM_LIMIT) speed_rpm = (uint16_t)BOARD_RPM_LIMIT;
    if (!c->bench_enable &&
        (absolute(c->speed[0]) > 10.0f || absolute(c->speed[1]) > 10.0f))
    {
        return 2U;
    }

    Car_OpenLoopClear(c);
    c->bench_enable = 1U;
    c->bench_speed_rpm = speed_rpm;
    c->bench_curvature_milli = curvature_milli;
    c->bench_lease_ms = 1000U;
    c->motion = CAR_MOTION_BT;
    c->link_us = 0U;
    return 0U;
}

void Car_BenchWheels(Car_Core *c, const float rpm[2])
{
    if (c->state != CAR_RUN || !c->bench_enable) return;
    c->direct_mix = 0U;
    c->target[0] = clamp(rpm[0], BOARD_RPM_LIMIT);
    c->target[1] = clamp(rpm[1], BOARD_RPM_LIMIT);
    c->motion = CAR_MOTION_BT;
    c->link_us = 0U;
}

void Car_BenchDirect(Car_Core *c, float avg_rpm, float turn_pwm, const float ref_rpm[2])
{
    if (c->state != CAR_RUN || !c->bench_enable) return;
    if (avg_rpm == 0.0f && turn_pwm == 0.0f)
    {
        reset_motion(c);
        c->motion = CAR_MOTION_BT;
        c->link_us = 0U;
        return;
    }
    c->direct_mix = 1U;
    c->target_avg_rpm = clamp(avg_rpm, BOARD_RPM_LIMIT);
    c->turn_pwm = clamp(turn_pwm, BOARD_PWM_LIMIT);
    c->target[0] = ref_rpm ? clamp(ref_rpm[0], BOARD_RPM_LIMIT) : c->target_avg_rpm;
    c->target[1] = ref_rpm ? clamp(ref_rpm[1], BOARD_RPM_LIMIT) : c->target_avg_rpm;
    c->motion = CAR_MOTION_BT;
    c->link_us = 0U;
}

uint8_t Car_SetOpenLoop(Car_Core *c, unsigned wheel, float pwm)
{
    uint8_t entering;

    if (c->state != CAR_RUN) return 1U;
    if (wheel > 1U || pwm != pwm ||
        pwm < -BT_OPENLOOP_PWM_LIMIT || pwm > BT_OPENLOOP_PWM_LIMIT)
    {
        return 2U;
    }

    entering = (c->open_loop[0] == 0U && c->open_loop[1] == 0U) ? 1U : 0U;
    if (entering &&
        (c->target[0] != 0.0f || c->target[1] != 0.0f ||
         absolute(c->speed[0]) > 10.0f || absolute(c->speed[1]) > 10.0f))
    {
        return 2U;
    }

    open_loop_clear(c);
    c->direct_mix = 0U;
    c->avg_ref_init = 0U;
    c->target_avg_rpm = 0.0f;
    c->prev_avg_ref = 0.0f;
    c->avg_ref_accel = 0.0f;
    c->turn_pwm = 0.0f;
    Car_PidInc_reset(&c->pid_avg);
    c->target[0] = 0.0f;
    c->target[1] = 0.0f;
    c->reference[0] = 0.0f;
    c->reference[1] = 0.0f;

    c->open_loop[wheel] = 1U;
    c->open_loop_pwm[wheel] = pwm;
    c->open_loop_us[wheel] = 0U;
    Car_PidInc_reset(&c->pid_speed[wheel]);
    c->link_us = 0U;
    return 0U;
}

static void race_wheels(Car_Core *c, const float rpm[2], const uint16_t *orbit_gains)
{
    unsigned i;
    if (c->motion != CAR_MOTION_RACE || c->state != CAR_RUN) return;
    if (orbit_gains && !c->orbit_wheels)
    {
        /* 只在接管时取一次增益。保留左右轮各自的前馈、限幅和测速窗口，
         * 不带入此前巡线的积分、微分或历史输出。 */
        for (i = 0U; i < 2U; ++i)
        {
            Car_PidInc_Struct *p = &c->pid_orbit[i];
            *p = c->pid_speed[i];
            Car_PidInc_reset(p);
            p->kp = orbit_gains[0] / 100.0f;
            p->ki = orbit_gains[1] / 100.0f;
            p->kd = orbit_gains[2] / 100.0f;
        }
    }
    c->direct_mix = 0U;
    c->target[0] = clamp(rpm[0], BOARD_RPM_LIMIT);
    c->target[1] = clamp(rpm[1], BOARD_RPM_LIMIT);
    if (rpm[0] == 0.0f && rpm[1] == 0.0f) reset_motion(c);
    c->orbit_wheels = (uint8_t)(orbit_gains != NULL);
    c->link_us = 0U;
}

void Car_RaceWheels(Car_Core *c, const float rpm[2])
{
    race_wheels(c, rpm, NULL);
}

void Car_RaceOrbitWheels(Car_Core *c, const float rpm[2], const uint16_t gains_x100[3])
{
    race_wheels(c, rpm, gains_x100);
}

void Car_SetDiffGains(Car_Core *c, float out_gain, float in_gain)
{
    if (c == NULL)
    {
        return;
    }
    if (!(out_gain >= 0.0f)) out_gain = 0.0f;
    if (out_gain > 2.0f) out_gain = 2.0f;
    if (!(in_gain >= 0.0f)) in_gain = 0.0f;
    if (in_gain > 2.0f) in_gain = 2.0f;
    if (out_gain <= 1e-4f && in_gain <= 1e-4f)
    {
        out_gain = 1.0f;
        in_gain = 1.0f;
    }
    c->diff_out_gain = out_gain;
    c->diff_in_gain = in_gain;
}

void Car_RaceDirect(Car_Core *c, float avg_rpm, float turn_pwm, const float ref_rpm[2])
{
    if (c->motion != CAR_MOTION_RACE || c->state != CAR_RUN) return;
    c->orbit_wheels = 0U;
    if (avg_rpm == 0.0f && turn_pwm == 0.0f)
    {
        reset_motion(c);
        c->link_us = 0U;
        return;
    }
    c->direct_mix = 1U;
    c->target_avg_rpm = clamp(avg_rpm, BOARD_RPM_LIMIT);
    c->turn_pwm = clamp(turn_pwm, BOARD_PWM_LIMIT);
    c->target[0] = ref_rpm ? clamp(ref_rpm[0], BOARD_RPM_LIMIT) : c->target_avg_rpm;
    c->target[1] = ref_rpm ? clamp(ref_rpm[1], BOARD_RPM_LIMIT) : c->target_avg_rpm;
    c->link_us = 0U;
}

/* ========================================================================== */
/*                              5 ms 控制节拍                                  */
/* ========================================================================== */

void Car_TickDt(Car_Core *c, int32_t left_count, int32_t right_count, uint32_t dt_us)
{
    int32_t counts[2];
    unsigned i;
    float dt;
    float fault_scale;
    float lpf_alpha;

    dt = (float)dt_us * 0.000001f;

    c->uptime_ms += (uint32_t)(dt_us / 1000U);
    for (i = 0U; i < CAR_FAULT_CODES; i++)
    {
        if (c->fault_hold[i] != 0U)
        {
            c->fault_hold[i]--;
        }
    }

    if (c->fault_derate_us > dt_us)
    {
        c->fault_derate_us -= dt_us;
    }
    else
    {
        c->fault_derate_us = 0U;
    }
    fault_scale = (c->fault_derate_us > 0U) ?
        (1.0f - (float)CAR_FAULT_DERATE_PERCENT / 100.0f) : 1.0f;

    if (dt_us < TASK_MIN_CONTROL_US || dt_us > TASK_MAX_CONTROL_US)
    {
        if (c->state != CAR_FAULT) c->timing_fault_us = dt_us;
        Car_Fault(c, CAR_TIMING_FAULT);
        return;
    }

    counts[0] = left_count;
    counts[1] = right_count;

    if (c->parse_state &&
        (c->frame_us += dt_us) >= BT_FRAME_TIMEOUT_MS * 1000U)
    {
        c->parse_state = 0U;
    }

    if (c->text_len &&
        (c->text_us += dt_us) >= BT_TEXT_TIMEOUT_MS * 1000U)
    {
        c->text_len = 0U;
        c->text_us = 0U;
    }

    if (c->state == CAR_RUN &&
        (c->link_us += dt_us) >= BT_LINK_TIMEOUT_MS * 1000U)
    {
        Car_Fault(c, CAR_LINK_FAULT);
    }

    /* 第一步：双轮轻量化测速（2 拍 10 ms 窗口 + 8 ms 一阶低通）与里程累计。 */
    lpf_alpha = dt / (TASK_SPEED_FILTER_TAU_S + dt);
    for (i = 0U; i < 2U; i++)
    {
        float raw;

        speed_window_push(c, i, counts[i], dt_us);
        raw = speed_window_rpm(c, i);
        c->speed[i] += lpf_alpha * (raw - c->speed[i]);
        c->position[i] += (float)counts[i] / ENCODER_CPR;
    }

    if (c->state != CAR_RUN)
    {
        c->output[0] = 0.0f;
        c->output[1] = 0.0f;
        return;
    }

    /* 第二步：控制律输出计算。 */
    if (c->direct_mix && !c->open_loop[0] && !c->open_loop[1])
    {
        /*
         * 解耦模式（巡线 / 台架）：
         *   纵向：单路平均速度环 PI（0.5*(speed[0]+speed[1])）-> pwm_base
         *   横向：陀螺角速度环直出差速 turn_pwm（左减右加）
         *   混控：前进防内轮倒转 + 转向优先防饱和（保留完整 2×turn 差速力矩）
         */
        float avg_ref = c->target_avg_rpm * fault_scale;
        float avg_speed = 0.5f * (c->speed[0] + c->speed[1]);

        c->reference[0] = c->target[0] * fault_scale;
        c->reference[1] = c->target[1] * fault_scale;

        if (avg_ref == 0.0f && c->turn_pwm == 0.0f)
        {
            c->output[0] = 0.0f;
            c->output[1] = 0.0f;
            c->avg_ref_init = 0U;
            c->prev_avg_ref = 0.0f;
            c->avg_ref_accel = 0.0f;
            Car_PidInc_reset(&c->pid_avg);
        }
        else
        {
            float ref_accel = 0.0f;
            float pwm_base;
            float turn;
            float k_out, k_in;

            /* 实时目标角加速度惯量前馈：首拍对齐基准零冲击，后续目标爬升/急降时零滞后注入惯量推力。 */
            if (c->avg_ref_init && dt > 1e-4f)
            {
                float raw_acc = clamp((avg_ref - c->prev_avg_ref) / dt, TASK_AVG_PID_ACCEL_LIMIT_RPM_S);
                float acc_alpha = dt / (TASK_AVG_PID_ACCEL_TAU_S + dt);
                c->avg_ref_accel += acc_alpha * (raw_acc - c->avg_ref_accel);
                if (absolute(c->avg_ref_accel) > 8.0f)
                {
                    ref_accel = c->avg_ref_accel;
                }
            }
            else
            {
                c->avg_ref_accel = 0.0f;
                c->avg_ref_init = 1U;
            }
            c->prev_avg_ref = avg_ref;

            pwm_base = Car_PidInc_update_dt(&c->pid_avg, avg_ref, avg_speed, ref_accel, dt);

            if (c->pid_avg.fault)
            {
                c->pwm_base = 0.0f;
                c->output[0] = 0.0f;
                c->output[1] = 0.0f;
                Car_Fault(c, CAR_CONTROLLER_FAULT);
                return;
            }

            /* 中高目标转速欠速瞬态弹射推力：起步、出弯、出环冲直道期间实测轮速显著落后时，
             * 非线性放大纵向推力直顶满占空比快速提速；进入稳态误差带（<=55 rpm）自动归零不超调。 */
            if (avg_ref >= TASK_SPEED_SURGE_MIN_REF_RPM &&
                c->pid_avg.kp > 0.0f && c->pid_avg.kv > 0.0f)
            {
                float speed_err = avg_ref - avg_speed;
                if (speed_err > TASK_SPEED_SURGE_ERR_START_RPM)
                {
                    float surge = (speed_err - TASK_SPEED_SURGE_ERR_START_RPM) * TASK_SPEED_SURGE_GAIN_PWM_RPM;
                    if (surge > TASK_SPEED_SURGE_MAX_PWM) surge = TASK_SPEED_SURGE_MAX_PWM;
                    pwm_base = clamp(pwm_base + surge, BOARD_PWM_LIMIT);
                }
            }

            sanitized_diff_gains(c, &k_out, &k_in);

            /* 高速前进动态抗积分饱和与带载积分保护：
             *   1) 外轮削顶时按 base_budget = 10000 - turn_out_cap 回收多余积分，防止出弯窜车；
             *   2) 修复空载前馈（~9000 PWM）在高速带载区误把积分压零导致轮速卡 500 rpm 的问题：
             *      当启用前馈（kv>0）且实测车速仍低于目标转速时，保留不超过 60% 可用预算的带载积分保底
             *      （上限 1800 PWM）以克服地面摩擦与电池压降；达标或纯积分模式严格按 base_budget 封顶。 */
            if (avg_ref > TASK_INNER_REV_MAX_RPM)
            {
                float turn_abs = absolute(clamp(c->turn_pwm, TASK_TURN_PWM_LIMIT));
                float turn_out_cap = turn_abs * k_out;
                float base_budget, base_no_i, i_upper;

                if (turn_out_cap > BOARD_PWM_LIMIT) turn_out_cap = BOARD_PWM_LIMIT;
                if (!(turn_out_cap >= 0.0f)) turn_out_cap = 0.0f;
                base_budget = BOARD_PWM_LIMIT - turn_out_cap;
                if (!(base_budget >= 0.0f)) base_budget = 0.0f;
                base_no_i = c->pid_avg.p_term + c->pid_avg.d_term + c->pid_avg.ff_term;
                i_upper = base_budget - base_no_i;
                if (c->pid_avg.kv > 0.0f && avg_speed < avg_ref - 5.0f)
                {
                    float load_floor = 0.60f * base_budget;
                    if (load_floor > TASK_AVG_PID_LOAD_RESERVE_PWM)
                        load_floor = TASK_AVG_PID_LOAD_RESERVE_PWM;
                    if (i_upper < load_floor)
                        i_upper = load_floor;
                }
                if (!(i_upper >= 0.0f)) i_upper = 0.0f;
                if (i_upper > TASK_AVG_PID_INTEGRAL_LIMIT_PWM)
                    i_upper = TASK_AVG_PID_INTEGRAL_LIMIT_PWM;
                if (c->pid_avg.integral > i_upper)
                    c->pid_avg.integral = i_upper;
                if (c->pid_avg.integral < -TASK_AVG_PID_INTEGRAL_LIMIT_PWM)
                    c->pid_avg.integral = -TASK_AVG_PID_INTEGRAL_LIMIT_PWM;
            }

            turn = clamp(c->turn_pwm, TASK_TURN_PWM_LIMIT);
            c->pwm_base = pwm_base;      /* 遥测：解耦混合前的纵向分量 */
            {
                float abs_turn, turn_out, turn_in, turn_in_raw;

                abs_turn = absolute(turn);
                turn_out = abs_turn * k_out;
                turn_in  = abs_turn * k_in;
                if (turn_out > BOARD_PWM_LIMIT) turn_out = BOARD_PWM_LIMIT;
                if (turn_in > BOARD_PWM_LIMIT)  turn_in = BOARD_PWM_LIMIT;
                turn_in_raw = turn_in;

                if (avg_ref > 0.0f && pwm_base >= TASK_BRAKE_MIX_THRESH_PWM && turn_in > pwm_base)
                {
                    float rev = turn_in - pwm_base;
                    if (avg_ref > TASK_INNER_REV_MAX_RPM || rev <= TASK_INNER_REV_DEADBAND_PWM)
                    {
                        /* 高速巡航（>260 rpm）或轻度越零死区：内轮钳 0 不反转，
                         * 彻底消除高速下 H 桥方向引脚反复切换触发 5 ms 死区造成的剧烈抽搐。 */
                        turn_in = pwm_base;
                    }
                    else
                    {
                        /* 低速急弯扣除死区后从 0 连续起步反刹，消除 0 <-> -300 PWM 阶跃抽搐。 */
                        float eff_rev = rev - TASK_INNER_REV_DEADBAND_PWM;
                        float eff_turn;
                        if (eff_rev > TASK_INNER_REV_MAX_PWM) eff_rev = TASK_INNER_REV_MAX_PWM;
                        eff_turn = pwm_base + eff_rev;
                        if (eff_turn > TASK_TURN_PWM_LIMIT) eff_turn = TASK_TURN_PWM_LIMIT;
                        turn_in = eff_turn;
                    }
                    /* 对称或外轮主导模式（k_out >= k_in）同步缩放外轮，维持原对称死区几何特性；
                     * 抑摆尾不对称模式（k_out < k_in）内轮钳 0 时外轮保留原有温和增速以保转向力矩。 */
                    if (turn_in_raw > 1e-3f && turn_in < turn_in_raw && k_out >= k_in)
                    {
                        turn_out *= (turn_in / turn_in_raw);
                    }
                }

                /* 外轮按 pwm_base + turn_out 冲到 10000 上限时，被削掉的 excess
                 * 继续从内轮扣掉（pwm_base 本身不改），使实际差速保持
                 * turn_out + turn_in，直到内轮到 0 的物理下限。
                 * 仅真正大差速过弯（abs_turn > 1500 PWM 且 k_in > k_out）才平滑泄放多余积分。 */
                if (abs_turn > 1500.0f && turn_in > turn_out && k_in > k_out &&
                    c->pid_avg.integral > 0.0f)
                {
                    float asym_diff = turn_in - turn_out;
                    float excess_diff = (abs_turn - 1500.0f) * (k_in - k_out);
                    float bleed;
                    if (asym_diff > excess_diff) asym_diff = excess_diff;
                    bleed = 0.5f * asym_diff * (dt / 0.120f);
                    c->pid_avg.integral = (c->pid_avg.integral > bleed)
                                        ? (c->pid_avg.integral - bleed) : 0.0f;
                }

                {
                    float in_pwm = pwm_base - turn_in;
                    float out_pwm = pwm_base + turn_out;
                    if (avg_ref > 0.0f && pwm_base < TASK_BRAKE_MIX_THRESH_PWM)
                    {
                        float in_floor = -TASK_INNER_REV_MAX_PWM;
                        float avg_cap = pwm_base + 1200.0f;
                        if (avg_cap < 1500.0f) avg_cap = 1500.0f;
                        if (avg_ref > TASK_INNER_REV_MAX_RPM)
                        {
                            float alpha = (TASK_BRAKE_MIX_THRESH_PWM - pwm_base)
                                        / (TASK_BRAKE_MIX_THRESH_PWM - 400.0f);
                            if (alpha < 0.0f) alpha = 0.0f;
                            if (alpha > 1.0f) alpha = 1.0f;
                            in_floor = alpha * TASK_BRAKE_INNER_FLOOR_PWM;
                        }
                        else if (pwm_base > 0.0f && in_pwm < 0.0f)
                        {
                            in_pwm += TASK_INNER_REV_DEADBAND_PWM;
                            if (in_pwm > 0.0f) in_pwm = 0.0f;
                        }
                        /* 限制制动力和平均输出，避免内轮触底时同比削弱外轮。 */
                        if (in_pwm < in_floor) in_pwm = in_floor;
                        if (out_pwm < in_floor) out_pwm = in_floor;
                        if (out_pwm > 2.0f * avg_cap - in_pwm)
                            out_pwm = 2.0f * avg_cap - in_pwm;
                    }
                    else if (avg_ref > TASK_INNER_REV_MAX_RPM &&
                             pwm_base >= TASK_BRAKE_MIX_THRESH_PWM &&
                             out_pwm > BOARD_PWM_LIMIT)
                    {
                        /* 高速前进外轮已削顶：内轮同步再削 excess，保完整差速；
                         * 内轮最低到 0（高速禁止反转）。 */
                        float excess = out_pwm - BOARD_PWM_LIMIT;
                        out_pwm = BOARD_PWM_LIMIT;
                        in_pwm -= excess;
                        if (in_pwm < 0.0f) in_pwm = 0.0f;
                    }
                    in_pwm = clamp(in_pwm, BOARD_PWM_LIMIT);
                    out_pwm = clamp(out_pwm, BOARD_PWM_LIMIT);
                    c->output[0] = turn >= 0.0f ? in_pwm : out_pwm;
                    c->output[1] = turn >= 0.0f ? out_pwm : in_pwm;
                }
            }
        }
    }
    else
    {
        c->pwm_base = 0.0f;
        /* 盲盒独立使用低速 PID；手动调速、巡线旁路使用常规双轮 PID。 */
        for (i = 0U; i < 2U; i++)
        {
            Car_PidInc_Struct *pid = c->orbit_wheels ? &c->pid_orbit[i] : &c->pid_speed[i];
            c->reference[i] = c->target[i] * fault_scale;

            if (c->open_loop[i])
            {
                c->open_loop_us[i] += dt_us;
                if (c->open_loop_us[i] >= BT_OPENLOOP_TIMEOUT_MS * 1000U)
                {
                    c->open_loop[i] = 0U;
                    c->open_loop_pwm[i] = 0.0f;
                    c->output[i] = 0.0f;
                    Car_PidInc_reset(pid);
                }
                else
                {
                    Car_PidInc_reset(pid);
                    c->output[i] = c->open_loop_pwm[i];
                }
            }
            else if (c->reference[i] == 0.0f && c->target[i] == 0.0f)
            {
                c->output[i] = 0.0f;
                Car_PidInc_reset(pid);
            }
            else
            {
                c->output[i] = Car_PidInc_update_dt(pid,
                                                    c->reference[i],
                                                    c->speed[i],
                                                    0.0f,
                                                    dt);
                if (pid->fault)
                {
                    c->output[i] = 0.0f;
                    Car_Fault(c, CAR_CONTROLLER_FAULT);
                }
            }
        }
    }

    if (c->state != CAR_RUN)
    {
        return;
    }

    /* 第三步：双轮统一运行保护（超速 / 堵转 / 方向异常）。 */
    for (i = 0U; i < 2U; i++)
    {
        float abs_speed = absolute(c->speed[i]);

        if (abs_speed > BOARD_OVERSPEED_RPM)
        {
            c->overspeed_us[i] += dt_us;
            if (c->overspeed_us[i] >= 100000U)
            {
                Car_Fault(c, CAR_OVERSPEED_FAULT);
                return;
            }
        }
        else
        {
            c->overspeed_us[i] = 0U;
        }

        c->slow_speed[i] += (dt / (0.095f + dt)) * (abs_speed - c->slow_speed[i]);

        if ((absolute(c->reference[i]) >= 40.0f || c->open_loop[i]) &&
            absolute(c->output[i]) >= TASK_STALL_PWM &&
            abs_speed < 10.0f)
        {
            c->stall_us[i] += dt_us;
            if (c->stall_us[i] >= TASK_STALL_TIMEOUT_MS * 1000U)
            {
                Car_Fault(c, CAR_STALL_FAULT);
            }
        }
        else
        {
            c->stall_us[i] = 0U;
        }

        if ((c->reference[i] * c->speed[i] < 0.0f || c->open_loop[i]) &&
            c->output[i] * c->speed[i] < 0.0f &&
            abs_speed > 100.0f &&
            abs_speed >= c->slow_speed[i] - 5.0f)
        {
            c->direction_us[i] += dt_us;
            if (c->direction_us[i] >= TASK_DIRECTION_TIMEOUT_MS * 1000U)
            {
                Car_Fault(c, CAR_DIRECTION_FAULT);
            }
        }
        else
        {
            c->direction_us[i] = 0U;
        }
    }
}

void Car_Tick(Car_Core *c, int32_t left_count, int32_t right_count)
{
    Car_TickDt(c, left_count, right_count, BOARD_PERIOD_MS * 1000U);
}
