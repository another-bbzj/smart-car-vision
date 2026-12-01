/*
 * ============================================================================
 * 文件名称：Pid.c
 * ============================================================================
 * 模块功能：轻量化速度环 PI(+D) 实现。
 *
 *   只保留一条干净的无漂移计算通路：
 *     - P 项（支持目标权重 beta）
 *     - D 项（测量值一阶低通微分，目标阶跃无微分冲击，默认 Kd=0）
 *     - 线性前馈（Kv·target + Ka·accel ± Ks）
 *     - 条件积分抗饱和（输出饱和且误差同向时冻结积分，反向立即退饱和）
 *     - 全链路有限数校验（NaN/Inf 锁存 fault 并归零输出）
 * ============================================================================
 */
#include "Pid.h"

#include <float.h>
#include <string.h>

static uint8_t number(float x)
{
    return x <= FLT_MAX && x >= -FLT_MAX;
}

static float clip(float x, float limit)
{
    if (x > limit)
    {
        return limit;
    }
    if (x < -limit)
    {
        return -limit;
    }
    return x;
}

void Car_PidInc_reset(Car_PidInc_Struct *p)
{
    p->integral = 0.0f;
    p->last_measure = 0.0f;
    p->last_output = 0.0f;
    p->derivative = 0.0f;
    p->p_term = 0.0f;
    p->d_term = 0.0f;
    p->ff_term = 0.0f;
    p->delta = 0.0f;
    p->started = 0U;
    p->fault = 0U;
    p->saturated = 0U;
}

uint8_t Car_PidInc_init(Car_PidInc_Struct *p, float kp, float ki, float kd, float limit)
{
    memset(p, 0, sizeof(*p));

    if (!number(kp) || !number(ki) || !number(kd) || !number(limit) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f ||
        kp > 655.35f || ki > 655.35f || kd > 655.35f ||
        limit <= 0.0f || limit > 10000.0f)
    {
        p->fault = 1U;
        return 0U;
    }

    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->output_limit = limit;
    p->integral_limit = limit;
    p->beta = 1.0f;
    p->derivative_tau_s = PID_D_TAU_S;
    return 1U;
}

uint8_t Car_PidInc_configure(Car_PidInc_Struct *p, float beta, float tau, float fraction, float ks, float kv, float ka)
{
    if (!number(beta) || !number(tau) || !number(fraction) ||
        !number(ks) || !number(kv) || !number(ka) ||
        beta < 0.0f || beta > 1.0f ||
        tau < 0.0f || tau > 1.0f ||
        fraction <= 0.0f || fraction > 1.0f ||
        ks < 0.0f || kv < 0.0f || ka < 0.0f ||
        ks > p->output_limit || kv > 10000.0f || ka > 10000.0f ||
        p->output_limit <= 0.0f)
    {
        return 0U;
    }

    p->beta = beta;
    p->derivative_tau_s = tau;
    p->integral_limit = fraction * p->output_limit;
    p->ks = ks;
    p->kv = kv;
    p->ka = ka;

    Car_PidInc_reset(p);
    return 1U;
}

float Car_PidInc_update_dt(Car_PidInc_Struct *p, float target, float measure, float acceleration, float dt)
{
    float error;
    float raw_d = 0.0f;
    float d_alpha;
    float p_term;
    float d_term;
    float ff_term;
    float base;
    float candidate;
    float unclamped;
    float output;

    if (p->fault)
    {
        return 0.0f;
    }

    if (!number(target) || !number(measure) || !number(acceleration) || !number(dt) ||
        dt < 0.0001f || dt > 0.1f ||
        !number(p->kp) || !number(p->ki) || !number(p->kd) || !number(p->integral) ||
        !number(p->output_limit) || p->output_limit <= 0.0f ||
        p->output_limit > 10000.0f)
    {
        goto invalid;
    }

    error = target - measure;

    /* 对测量值求导，避免目标阶跃引起微分冲击；首拍跳过差分。 */
    if (p->started)
    {
        raw_d = (measure - p->last_measure) / dt;
    }
    p->last_measure = measure;
    p->started = 1U;

    d_alpha = dt / (p->derivative_tau_s + dt);
    p->derivative += d_alpha * (raw_d - p->derivative);

    p_term = p->kp * (p->beta * target - measure);
    d_term = -p->kd * 0.005f * p->derivative;

    /* 线性前馈：速度斜率 + 加速度 + 运行死区（符号随目标方向）。 */
    ff_term = p->kv * target + p->ka * acceleration;
    if (target > 1.0f)
    {
        ff_term += p->ks;
    }
    else if (target < -1.0f)
    {
        ff_term -= p->ks;
    }

    base = p_term + d_term + ff_term;
    candidate = clip(p->integral + p->ki * error * (dt / 0.005f), p->integral_limit);

    if (!number(base) || !number(candidate))
    {
        goto invalid;
    }

    /* 条件积分抗饱和：输出已朝误差同方向饱和时拒绝本次积分。 */
    unclamped = base + candidate;
    if (!((unclamped > p->output_limit && error > 0.0f) ||
          (unclamped < -p->output_limit && error < 0.0f)))
    {
        p->integral = candidate;
    }

    unclamped = base + p->integral;
    if (!number(unclamped))
    {
        goto invalid;
    }

    output = clip(unclamped, p->output_limit);
    p->delta = output - p->last_output;
    p->saturated = (uint8_t)(unclamped > p->output_limit || unclamped < -p->output_limit);
    p->p_term = p_term;
    p->d_term = d_term;
    p->ff_term = ff_term;
    p->last_output = output;
    return output;

invalid:
    p->fault = 1U;
    p->last_output = 0.0f;
    return 0.0f;
}

float Car_PidInc_update(Car_PidInc_Struct *p, float target, float measure)
{
    return Car_PidInc_update_dt(p, target, measure, 0.0f, 0.005f);
}
