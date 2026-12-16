/*
 * ============================================================================
 * 文件名称：Drv_Gyro.c
 * ============================================================================
 * 模块功能
 * ----------------------------------------------------------------------------
 * MPU6050 的 Z 轴角速度读取、每次复位 2 秒高精度零偏标定与 Z 轴角度积分：
 *   1. Gyro_Init()  ：初始化器件，清零标定状态与 Z 轴角度，记录在位标志；
 *   2. Gyro_Poll()  ：标定阶段主循环以 1 kHz（1 ms）丢弃 25 个唤醒预热样本后
 *                     采满 2000 个静止样本（约 2.0 s），用 double 累加求精确零偏；
 *                     完成后由 1 µs 硬件时基门控约 555 Hz 过采样去零偏输出，
 *                     并用精确 dt 做梯形积分得 Z 轴角度（时基不可用时回退 5 ms）；
 *   3. Gyro_*()     ：给控制中断/菜单提供原子快照。
 *
 * 为什么标定要求“车静止”：
 *   零偏是静止时的读数均值。标定期间车身一动，均值里就混进真实角速度，
 *   整段比赛的 yaw 都会漂，所以相对均值跳动超限或车轮转动就清零重来。
 *
 * 函数列表
 *   void     Gyro_Init(void)
 *   void     Gyro_Poll(uint8_t chassis_still)
 *   uint8_t  Gyro_Present(void)
 *   uint8_t  Gyro_Fresh(void)
 *   float    Gyro_RateRad(void)
 *   float    Gyro_AngleRad(void)
 *   float    Gyro_AngleDeg(void)
 *   void     Gyro_ResetAngle(void)
 *   unsigned Gyro_Samples(void)
 *   float    Gyro_BiasRad(void)
 * ============================================================================
 */
#include "NEUQ_lib_include.h"
#include "Board_Config.h"
#include "Drv_Gyro.h"
#include "Drv_Clock.h"
#include <math.h>

#define GYRO_DEG_TO_RAD_D   0.017453292519943295
#define GYRO_RAD_TO_DEG_F   57.2957795f
#define GYRO_DLPF_20HZ_CFG  0x04U   /* MPU6050 CONFIG=4：20 Hz 硬件低通（8.3 ms 延迟），片内滤除 30~120 Hz 电机/底盘共振 */

static void gyro_apply_dlpf(uint8_t present)
{
    if (!present)
    {
        return;
    }
    (void)NEUQ_Hard_IIC_write_8bit_reg(MPU6050_HARD_IIC_USE, MPU6050_ADDR,
                                       MPU6050_CONFIG, GYRO_DLPF_20HZ_CFG);
}

/* 1 表示 MPU6050 初始化成功。 */
static volatile uint8_t s_present;

/* 1 表示 s_rate / s_angle_out 是有效快照（控制中断和菜单读它）。 */
static volatile uint8_t s_valid;

/* 去零偏后的 Z 轴角速度（rad/s，无死区）和 Z 轴角度快照（rad）。 */
static volatile float s_rate;
static volatile float s_angle_out;

/* 快照时间，单位毫秒。 */
static volatile uint32_t s_stamp;

/* 双精度零偏估计、标定样本和与角度积分器（避免 2000 样本累加与长时间积分舍入误差）。 */
static double s_bias;
static double s_sum;
static double s_angle_rad;
static double s_prev_angle_rate;

/* 预热计数、已累计与目标标定样本数，以及连续 I²C 失败计数。 */
static unsigned s_warmup;
static volatile unsigned s_samples;
static volatile unsigned s_target_samples;
static unsigned s_i2c_fail_streak;

/* 上一次采样与角度积分时间，单位毫秒（仅主循环访问）。 */
static uint32_t s_last_ms;
static uint32_t s_angle_stamp_ms;

/* 上一次采样与角度积分时间的 1 µs 硬件时间戳（仅主循环访问）。 */
static uint32_t s_last_poll_us;
static uint32_t s_angle_stamp_us;

/*
 * 函数名称：Gyro_Init
 * 函数功能：初始化 MPU6050 并复位标定状态与 Z 轴角度。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：必须在 I²C 初始化之后调用；每次 MCU 复位调用一次，自动执行
 *           2 秒 2000 样本静止校零；失败不影响其他模块启动。
 */
void Gyro_Init(void)
{
    uint32_t now;

    s_present = NEUQ_MPU6050_init();
    gyro_apply_dlpf(s_present);
    now = HAL_GetTick();
    s_valid = 0U;
    s_rate = 0.0f;
    s_angle_out = 0.0f;
    s_stamp = 0U;
    s_bias = 0.0;
    s_sum = 0.0;
    s_angle_rad = 0.0;
    s_prev_angle_rate = 0.0;
    s_warmup = 0U;
    s_samples = 0U;
    s_target_samples = GYRO_BIAS_SAMPLES;
    s_i2c_fail_streak = 0U;
    s_last_ms = now;
    s_angle_stamp_ms = now;
    s_last_poll_us = Clock_CounterUs();
    s_angle_stamp_us = s_last_poll_us;
}

void Gyro_Recalibrate(unsigned target_samples)
{
    uint32_t mask;
    uint32_t now;
    uint8_t ok;

    if (target_samples == 0U)
    {
        target_samples = GYRO_LAUNCH_BIAS_SAMPLES;
    }

    /* 先原子置为“未就绪/校零中”，防止 PIT 中断在硬件复位期间读到旧脏数据。 */
    mask = __get_PRIMASK();
    __disable_irq();
    s_valid = 0U;
    s_rate = 0.0f;
    s_angle_out = 0.0f;
    s_samples = 0U;
    s_target_samples = target_samples;
    __set_PRIMASK(mask);

    /* 开中断执行 I²C 总线解锁 + MPU6050 软复位唤醒 + 量程/DLPF 重写（撞击掉电/锁死后彻底自愈）；
     * 若首次总线残留未完全释放，立即重试一次。 */
    ok = NEUQ_MPU6050_init();
    if (!ok)
    {
        ok = NEUQ_MPU6050_init();
    }
    gyro_apply_dlpf(ok);
    now = HAL_GetTick();

    mask = __get_PRIMASK();
    __disable_irq();
    s_present = ok;
    s_valid = 0U;
    s_rate = 0.0f;
    s_angle_out = 0.0f;
    s_stamp = 0U;
    s_bias = 0.0;
    s_sum = 0.0;
    s_angle_rad = 0.0;
    s_prev_angle_rate = 0.0;
    s_warmup = 0U;
    s_samples = 0U;
    s_target_samples = target_samples;
    s_i2c_fail_streak = 0U;
    s_last_ms = now;
    s_angle_stamp_ms = now;
    s_last_poll_us = Clock_CounterUs();
    s_angle_stamp_us = s_last_poll_us;
    __set_PRIMASK(mask);
}

/*
 * 函数名称：Gyro_Poll
 * 函数功能：读一次 Z 轴角速度；标定阶段以 1 kHz 累计 2000 个静止样本求零偏，
 *           标定完成后以 200 Hz 输出去零偏角速度并梯形积分 Z 轴角度。
 * 参数说明：chassis_still —— 1 表示整车静止。
 * 返回参数：无。
 * 备注信息：读数失败把 s_valid 清零（数据过期），巡线自动退回轮速推算；
 *           标定完成后以临界区方式一次性更新快照，避免读到半新半旧的值。
 */
void Gyro_Poll(uint8_t chassis_still)
{
    uint8_t raw[2];          /* 原始高/低字节 */
    int16_t raw_z;           /* 有符号 16 位原始 Z 轴读数 */
    double rate;             /* 本次双精度读数，rad/s */
    float rate_f;            /* 本次单精度读数，供静止门限判断 */
    uint32_t now = HAL_GetTick();
    unsigned target = s_target_samples ? s_target_samples : GYRO_BIAS_SAMPLES;
    int normal_poll = (s_samples >= target) ? 1 : 0;
    uint8_t clock_ready = Clock_Ready();
    uint32_t now_us = clock_ready ? Clock_CounterUs() : 0U;
    uint32_t poll_ms = normal_poll ? GYRO_POLL_MS : GYRO_CALIB_POLL_MS;

    if (!s_present)
    {
        return;
    }
    /* 常规运行：由 1 µs 硬件时基做 1800 µs 过采样门控，直接绕过 2 ms
     * HAL_GetTick 量化门限，彻底消除 1 ms SysTick 拍频抖动；
     * 仅在毫秒节拍未溢出 50 ms 时启用（兼容 16 位 TIM7 回绕）。
     * 标定阶段或时基不可用时回退原有毫秒节拍门控。 */
    if (normal_poll && clock_ready && (uint32_t)(now - s_last_ms) < 50U)
    {
        if (Clock_DiffUs(now_us, s_last_poll_us) < 1800U)
        {
            return;
        }
    }
    else if ((uint32_t)(now - s_last_ms) < poll_ms)
    {
        return;
    }
    s_last_ms = now;
    if (clock_ready)
    {
        s_last_poll_us = now_us;
    }

    if (!NEUQ_Hard_IIC_read_8bit_reg(MPU6050_HARD_IIC_USE, MPU6050_ADDR,
                                     MPU6050_GYRO_ZOUT_H, raw, 2))
    {
        s_valid = 0U;
        s_prev_angle_rate = 0.0;
        s_angle_stamp_ms = now;
        s_angle_stamp_us = Clock_CounterUs();
        if (s_i2c_fail_streak < 0xFFFFU)
        {
            s_i2c_fail_streak++;
        }
        /* 撞击导致 I²C 挂死后，只要小车已停稳，自动在主循环重初始化并校零自愈。 */
        if (chassis_still && s_i2c_fail_streak >= GYRO_I2C_RECOVER_FAILS)
        {
            Gyro_Recalibrate(GYRO_LAUNCH_BIAS_SAMPLES);
        }
        return;
    }
    s_i2c_fail_streak = 0U;

    raw_z = (int16_t)(((uint16_t)raw[0] << 8) | (uint16_t)raw[1]);
    rate = (double)GYRO_SIGN * (double)MPU6050_gyro_transition(raw_z) * GYRO_DEG_TO_RAD_D;
    rate_f = (float)rate;

    /* 标定阶段：先丢弃唤醒初期预热样本，再采满目标静止样本（冷启动 2.0 s / 发车前 1.0 s）。 */
    if (s_samples < target)
    {
        if (!chassis_still || fabsf(rate_f) > GYRO_STILL_ABS_MAX_RAD_S)
        {
            s_warmup = 0U;
            s_samples = 0U;
            s_sum = 0.0;
            return;
        }
        if (s_warmup < GYRO_WARMUP_SAMPLES)
        {
            s_warmup++;
            return;
        }
        if (s_samples > 0U &&
            fabsf(rate_f - (float)(s_sum / (double)s_samples)) > GYRO_STILL_RATE_RAD_S)
        {
            s_samples = 0U;
            s_sum = 0.0;
            return;
        }

        s_sum += rate;
        if (++s_samples == target)
        {
            uint32_t mask = __get_PRIMASK();
            s_bias = s_sum / (double)target;
            s_angle_rad = 0.0;
            s_prev_angle_rate = 0.0;
            s_angle_stamp_ms = now;
            s_angle_stamp_us = Clock_CounterUs();
            s_last_poll_us = s_angle_stamp_us;
            __disable_irq();
            s_rate = 0.0f;
            s_angle_out = 0.0f;
            s_stamp = now;
            s_valid = 1U;
            __set_PRIMASK(mask);
        }
        return;
    }

    /* 常规运行：双精度扣零偏；控制角速度保持零死区线性，显示角度做带微死区梯形积分。 */
    {
        double corrected = rate - s_bias;
        double rate_for_angle = (fabs(corrected) < (double)GYRO_ANGLE_DEADBAND_RAD_S)
                                ? 0.0 : corrected;
        double dt_s = 0.0;
        int angle_dt_ok = 0;
        uint32_t mask;

        /* 角度积分优先使用 1 µs 硬件时间戳精确 dt；时基不可用或毫秒节拍过期时
         * 回退到原有 HAL_GetTick() 毫秒逻辑。 */
        if (Clock_Ready() && (uint32_t)(now - s_angle_stamp_ms) < 50U)
        {
            uint32_t now_us = Clock_CounterUs();
            uint32_t dt_us = Clock_DiffUs(now_us, s_angle_stamp_us);
            if (dt_us > 0U && dt_us <= 50000U)
            {
                dt_s = (double)dt_us * 1e-6;
                angle_dt_ok = 1;
            }
            s_angle_stamp_us = now_us;
        }
        if (!angle_dt_ok)
        {
            uint32_t dt_ms = (uint32_t)(now - s_angle_stamp_ms);
            if (dt_ms > 0U && dt_ms <= 100U)
            {
                dt_s = (double)dt_ms * 0.001;
                angle_dt_ok = 1;
            }
            if (Clock_Ready())
            {
                s_angle_stamp_us = Clock_CounterUs();
            }
        }
        if (angle_dt_ok)
        {
            s_angle_rad += 0.5 * (s_prev_angle_rate + rate_for_angle) * dt_s;
        }
        s_prev_angle_rate = rate_for_angle;
        s_angle_stamp_ms = now;

        mask = __get_PRIMASK();
        __disable_irq();
        s_rate = (float)corrected;
        s_angle_out = (float)s_angle_rad;
        s_stamp = now;
        s_valid = 1U;
        __set_PRIMASK(mask);
    }
}

/*
 * 函数名称：Gyro_Present
 * 函数功能：查询 MPU6050 是否在位。
 * 参数说明：无。
 * 返回参数：1 在位；0 不在位。
 */
uint8_t Gyro_Present(void)
{
    return s_present;
}

/*
 * 函数名称：Gyro_Fresh
 * 函数功能：查询陀螺快照是否在 GYRO_STALE_MS 内更新过。
 * 参数说明：无。
 * 返回参数：1 可用；0 过期。
 */
uint8_t Gyro_Fresh(void)
{
    return (s_valid && (uint32_t)(HAL_GetTick() - s_stamp) <= GYRO_STALE_MS) ? 1U : 0U;
}

/*
 * 函数名称：Gyro_RateRad
 * 函数功能：取去零偏后的 Z 轴角速度（无死区）。
 * 参数说明：无。
 * 返回参数：rad/s，逆时针为正。
 */
float Gyro_RateRad(void)
{
    return s_rate;
}

/*
 * 函数名称：Gyro_AngleRad
 * 函数功能：取标定完成后的 Z 轴累计角度（弧度）。
 * 参数说明：无。
 * 返回参数：rad，逆时针为正。
 */
float Gyro_AngleRad(void)
{
    return s_angle_out;
}

/*
 * 函数名称：Gyro_AngleDeg
 * 函数功能：取标定完成后的 Z 轴累计角度（角度）。
 * 参数说明：无。
 * 返回参数：deg，逆时针为正。
 */
float Gyro_AngleDeg(void)
{
    return s_angle_out * GYRO_RAD_TO_DEG_F;
}

/*
 * 函数名称：Gyro_ResetAngle
 * 函数功能：把 Z 轴累计角度清零（不重新标定零偏）。
 * 参数说明：无。
 * 返回参数：无。
 */
void Gyro_ResetAngle(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    s_angle_rad = 0.0;
    s_prev_angle_rate = 0.0;
    s_angle_out = 0.0f;
    s_angle_stamp_ms = HAL_GetTick();
    s_angle_stamp_us = Clock_CounterUs();
    s_last_poll_us = s_angle_stamp_us;
    __set_PRIMASK(mask);
}

/*
 * 函数名称：Gyro_Samples
 * 函数功能：返回零偏标定已累计的样本数。
 * 参数说明：无。
 * 返回参数：0..GYRO_BIAS_SAMPLES。
 */
unsigned Gyro_Samples(void)
{
    return s_samples;
}

unsigned Gyro_TargetSamples(void)
{
    return s_target_samples ? s_target_samples : GYRO_BIAS_SAMPLES;
}

uint8_t Gyro_Calibrated(void)
{
    unsigned target = s_target_samples ? s_target_samples : GYRO_BIAS_SAMPLES;
    return (s_present && s_valid && s_samples >= target) ? 1U : 0U;
}

/*
 * 函数名称：Gyro_BiasRad
 * 函数功能：取当前零偏估计，供 LCD 显示与调试。
 * 参数说明：无。
 * 返回参数：rad/s。
 */
float Gyro_BiasRad(void)
{
    return (float)s_bias;
}
