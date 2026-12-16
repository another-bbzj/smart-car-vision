#ifndef DRV_GYRO_H
#define DRV_GYRO_H

/*
 * ============================================================================
 * 文件名称：Drv_Gyro.h
 * ============================================================================
 * 模块功能：MPU6050 陀螺仪 Z 轴角速度采集、每次复位 2 秒高精度零偏标定、
 *           去零偏后的 Z 轴角度积分和失效判定。
 *
 *   外设资源：I²C（NEUQ 库硬件 I²C，400 kHz）上的 MPU6050，内部 ODR = 1000 Hz。
 *
 *   运行视角
 *     1. 每次 MCU 复位（Gyro_Init）自动清空标定状态与 Z 轴角度；
 *     2. 标定阶段以 1 ms（1000 Hz）高速采满 2000 个静止样本（约 2.0 s，先丢弃
 *        上电初期 25 个预热样本），用 double 累加求高精度零偏；
 *     3. 标定完成后切回 5 ms（200 Hz）常规采样，与 5 ms 控制中断同频，同时对
 *        去零偏 Z 轴角速度做梯形积分得到 Z 轴角度供 LCD 显示与调试。
 * ============================================================================
 */

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 外设：MPU6050（I²C）
 * 功能：采样周期、零偏标定样本数、静止判定、角度死区与安装方向。
 * 取值说明：
 *   GYRO_POLL_MS             2 ms（500 Hz）：正常运行过采样周期，消除与 5 ms 控制中断同频拍频丢步；
 *   GYRO_CALIB_POLL_MS       1 ms（1000 Hz）：标定阶段与 MPU6050 1 kHz ODR 对齐；
 *   GYRO_WARMUP_SAMPLES      25 个样本（约 25 ms）：丢弃唤醒初期瞬态读数；
 *   GYRO_BIAS_SAMPLES        2000 个样本（2000 × 1 ms ≈ 2.0 s）：高精度求零偏；
 *   GYRO_STILL_RATE_RAD_S    0.12 rad/s（~6.9 deg/s）：相对当前均值抖动超限即重采；
 *   GYRO_STILL_ABS_MAX_RAD_S 0.50 rad/s（~28.6 deg/s）：允许芯片出厂大零偏上限；
 *   GYRO_ANGLE_DEADBAND_RAD_S 0.003 rad/s（~0.17 deg/s）：仅用于显示角度防慢漂，
 *                             不影响 Gyro_RateRad() 控制角速度线性度；
 *   GYRO_STALE_MS            40 ms：超过它认为陀螺数据过期，巡线不再信任；
 *   GYRO_SIGN                1.0：车体逆时针为正；若装反改成 -1.0。
 * ------------------------------------------------------------------------- */
#define GYRO_POLL_MS                 2U     /* 正常运行过采样间隔，毫秒（500 Hz，消除 5 ms 节拍拍频滞后） */
#define GYRO_CALIB_POLL_MS           1U     /* 零偏标定采样间隔，毫秒（1000 Hz） */
#define GYRO_WARMUP_SAMPLES          25U    /* 标定前丢弃的唤醒预热样本数 */
#define GYRO_BIAS_SAMPLES            2000U  /* 冷启动 2 秒零偏标定样本个数（1000 Hz × 2 s） */
#define GYRO_LAUNCH_BIAS_SAMPLES     1000U  /* 每次发车前 1 秒零偏标定样本个数（1000 Hz × 1 s） */
#define GYRO_LAUNCH_CALIB_TIMEOUT_MS 6000U  /* 发车前校零超时上限（车身持续晃动超时取消），毫秒 */
#define GYRO_I2C_RECOVER_FAILS       10U    /* 静止时连续 I²C 读失败达到该次数自动重启 MPU6050 */
#define GYRO_STILL_RATE_RAD_S        0.12f  /* 标定期间相对均值允许的最大抖动，rad/s */
#define GYRO_STILL_ABS_MAX_RAD_S     0.50f  /* 标定期间允许的原始角速度绝对上限，rad/s */
#define GYRO_ANGLE_DEADBAND_RAD_S    0.003f /* 显示用 Z 轴角度静止积分死区，rad/s */
#define GYRO_STALE_MS                40U    /* 数据过期门限，单位毫秒 */
#define GYRO_SIGN                    1.0f   /* 车体逆时针为正；装反改为 -1.0f */

/*
 * 函数名称：Gyro_Init
 * 函数功能：初始化 MPU6050，复位标定计数与 Z 轴角度，记录“是否在位”。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：每次 MCU 复位启动时调用一次，自动触发 2 秒 2000 样本零偏标定；
 *           不在位时 Gyro_Present() 返回 0，上层自动退回轮速推算 yaw。
 */
void Gyro_Init(void);

/*
 * 函数名称：Gyro_Recalibrate
 * 函数功能：在主循环中安全执行 MPU6050 硬件重初始化（解锁 I²C 总线、软复位、唤醒并重写量程/DLPF）
 *           并启动新一轮 1 kHz 静止零偏标定与 Z 轴角度清零；专用于每次发车前及撞击失灵自恢复。
 * 参数说明：target_samples —— 本轮标定样本数（0 时默认 GYRO_LAUNCH_BIAS_SAMPLES = 1000）。
 * 返回参数：无。
 * 备注信息：只能在主循环调用（内含 ~220 ms 硬件复位延时），禁止在 PIT 中断中调用。
 */
void Gyro_Recalibrate(unsigned target_samples);

/* 查询当前校零目标样本数（冷启动 2000 / 发车重校 1000）。 */
unsigned Gyro_TargetSamples(void);

/* 查询本轮校零是否已圆满完成且数据有效（1=已完成，0=校零中或硬件不在位）。 */
uint8_t Gyro_Calibrated(void);

/*
 * 函数名称：Gyro_Poll
 * 函数功能：主循环调用，读一次 Z 轴角速度；标定阶段以 1 kHz 采满 2 秒共
 *           2000 个静止样本求零偏，完成后以 200 Hz 输出去零偏角速度并积分 Z 轴角度。
 * 参数说明：chassis_still —— 1 表示整车静止（停车且轮速近似为 0）。
 * 返回参数：无。
 * 备注信息：标定期间车身一动就清零重来；读数失败把数据标记为过期。
 */
void Gyro_Poll(uint8_t chassis_still);

/*
 * 函数名称：Gyro_Present
 * 函数功能：查询上电时 MPU6050 是否初始化成功。
 * 参数说明：无。
 * 返回参数：1 在位；0 不在位。
 */
uint8_t Gyro_Present(void);

/*
 * 函数名称：Gyro_Fresh
 * 函数功能：查询当前陀螺快照是否新鲜（未过期）。
 * 参数说明：无。
 * 返回参数：1 新鲜可用；0 过期或从未成功采样。
 */
uint8_t Gyro_Fresh(void);

/*
 * 函数名称：Gyro_RateRad
 * 函数功能：取最近一次去零偏后的 Z 轴角速度（无死区，供控制环使用）。
 * 参数说明：无。
 * 返回参数：角速度，单位 rad/s，逆时针为正。
 */
float Gyro_RateRad(void);

/*
 * 函数名称：Gyro_AngleRad
 * 函数功能：取标定完成后的 Z 轴累计角度（梯形积分）。
 * 参数说明：无。
 * 返回参数：角度，单位 rad，逆时针为正。
 */
float Gyro_AngleRad(void);

/*
 * 函数名称：Gyro_AngleDeg
 * 函数功能：取标定完成后的 Z 轴累计角度（角度制，供 LCD 显示）。
 * 参数说明：无。
 * 返回参数：角度，单位 deg，逆时针为正。
 */
float Gyro_AngleDeg(void);

/*
 * 函数名称：Gyro_ResetAngle
 * 函数功能：把 Z 轴累计角度清零（不重新标定零偏）。
 * 参数说明：无。
 * 返回参数：无。
 */
void Gyro_ResetAngle(void);

/*
 * 函数名称：Gyro_Samples
 * 函数功能：取已累计的零偏标定样本数，用于菜单显示“标定进度”。
 * 参数说明：无。
 * 返回参数：0..GYRO_BIAS_SAMPLES。
 */
unsigned Gyro_Samples(void);

/*
 * 函数名称：Gyro_BiasRad
 * 函数功能：取当前零偏估计值，仅用于 LCD 显示与调试。
 * 参数说明：无。
 * 返回参数：零偏，单位 rad/s。
 */
float Gyro_BiasRad(void);

#endif
