#ifndef PID_MODULE_H
#define PID_MODULE_H
/*
 * ============================================================================
 * 文件名称：Pid.h
 * ============================================================================
 * 模块功能：轻量化速度环 PI(+D) 控制器（Car_PidInc_*）。
 *
 *   控制律：
 *     u = Kp·(beta·target - measure)
 *       + I                                 （条件积分抗饱和）
 *       + (-Kd × 0.005 × d(measure)/dt)     （一阶低通测量微分，默认 Kd=0）
 *       + Kv·target + Ka·acceleration ± Ks  （线性速度 + 运行死区前馈）
 *     out = clip(u, output_limit)
 *
 *   已删除的冗余逻辑：
 *     - 位置式 PID（Car_Pid_*）已全部删除；
 *     - 低速增益调度、近设定点 Ki 软化、60/40 大误差积分冻结、
 *       起步衰减前馈模型、100 拍重锚定均已删除，只保留最核心的
 *       PI(+D) + 线性前馈 + 条件抗饱和 + NaN/Inf 数值安全检查。
 *
 *   单位约定：
 *     - 目标/反馈：rpm；加速度：rpm/s；输出与前馈：PWM 数值；
 *     - Ki/Kd 沿用 5 ms 离散增益：
 *         ΔI = Ki × error × (dt / 0.005)
 *         D  = -Kd × 0.005 × d(measure)/dt
 * ============================================================================
 */

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 速度环默认增益（5 ms 节拍，配合 2 拍 10 ms 测速窗 + 8 ms 低通 + 线性前馈）
 * 说明：线性前馈已覆盖约 90~95% 稳态 PWM，PI 只修残余误差，因此 Kp/Ki 保持
 *       适中即可做到无超调、低纹波、响应快。菜单与蓝牙命令 4 可随时修改。
 * ------------------------------------------------------------------------- */
#define PID_DEFAULT_KP           10.0f    /* 速度环比例增益，PWM/rpm */
#define PID_DEFAULT_KI           0.8f     /* 速度环积分增益，PWM/(rpm·5ms) */
#define PID_DEFAULT_KD           0.0f     /* 速度环微分增益，默认 0（纯 PI） */

/* ---------------------------------------------------------------------------
 * 微分低通与比例目标权重
 * ------------------------------------------------------------------------- */
#define PID_D_TAU_S              0.020f   /* 微分测量一阶低通时间常数，秒 */
#define PID_SETPOINT_WEIGHT      1.0f     /* 比例项目标权重，范围 [0, 1] */

/* ---------------------------------------------------------------------------
 * 线性运行前馈：PWM_ff = dead_run + gain × |rpm|
 * 说明：来自空载/着地开环拟合；巡线平均速度环取两轮均值，手动双轮分别取左右。
 * ------------------------------------------------------------------------- */
#define PID_FF_DEAD_RUN_LEFT     200.0f   /* 左轮运行死区，PWM */
#define PID_FF_DEAD_RUN_RIGHT    247.0f   /* 右轮运行死区，PWM */
#define PID_FF_GAIN_LEFT         10.98f   /* 左轮速度前馈斜率，PWM/rpm */
#define PID_FF_GAIN_RIGHT        10.93f   /* 右轮速度前馈斜率，PWM/rpm */
#define PID_FF_DEAD_RUN_AVG      (0.5f * (PID_FF_DEAD_RUN_LEFT + PID_FF_DEAD_RUN_RIGHT))
#define PID_FF_GAIN_AVG          (0.5f * (PID_FF_GAIN_LEFT + PID_FF_GAIN_RIGHT))
#define PID_FF_KA                0.0f     /* 加速度前馈，默认 0 */

/* 速度环 PI(+D) 控制器对象 */
typedef struct
{
    /* ---------- 增益与限幅 ---------- */
    float kp;               /* 比例增益，PWM/rpm */
    float ki;               /* 积分增益，5 ms 离散约定 */
    float kd;               /* 微分增益，5 ms 离散约定 */
    float output_limit;     /* 输出绝对值上限，PWM */

    /* ---------- 动态状态 ---------- */
    float integral;         /* 已累积积分输出，PWM，受 integral_limit 约束 */
    float last_measure;     /* 上一拍实测转速，rpm */
    float last_output;      /* 上一拍限幅输出，PWM */

    /* ---------- 配置 ---------- */
    float beta;             /* 比例项目标权重，[0, 1] */
    float derivative_tau_s; /* 微分测量低通时间常数，秒 */
    float integral_limit;   /* 积分幅值上限，PWM */
    float ks;               /* 运行静摩擦/死区前馈，PWM */
    float kv;               /* 速度前馈斜率，PWM/rpm */
    float ka;               /* 加速度前馈，PWM/(rpm/s) */

    /* ---------- 调试字段 ---------- */
    float derivative;       /* 滤波后的测量变化率，rpm/s */
    float p_term;           /* 本拍比例项，PWM */
    float d_term;           /* 本拍微分项，PWM */
    float ff_term;          /* 本拍前馈项，PWM */
    float delta;            /* 本拍相对上一拍的输出变化量，PWM */

    /* ---------- 状态标志 ---------- */
    uint8_t started;        /* 1=已有上一拍测量值 */
    uint8_t fault;          /* 1=数值异常锁存故障，update 返回 0 */
    uint8_t saturated;      /* 1=本拍输出触及限幅 */
} Car_PidInc_Struct;

/**
 * @brief 清空对象并初始化增益与输出上限。
 * @return 1 成功；0 参数非法（对象清零并置 fault=1）。
 */
uint8_t Car_PidInc_init(Car_PidInc_Struct *p, float kp, float ki, float kd, float limit);

/**
 * @brief 配置目标权重、微分低通、积分上限比例与线性前馈（Ks/Kv/Ka）。
 * @return 1 成功并复位动态状态；0 拒绝并保留原配置。
 */
uint8_t Car_PidInc_configure(Car_PidInc_Struct *p, float beta, float derivative_tau_s, float integral_fraction, float ks, float kv, float ka);

/**
 * @brief 保留配置，清空积分、微分历史、上一拍输出与故障标志。
 */
void Car_PidInc_reset(Car_PidInc_Struct *p);

/**
 * @brief 用实测周期 dt_s 执行一次速度环计算，返回 [-output_limit, +output_limit]。
 */
float Car_PidInc_update_dt(Car_PidInc_Struct *p, float target, float measure, float target_acceleration, float dt_s);

/**
 * @brief 固定 5 ms、加速度前馈为 0 的便捷入口。
 */
float Car_PidInc_update(Car_PidInc_Struct *p, float target, float measure);

#endif /* PID_MODULE_H */
