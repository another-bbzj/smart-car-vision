#ifndef TASK_FSM_H
#define TASK_FSM_H

/*
 * ============================================================================
 * 文件名称：Task_Fsm.h
 * ============================================================================
 * 模块功能：整车控制核心。三层结构：
 *
 *   第一层 整车状态机  Car_Init / Car_LocalStop / Car_Fault / Car_StartRace
 *           STOP（可改 PID、可发车）-> RUN（接受目标）。
 *           默认 CAR_FAULT_STOP_ENABLE=0：故障只按码记录，不停车、不锁存；
 *           =1 时保留传统 FAULT（锁存第一个故障，必须先 STOP 清除再 ARM）。
 *
 *   第二层 运动目标
 *           - 巡线/台架解耦模式：Car_RaceDirect / Car_BenchDirect
 *             平均速度环 PI（pid_avg）直出 pwm_base，叠加陀螺角速度环直出
 *             差速 turn_pwm（左减右加），转向优先防饱和、前进防内轮倒转；
 *           - 蓝牙手动/开环模式：Car_SetPid / Car_SetOpenLoop / Car_RaceWheels
 *             左右轮独立速度环（pid_speed[0..1]）或开环 PWM 测试。
 *
 *   第三层 控制节拍    Car_Tick / Car_TickDt
 *           2 拍（10 ms）轻量化测速窗 + 8 ms 一阶低通（已删除 40 ms 大窗与
 *           双重野值守卫，显著降低反馈延迟），统一执行超速/堵转/方向/时序保护。
 * ============================================================================
 */

#include <stdint.h>

#include "Board_Config.h"
#include "Pid.h"
#include "Drv_Encoder.h"

/* ---------------------------------------------------------------------------
 * 轻量化测速滑动窗口与一阶低通
 * 说明：ENCODER_CPR=440，高 RPM 下脉冲充足；缩为 2 拍（10 ms）窗口 + 8 ms
 *       低通，测速群延迟从 35 ms 降至 ~13 ms，同时已删除双重野值守卫。
 * ------------------------------------------------------------------------- */
#define TASK_WINDOW_TICKS        2U       /* 测速窗口拍数：2 × 5 ms = 10 ms */
#if TASK_WINDOW_TICKS < 1U || TASK_WINDOW_TICKS > 32U
#error TASK_WINDOW_TICKS must be 1..32
#endif

#define TASK_SPEED_FILTER_TAU_S  0.008f   /* 实测转速一阶低通时间常数，秒（8 ms） */

/* ---------------------------------------------------------------------------
 * 执行器保护阈值
 * ------------------------------------------------------------------------- */
#define TASK_STALL_PWM            1500.0f /* 堵转判定中的 PWM 门槛 */
#define TASK_STALL_TIMEOUT_MS     1500U   /* 堵转超时，毫秒 */
#define TASK_DIRECTION_TIMEOUT_MS 1000U   /* 方向异常超时，毫秒 */
#define TASK_MIN_CONTROL_US       1000U   /* 允许的最短控制周期，微秒 */
#define TASK_MAX_CONTROL_US       15000U  /* 允许的最长控制周期，微秒 */

/* ---------------------------------------------------------------------------
 * 急弯解耦差速混控（允许主动内轮反刹）
 * 说明：
 *   - 轻度越零死区（300 PWM）：内轮先钳 0，防方向脚高频切换触发 5 ms 换向死区；
 *   - 超过死区的大差速：允许内轮主动反刹（上限 4500 PWM），显著收紧低速急弯半径。
 * ------------------------------------------------------------------------- */
#define TASK_TURN_PWM_LIMIT         BOARD_PWM_LIMIT         /* 差速半幅放开至满量程 10000（不限 PWM） */
#define TASK_INNER_REV_DEADBAND_PWM 300.0f  /* 内轮越零反刹死区，防方向引脚高频翻转 */
#define TASK_INNER_REV_MAX_PWM      4500.0f /* 急弯内轮最大主动反刹 PWM（45% 占空比） */
#define TASK_INNER_REV_MAX_RPM      260.0f  /* 低速急弯允许较强反刹 */
#define TASK_BRAKE_INNER_FLOOR_PWM  (-1800.0f) /* 高速入弯时限制内轮电制动 */
#define TASK_BRAKE_MIX_THRESH_PWM   2200.0f    /* 主动制动区保留外轮转向力矩 */

/* 平均速度环积分限幅：满量程 30% = 3000 PWM（原 100% = 10000）。
 * 前馈在 800rpm 已提供约 9000 PWM，积分负责补地面负载与电池压降残差；
 * 外轮削顶时按可用 base 预算动态抗饱和，同时在欠速带载区保护负载积分不被空载前馈清零。 */
#define TASK_AVG_PID_INTEGRAL_FRACTION  0.30f
#define TASK_AVG_PID_INTEGRAL_LIMIT_PWM 3000.0f
#define TASK_AVG_PID_LOAD_RESERVE_PWM   1800.0f /* 启用前馈且欠速时的带载/压降积分保底上限 */

/* 快速加速动态响应：目标加速度惯量前馈 + 中高速欠速瞬态弹射补偿 */
#define TASK_AVG_PID_FF_KA              1.25f   /* 平均速度环目标加速度前馈，PWM/(rpm/s) */
#define TASK_AVG_PID_ACCEL_TAU_S        0.015f  /* 目标加速度低通时间常数，秒 */
#define TASK_AVG_PID_ACCEL_LIMIT_RPM_S  2600.0f /* 目标加速度前馈输入限幅，rpm/s */
#define TASK_SPEED_SURGE_MIN_REF_RPM    320.0f  /* 启用欠速瞬态弹射推力的目标转速门槛，rpm */
#define TASK_SPEED_SURGE_ERR_START_RPM  55.0f   /* 触发瞬态弹射推力的欠速误差死区，rpm */
#define TASK_SPEED_SURGE_GAIN_PWM_RPM   12.5f   /* 欠速弹射推力增益，PWM/rpm */
#define TASK_SPEED_SURGE_MAX_PWM        2600.0f /* 欠速弹射推力幅值上限，PWM */

/* 整车状态，枚举值同时用于遥测，顺序不可改。 */
enum
{
    CAR_STOP,   /* 0：停车，允许修改 PID 参数 */
    CAR_RUN,    /* 1：运行，接受转速与开环命令 */
    CAR_FAULT   /* 2：故障，输出已清零，需 STOP 清除 */
};

/* 目标来源，决定“谁在写目标”。 */
enum
{
    CAR_MOTION_IDLE = 0,  /* 无目标来源：手动停车后 */
    CAR_MOTION_BT,        /* 蓝牙命令 3 手动调速 / 台架 */
    CAR_MOTION_RACE       /* 巡线状态机自动发车 */
};

/* 故障码，枚举值同时用于遥测，顺序不可改。 */
enum
{
    CAR_NO_FAULT,         /* 0：无故障 */
    CAR_LINK_FAULT,       /* 1：运行通信超时 */
    CAR_STALL_FAULT,      /* 2：堵转 */
    CAR_DIRECTION_FAULT,  /* 3：转向异常 */
    CAR_RX_FAULT,         /* 4：蓝牙接收异常 */
    CAR_TIMING_FAULT,     /* 5：控制周期异常 */
    CAR_CONTROLLER_FAULT, /* 6：控制器配置或数值异常 */
    CAR_RACE_FAULT,       /* 7：比赛观测失效或动作越界 */
    CAR_OVERSPEED_FAULT   /* 8：测得转速持续过高 */
};

/* 故障记录：每个故障码独立累计；持续条件只在边沿计一次，清除后再次出现会再加一次。 */
#define CAR_FAULT_CODES       9U   /* 故障码 0..8 的记录槽数 */
#define CAR_FAULT_HOLD_TICKS  40U  /* 同一条件持续时不重复计次的保持拍数（200 ms） */

typedef struct
{
    uint16_t count;      /* 分离的故障段数，饱和到 0xFFFF */
    uint32_t first_ms;   /* 第一次发生的控制运行时间，毫秒 */
    uint32_t last_ms;    /* 最近一次观察到该故障的时间，毫秒 */
} CarFaultRecord;

/* 整车控制对象：目标、实测、速度环 PID、解耦差速状态、保护计时与蓝牙解析上下文。 */
typedef struct
{
    /* ---------- 速度控制状态 ---------- */
    Car_PidInc_Struct pid_speed[2]; /* 手动双轮速度环 PI，下标 0 左、1 右 */
    Car_PidInc_Struct pid_avg;      /* 巡线/台架平均速度环 PI（与 pid_speed 增益同步） */
    Car_PidInc_Struct pid_orbit[2]; /* 盲盒低速环：左右轮各自积分，不写巡线参数槽 */
    float position[2];              /* 累计位置，输出轴圈数（rev），仅 A6 遥测用 */
    float target[2];                /* 左右轮目标转速，rpm */
    float reference[2];             /* 左右轮参考转速，rpm */
    float speed[2];                 /* 滤波后的实测转速，rpm */
    float output[2];                /* 带符号 PWM 输出（正负表示方向） */

    /* ---------- 巡线/台架解耦模式（平均速度 PI + 陀螺差速直出 PWM） ---------- */
    uint8_t direct_mix;             /* 1=本拍采用平均速度 PI + 陀螺差速 PWM 解耦输出 */
    uint8_t orbit_wheels;           /* 1=本拍双轮闭环采用 pid_orbit */
    uint8_t avg_ref_init;           /* 1=已有上一拍平均速度目标，用于计算平滑目标加速度前馈 */
    float target_avg_rpm;           /* 平均速度环目标转速，rpm */
    float prev_avg_ref;             /* 上一拍故障缩放后的平均速度目标，rpm */
    float avg_ref_accel;            /* 一阶低通后的目标角加速度，rpm/s */
    float turn_pwm;                 /* 陀螺角速度环直出差速 PWM（左减右加） */
    float pwm_base;                 /* 平均速度 PI 输出（解耦混合前的纵向分量，遥测用） */
    float diff_out_gain;            /* 转弯外轮增速差速系数（默认 1.00，范围 0.00..2.00） */
    float diff_in_gain;             /* 转弯内轮减速差速系数（默认 1.00，范围 0.00..2.00） */

    /* 开环 PWM 测试（蓝牙命令 6，自动调参用）：绕过速度环直接给输出。 */
    uint8_t open_loop[2];           /* 1 表示该轮处于开环测试 */
    float open_loop_pwm[2];         /* 最近一次开环 PWM 命令，带符号 */
    uint32_t open_loop_us[2];       /* 距最近一次开环命令的时间，微秒 */

    /* 测速滑动窗口：2 拍环形缓冲。 */
    int32_t speed_counts[2][TASK_WINDOW_TICKS]; /* 每拍有符号计数增量 */
    uint32_t speed_dt_us[2][TASK_WINDOW_TICKS]; /* 与计数对应的实测周期 */
    uint8_t speed_index[2];                     /* 环形缓冲写指针 */
    uint8_t speed_fill[2];                      /* 已填入的有效拍数 */

    /* ---------- 计时与保护，单位均为微秒 ---------- */
    uint32_t link_us;               /* 运行通信看门狗计时 */
    uint32_t stall_us[2];           /* 左右轮堵转计时 */
    uint32_t direction_us[2];       /* 左右轮方向异常计时 */
    uint32_t overspeed_us[2];       /* 左右轮超速计时 */
    uint32_t frame_us;              /* 蓝牙帧字节间隔计时 */

    /* 转速绝对值的慢速滤波结果，用于识别换向时是否仍在减速。 */
    float slow_speed[2];

    uint32_t frames;                /* 进入命令执行阶段的帧数 */

    /* ---------- 状态与协议字段 ---------- */
    uint8_t state;                  /* 整车状态：CAR_STOP/CAR_RUN/CAR_FAULT */
    uint8_t motion;                 /* 目标来源：CAR_MOTION_* */
    uint8_t fault;                  /* 最近一次故障码：CAR_*_FAULT */
    uint32_t timing_fault_us;       /* 首次触发故障 5 的实测控制周期 */
    uint8_t result;                 /* 最近一条命令或帧的处理结果 */
    uint8_t web_auto_launch;        /* 1=网页请求自动发车，复用菜单同一套发车判定 */

    /* ---------- 陀螺角速度环增益与数据流（蓝牙命令 9） ---------- */
    float yaw_kp, yaw_ki;           /* 角速度环增益（菜单/命令 9 标度：1.0 = 100 PWM/(rad/s)） */
    uint8_t yaw_enable;             /* 1=启用陀螺角速度反馈，0=仅用运动学前馈 */
    uint8_t yaw_configured;         /* 1=命令 9 或菜单已写入，发车时覆盖编译默认 */
    uint8_t yaw_tune_stream;        /* 1=A8 调参数据流取代 A5/A6/A7 */
    uint16_t yaw_stream_lease_ms;   /* 数据流租约，Platform 每拍递减 */

    /* ---------- 角速度台架（命令 9 子命令 2） ---------- */
    uint8_t bench_enable;           /* 1=台架模式生效 */
    uint16_t bench_speed_rpm;       /* 台架目标线速度，rpm */
    int16_t bench_curvature_milli;  /* 台架曲率，0.001/m，±15000 */
    uint16_t bench_lease_ms;        /* 台架租约，Platform 每拍递减 */

    /* ---------- 故障记录（记录模式下不停车） ---------- */
    CarFaultRecord fault_log[CAR_FAULT_CODES];
    uint8_t fault_hold[CAR_FAULT_CODES];
    uint32_t fault_derate_us;
    uint32_t uptime_ms;

    /* 蓝牙解析上下文（由 Proto_Bluetooth.c 维护）。 */
    uint8_t parse_state;
    uint8_t cmd;
    uint8_t length;
    uint8_t index;
    uint8_t crc;
    uint8_t data[7];

    /* 蓝牙手机文本终端与遥测模式（由 Proto_Bluetooth.c 与 Platform_Main.c 维护）。 */
    uint8_t bt_telem_mode;
    uint8_t bt_text_event;
    uint8_t bt_stop_req;
    uint8_t bt_start_req;
    uint8_t bt_start_reason;
    uint8_t text_len;
    uint32_t text_us;
    char text_buf[16];

    /* 蓝牙参数写入/读取/保存队列（CMD 11/12/13，Platform_Main 处理）。 */
    uint8_t param_write_pending;    /* 1=有待处理的参数写入 */
    uint8_t param_write_index;      /* 待写入参数索引 */
    int32_t param_write_value;      /* 待写入参数值（大端解码后的 int32） */
    uint8_t param_read_next;        /* 下一个要回送的参数索引，>=param_read_end 表示空闲 */
    uint8_t param_read_end;         /* 回送终止索引（不含），next==end 时队列为空 */
    uint8_t param_save_pending;     /* 1=有待处理的 Flash 保存请求 */
} Car_Core;

void Car_Init(Car_Core *c);
int Car_StartRace(Car_Core *c);
uint8_t Car_SetPid(Car_Core *c, unsigned wheel, float kp, float ki, float kd);
void Car_ApplySpeedPidLive(Car_Core *c, float kp, float ki, float kd);
uint8_t Car_SetYaw(Car_Core *c, uint8_t enable, float kp, float ki);
void Car_SetYawStream(Car_Core *c, uint8_t on);
uint8_t Car_SetBench(Car_Core *c, uint8_t enable, uint16_t speed_rpm, int16_t curvature_milli);
void Car_BenchWheels(Car_Core *c, const float rpm[2]);
void Car_BenchDirect(Car_Core *c, float avg_rpm, float turn_pwm, const float ref_rpm[2]);
uint8_t Car_SetOpenLoop(Car_Core *c, unsigned wheel, float pwm);
void Car_LocalStop(Car_Core *c);
void Car_RaceWheels(Car_Core *c, const float rpm[2]);
void Car_RaceOrbitWheels(Car_Core *c, const float rpm[2], const uint16_t gains_x100[3]);
void Car_RaceDirect(Car_Core *c, float avg_rpm, float turn_pwm, const float ref_rpm[2]);
void Car_SetDiffGains(Car_Core *c, float out_gain, float in_gain);
void Car_Tick(Car_Core *c, int32_t left_count, int32_t right_count);
void Car_TickDt(Car_Core *c, int32_t left_count, int32_t right_count, uint32_t dt_us);
void Car_Fault(Car_Core *c, uint8_t fault);
void Car_ClearFaultLog(Car_Core *c);
void Car_ClearMotion(Car_Core *c);
void Car_OpenLoopClear(Car_Core *c);

/* 蓝牙协议头在结构体定义之后引入：它需要 Car_Core 完整类型。 */
#include "Proto_Bluetooth.h"

#endif
