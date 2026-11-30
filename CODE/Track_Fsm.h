#ifndef TRACK_FSM_H
#define TRACK_FSM_H

/*
 * ============================================================================
 * 文件名称：Track_Fsm.h
 * ============================================================================
 * 模块功能：巡线状态机（赛段切换 + 曲率跟随）的接口与赛场几何参数。
 *
 *   输入：视觉道路观测（曲率、元素、距离）、左右轮里程、陀螺角速度、时间；
 *   输出：左右轮目标转速（rpm），交给 Task_Fsm 的 Car_RaceWheels()。
 *
 *   运行视角
 *     菜单按 OK 发车 -> Track_StartWithRpm() 清零里程/航向并写入菜单转速
 *     -> 每 5 ms Track_Step() -> 跑满 TRACK_FINISH_M 后进入
 *     TRACK_SEGMENT_FINISHED，任务层停车并调用数独求解。
 * ============================================================================
 */

#include <stdint.h>

#include "Proto_Vision.h"

/* ---------------------------------------------------------------------------
 * 赛场几何（必须实车标定，单位：米）
 * 功能：轮径、轮距、单圈长度、绕障侧与偏移、终点里程。
 * 取值：轮径 0.0325（65 mm 直径，按载荷形变复核）；轮距 0.173
 *       （外 200 mm + 内 146 mm 取中）；单圈 55.061；绕障左 +1、偏移 0.18；
 *       终点 = 2 圈。
 * 注意：这些值直接决定速度换算与绕障轨迹，改之前必须实测。
 * ------------------------------------------------------------------------- */
#define TRACK_RADIUS_M           0.0325f  /* 驱动轮半径，米 */
#define TRACK_WIDTH_M            0.173f   /* 左右轮中心距（轮距），米 */
#define TRACK_LAP_M              55.061f  /* 单圈赛道长度，米 */
#define TRACK_GAP_ENTRY_M        0.0f     /* 断路入口里程；0=完全由视觉判定 */
#define TRACK_FINISH_M           (2.0f * TRACK_LAP_M) /* 终点里程：两圈 */
#define TRACK_BYPASS_SIDE        1.0f     /* 绕障方向：+1 左、-1 右 */
#define TRACK_BYPASS_OFFSET_M    0.18f    /* 绕障横向偏移，米 */
#define TRACK_YELLOW_CONFIRM_FRAMES 3U    /* 黄灯连续确认帧数，防单帧误检 */

/* ---------------------------------------------------------------------------
 * 比赛转速（与原作者菜单保持一致）
 * 功能：把“菜单里设定的巡航转速”换算成底盘线速度，并作为速度规划上限。
 * 取值：默认 300 rpm（约 1.02 m/s）；范围 20..900 rpm；单按 ±5、长按 ±20。
 * 注意：Track_Start() 内部仍按 0.55 m/s 初始化，便于单元测试复现旧行为；
 *       比赛发车走 Track_StartWithRpm()，使用菜单设定值。
 * ------------------------------------------------------------------------- */
#define TRACK_DEFAULT_RPM        300U     /* 默认巡航转速，rpm */
#define TRACK_MIN_RPM            20U      /* 菜单可设最低转速，rpm */
#define TRACK_MAX_RPM            900U     /* 菜单可设最高转速，rpm（与 90% 限幅一致） */
#define TRACK_RPM_STEP_FINE      5U       /* 单按 UP/DOWN 的步进，rpm */
#define TRACK_RPM_STEP_COARSE    20U      /* 长按连发的步进，rpm */
#define TRACK_RPM_TO_MPS(rpm)    ((float)(rpm) * (6.2831853f * TRACK_RADIUS_M / 60.0f))
#define TRACK_MPS_TO_RPM(mps)    ((float)(mps) * (60.0f / (6.2831853f * TRACK_RADIUS_M)))

/* ---------------------------------------------------------------------------
 * 视觉丢失策略
 * 功能：没有新帧或曲率无效时不再判故障，沿用最后一次接受的曲率继续行驶。
 * 取值：当前全速模式不再用 TRACK_HOLD_SPEED_MPS 降速，该宏保留作旧测试/
 *       以后恢复用；TRACK_VISION_LOST_STOP_MS=0 表示不因丢线停车，
 *       改成非 0 后在 TRACK 段连续丢失该毫秒数即判赛段故障（断路赛段豁免）。
 * ------------------------------------------------------------------------- */
#define TRACK_HOLD_SPEED_MPS     0.18f    /* 保留的旧“丢线保持速度”，当前不参与规划 */
#define TRACK_VISION_LOST_STOP_MS 0U      /* 0=不因丢线停车；非 0=丢失超时判故障 */

/* ---------------------------------------------------------------------------
 * 速度平滑（默认关闭）
 * 功能：自动模式下视觉每帧速度可能跳变，需要时给每拍速度指令加斜率限制。
 * 取值：0 表示关闭（直接跟随曲率规划）；>0 为每拍允许的最大变化，单位 rpm。
 * 注意：这是可选的补偿手段，主流程不依赖它。
 * ------------------------------------------------------------------------- */
#define TRACK_FRAME_SLEW_RPM     5.0f     /* 0=关闭速度斜率限制；>0=每拍最大变化 rpm */

/* ---------------------------------------------------------------------------
 * 曲率滤波与转向限幅（C1）
 * 功能：纯跟踪曲率先硬限幅，再按变化率整形，最后按弯道档位做一阶低通。
 *       曲率硬限幅和总角速度限幅在菜单“曲率滤波”页可调，随参数写入 Flash。
 * 取值：直道 τ=80 ms、中弯 40 ms、急弯 20 ms；档位阈值 κ1=0.50 /m、
 *       κ2=1.50 /m；变化率 30.000 /m/s；硬限幅 15 /m；总角速度限幅 8 rad/s。
 *       迟滞：普通 0.05 /m，单边补线估计时 2×（0.10 /m）。
 * 注意：这些默认值同时写进菜单页与 Flash 记录 v3，改默认必须三处同步。
 * ------------------------------------------------------------------------- */
#define TRACK_CURVE_TAU_STRAIGHT_MS   80U      /* 直道一阶低通时间常数，ms */
#define TRACK_CURVE_TAU_MEDIUM_MS     40U      /* 中弯时间常数，ms */
#define TRACK_CURVE_TAU_SHARP_MS      20U      /* 急弯时间常数，ms */
#define TRACK_CURVE_KAPPA1_MILLI      500U     /* 中弯阈值 κ1，0.001/m */
#define TRACK_CURVE_KAPPA2_MILLI      1500U    /* 急弯阈值 κ2，0.001/m */
#define TRACK_CURVE_RATE_MILLI        30000U   /* 变化率上限，0.001/(m·s) */

/* 曲率硬限幅：菜单可调 1.0..25.0 /m，默认 15.0 /m。 */
#define TRACK_CURVE_LIMIT_MIN_MILLI   1000U    /* 下限 1.0 /m */
#define TRACK_CURVE_LIMIT_MAX_MILLI   25000U   /* 上限 25.0 /m */
#define TRACK_CURVE_LIMIT_MILLI       15000U   /* 默认 15.0 /m */
#define TRACK_CURVE_LIMIT_INV_M       ((float)TRACK_CURVE_LIMIT_MILLI * 0.001f)
#define TRACK_CURVE_HYST_INV_M        0.05f     /* 档位迟滞，1/m */
#define TRACK_CURVE_HYST_EST_INV_M    0.10f     /* 单边补线时 2× 迟滞，1/m */

/* ---------------------------------------------------------------------------
 * 陀螺偏航率内环（C5）
 * 功能：ω_cmd = ω_ref + Kp·e + Ki·∫e，修正轮速差，不改平均速度。
 * 取值：IMC 初值按 K≈1、τ≈30 ms、延迟 L≈5 ms、λ=40 ms 估算：
 *       Kp = τ/(K(λ+L)) ≈ 0.67，Ti = τ = 30 ms，Ki = Kp/Ti ≈ 22。
 * 注意：这些只是台架初值，必须按提示词 C5 的 11 步实车整定后回写。
 *       低速旁路阈值 0.2 m/s；修正量与总指令都做限幅并抗积分饱和。
 * ------------------------------------------------------------------------- */
#define TRACK_YAW_KP                  0.7f     /* 偏航率环比例增益 */
#define TRACK_YAW_KI                  22.0f    /* 偏航率环积分增益，1/s */
#define TRACK_YAW_MIN_SPEED_MPS       0.2f     /* 低于该速度旁路，避免陀螺噪声放大 */
#define TRACK_YAW_CORRECTION_LIMIT    3.0f     /* PI 修正量限幅，rad/s */

/* 总角速度限幅：菜单可调 1.0..25.0 rad/s，默认 8.0 rad/s。
 * 关掉偏航率环时仍然生效，是“视觉曲率 -> 差速”的最后一道限幅。 */
#define TRACK_OMEGA_LIMIT_MIN_MILLI   1000U    /* 下限 1.0 rad/s */
#define TRACK_OMEGA_LIMIT_MAX_MILLI   25000U   /* 上限 25.0 rad/s */
#define TRACK_YAW_COMMAND_LIMIT_MILLI 8000U    /* 默认 8.0 rad/s */
#define TRACK_YAW_COMMAND_LIMIT       ((float)TRACK_YAW_COMMAND_LIMIT_MILLI * 0.001f)

/* ---------------------------------------------------------------------------
 * 曲率失效兜底
 * 功能：视觉判无效后，避免无限保持最后一个大曲率。
 * 取值：连续 200 ms 没有实测有效曲率后，κ 目标按 20 /(m·s) 向 0 衰减，
 *       同时速度乘 0.90。只在正常巡线段生效；GAP/BYPASS 有自己的航向控制。
 * ------------------------------------------------------------------------- */
#define TRACK_CURVE_LOST_DECAY_MS       200U    /* 连续丢失多久后开始衰减，ms */
#define TRACK_CURVE_LOST_DECAY_INV_M_S  20.0f   /* 衰减速率，1/(m·s) */
#define TRACK_CURVE_LOST_SPEED_FACTOR   0.90f   /* 失效后速度系数 */

/* 转向参数：菜单编辑、Flash 记录 v3、发车时拷进 TrackState。 */
typedef struct {
    uint16_t tau_straight_ms;  /* 直道 τ，ms */
    uint16_t tau_medium_ms;    /* 中弯 τ，ms */
    uint16_t tau_sharp_ms;     /* 急弯 τ，ms */
    uint16_t kappa1_milli;     /* 中弯阈值，0.001/m */
    uint16_t kappa2_milli;     /* 急弯阈值，0.001/m */
    uint16_t rate_milli;       /* 变化率，0.001/(m·s) */
    uint16_t curve_limit_milli; /* 曲率硬限幅，0.001/m */
    uint16_t omega_limit_milli; /* 总角速度限幅，0.001 rad/s */
} TrackCurveParams;

/* 赛段枚举，顺序参与菜单显示与遥测，不可随意改。 */
typedef enum {
    TRACK_SEGMENT_TRACK,     /* 0：正常巡线 */
    TRACK_SEGMENT_GAP,       /* 1：断路盲走 */
    TRACK_SEGMENT_BYPASS,    /* 2：绕障 */
    TRACK_SEGMENT_RED,       /* 3：红灯停车 */
    TRACK_SEGMENT_FINISHED,  /* 4：完赛 */
    TRACK_SEGMENT_FAULT      /* 5：赛段故障 */
} TrackPhase;

/* 赛段故障原因，顺序与菜单“故障 7”显示一致。 */
typedef enum {
    TRACK_FAULT_NONE = 0,       /* 无赛段故障 */
    TRACK_FAULT_PERIOD,         /* 控制周期异常 */
    TRACK_FAULT_VISION,         /* 视觉丢失超时 */
    TRACK_FAULT_GAP,            /* 断路超限 */
    TRACK_FAULT_BYPASS,         /* 绕障超限 */
    TRACK_FAULT_RED             /* 红障超时 */
} TrackFaultReason;

/* 巡线状态：里程/航向积分、赛段入口快照与视觉保持量。 */
typedef struct {
    TrackPhase phase;           /* 当前赛段 */
    TrackFaultReason fault_reason; /* 进入 FAULT 的原因，供菜单显示 */
    float distance, yaw;        /* 累计里程（米）与航向（弧度） */
    float entry, entry_yaw;     /* 进入当前赛段时的里程与航向 */
    float offset, obstacle_m, goal_m; /* 绕障：横向偏移、障碍距离、剩余目标里程 */
    float last_gap, last_action;      /* 上次断路/绕障动作的里程，用于去重 */
    float straight_m;           /* 连续直线里程，用于确认断路入口 */
    float last_curve;           /* 最后一次接受的曲率，1/m（允许单边估计） */
    float last_measured_curve;  /* 最后一次实测曲率，1/m（不含单边估计） */
    float target_rpm;           /* 菜单设定的巡航转速，rpm；<=0 时回退到 0.55 m/s */
    uint32_t entered_ms, still_ms, last_road_ms; /* 赛段进入/静止/最近有效路况时间 */
    uint32_t last_yellow_ms;    /* 最近一次黄灯确认帧的时间，毫秒 */
    uint16_t last_sequence;     /* 视觉帧序号，用于识别“新帧” */
    uint8_t lap, clear_frames, held_element, have_sequence, timing_stop; /* 圈数/断路确认/元素去重/序号/停车计时 */
    uint8_t yellow_frames;      /* 连续黄灯确认帧数，达到阈值才进绕障 */
    uint8_t degraded, have_curve, have_step_time; /* 丢线降速标志 / 是否已有曲率 / 是否已记录首拍时间 */

    /* 曲率滤波与偏航率环（C1/C4/C5）。 */
    TrackCurveParams curve;     /* 本次发车使用的滤波参数，来源：菜单 */
    uint8_t curve_enable;       /* 1=启用曲率滤波，0=直接使用限幅后的曲率 */
    float curve_pp;             /* 视觉纯跟踪曲率原值，1/m */
    float curve_target;         /* 硬限幅后的目标 κ_target，1/m */
    float curve_shaped;         /* 变化率限幅后的斜坡目标 κ_shaped，1/m */
    float curve_cmd;            /* 一阶低通后的转向指令 κ_cmd，1/m */
    float curve_track;          /* 最近有效的赛道局部曲率 κ_track，1/m */
    float speed_cmd;            /* 本拍规划线速度 v，m/s（遥测用） */
    float omega_ref;            /* 偏航率环给定 ω_ref，rad/s */
    float omega_gyro;           /* 本拍陀螺偏航率，rad/s */
    float omega_cmd;            /* 偏航率环输出 ω_cmd，rad/s */
    float yaw_integral;         /* 偏航率环积分项，rad/s */
    float yaw_kp, yaw_ki;       /* 偏航率环 PI 增益（命令 9 可覆盖默认值） */
    uint8_t yaw_enable;         /* 1=启用偏航率环，0=旁路 ω_cmd=ω_ref */
    uint8_t curve_primed;       /* 1=滤波器已用首帧直通初始化 */
    uint8_t curve_estimated;    /* 1=当前 last_curve 来自单边补线估计 */
    uint8_t track_curve_valid;  /* 1=最新帧 bit5 置位，curve_track 可用 */
    uint8_t curve_gear;         /* 档位：0=直道，1=中弯，2=急弯 */
} TrackState;

/* 巡线输出：左右轮目标转速（rpm）。 */
typedef struct { float rpm[2]; } TrackDrive;

/*
 * 函数名称：Track_Start
 * 函数功能：发车时清空巡线状态：里程、航向、赛段和视觉保持全部复位。
 * 参数说明：r —— 巡线状态对象。
 * 返回参数：无。
 * 备注信息：默认巡航速度按 0.55 m/s 初始化，与改动前的速度规划一致；
 *           比赛发车使用 Track_StartWithRpm() 覆盖为菜单设定值。
 */
void Track_Start(TrackState *r);

/*
 * 函数名称：Track_StartWithRpm
 * 函数功能：按菜单设定转速发车。
 * 参数说明：r          —— 巡线状态对象；
 *           target_rpm —— 巡航转速，超出 TRACK_MIN_RPM..TRACK_MAX_RPM 会被夹住。
 * 返回参数：无。
 */
void Track_StartWithRpm(TrackState *r, float target_rpm);

/*
 * 函数名称：Track_CurveDefaults
 * 函数功能：把曲率滤波参数写成 Track_Fsm.h 里的默认值。
 * 参数说明：p —— 参数对象，可为 NULL（直接返回）。
 * 返回参数：无。
 * 备注信息：菜单、Flash 解码回退和 Track_Start 共用同一份默认值，
 *           避免三处各写一套数字后逐渐漂移。声明为 static inline：
 *           菜单与存储测试不链接 Track_Fsm.c 也能用，不增加构建依赖。
 */
static inline void Track_CurveDefaults(TrackCurveParams *p)
{
    if (!p) return;
    p->tau_straight_ms = TRACK_CURVE_TAU_STRAIGHT_MS;
    p->tau_medium_ms = TRACK_CURVE_TAU_MEDIUM_MS;
    p->tau_sharp_ms = TRACK_CURVE_TAU_SHARP_MS;
    p->kappa1_milli = TRACK_CURVE_KAPPA1_MILLI;
    p->kappa2_milli = TRACK_CURVE_KAPPA2_MILLI;
    p->rate_milli = TRACK_CURVE_RATE_MILLI;
    p->curve_limit_milli = TRACK_CURVE_LIMIT_MILLI;
    p->omega_limit_milli = TRACK_YAW_COMMAND_LIMIT_MILLI;
}

/*
 * 函数名称：Track_SetCurveParams
 * 函数功能：发车时把菜单里的曲率滤波与转向限幅参数拷进巡线状态。
 * 参数说明：r —— 巡线状态；p —— 参数，可为 NULL（保持当前值）。
 * 返回参数：无。
 * 备注信息：参数非法（τ=0、κ2<=κ1、限幅越界）时整组回退默认值，
 *           避免除零、档位失效和错误的转向上限。
 *           必须在 Track_Start/Track_StartWithRpm 之后调用：发车会 memset 状态。
 */
void Track_SetCurveParams(TrackState *r, const TrackCurveParams *p);

/*
 * 函数名称：Track_SetCurveEnable
 * 函数功能：发车前写入曲率滤波开关。
 * 参数说明：r —— 巡线状态；enable —— 1=启用滤波，0=旁路。
 * 返回参数：无。
 * 备注信息：关闭时直接使用限幅后的 last_curve（仍保留菜单里的曲率硬限幅），
 *           变化率和低通都不生效；重新开启时从当前曲率继续平滑。
 */
void Track_SetCurveEnable(TrackState *r, uint8_t enable);

/*
 * 函数名称：Track_ClampRpm
 * 函数功能：把转速限制到比赛允许范围，并把剩余 90% 限幅交给 drive()。
 * 参数说明：target_rpm —— 待限制的转速，允许 NaN（回退到默认值）。
 * 返回参数：夹紧后的转速，单位 rpm。
 */
float Track_ClampRpm(float target_rpm);

/*
 * 函数名称：Track_Step
 * 函数功能：推进一拍巡线：积分里程/航向、判定赛段、规划速度与转向。
 * 参数说明：r        —— 巡线状态；
 *           o        —— 最新道路观测，可为 NULL（无新帧）；
 *           left_m   —— 左轮本拍前进距离，米；
 *           right_m  —— 右轮本拍前进距离，米；
 *           dt       —— 本拍周期，秒；
 *           gyro     —— 陀螺 Z 轴角速度，rad/s；
 *           gyro_ok  —— 陀螺数据是否有效；
 *           stationary —— 整车是否静止（红灯停车判定用）；
 *           now_ms   —— 当前毫秒时间。
 * 返回参数：左右轮目标转速；赛段为 RED/FINISHED/FAULT 时返回 0/0。
 * 备注信息：dt 超出 1..15.1 ms 直接判赛段故障（控制节拍本身已经坏了）。
 */
TrackDrive Track_Step(TrackState *r, const CarVisionObservation *o, float left_m, float right_m, float dt, float gyro, uint8_t gyro_ok, uint8_t stationary, uint32_t now_ms);

/*
 * 函数名称：Track_BenchStep
 * 函数功能：偏航率台架一拍：直接给定线速度与曲率，经同一套 yaw_rate_tick
 *           和 drive() 算出左右轮目标。
 * 参数说明：r         —— 巡线状态（提供 yaw_kp/ki/enable 与积分）；
 *           v         —— 目标线速度，m/s；
 *           curvature —— 手动曲率，1/m，按菜单曲率限幅裁剪；
 *           gyro      —— 陀螺偏航率，rad/s；
 *           gyro_ok   —— 陀螺是否有效；
 *           dt        —— 本拍周期，秒。
 * 返回参数：左右轮目标转速。
 * 备注信息：不经过视觉曲率滤波和档位，κ 直接作为 κ_cmd；用于滑块实时
 *           注入 ω_ref 做阶跃/扫频。调用前需 Track_Start 初始化状态。
 */
TrackDrive Track_BenchStep(TrackState *r, float v, float curvature, float gyro, uint8_t gyro_ok, float dt);

#endif
