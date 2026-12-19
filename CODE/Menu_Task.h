#ifndef MENU_TASK_H
#define MENU_TASK_H

/*
 * ============================================================================
 * 文件名称：Menu_Task.h
 * ============================================================================
 * 模块功能：板端菜单：组 -> 项 -> 值/动作导航（闭环组多一层子页）、
 *           发车条件判定、速度环/偏航率环在线修改与参数保存入口、
 *           数独结果显示。
 *
 *   运行视角
 *     控制中断每拍把按键事件交给 Menu_Key()，它只返回“要做什么”
 *     （比赛发车 / 盲盒调试 / 保存参数），真正的发车、写 Flash 由平台层执行；
 *     主循环每 MENU_REFRESH_MS 取一次快照并开始刷屏，10 行在随后几轮
 *     主循环里连续画完。
 *
 *   菜单结构（按“发车 / 调参 / 监控”清晰分层）
 *     发车页 (MENU_RACE)
 *       ├── 发车控制 (MENU_LAUNCH_CTRL)：发车启动 / 比赛状态 / 轮速与预瞄 / 保存参数到Flash / 盲盒调试
 *       └── 数独显示 (采集页)          ：实时采集进度与 6x6 棋盘求解结果
 *     调参页 (MENU_TUNE)
 *       ├── 第一圈 (MENU_TUNE_LAP1)
 *       │     ├── 常态 (MENU_LAP1_NORMAL)：一圈常态轮速 / 一圈预瞄距离 / 双轮速度环 / 角速度环 / 航向与横向环 / 转向限幅 / 排错速查
 *       │     └── 环岛 (MENU_LAP1_RING)  ：一圈环岛轮速 / 一圈环岛预瞄 / 环岛闭环PID / 双轮速度环 / 转向限幅 / 保存参数到Flash
 *       └── 第二圈 (MENU_TUNE_LAP2)
 *             ├── 常态 (MENU_LAP2_NORMAL)：二圈常态轮速 / 二圈预瞄距离 / 双轮速度环 / 角速度环 / 航向与横向环 / 转向限幅 / 排错速查
 *             ├── 环岛 (MENU_LAP2_RING)  ：二圈环岛轮速 / 二圈环岛预瞄 / 环岛闭环PID / 双轮速度环 / 转向限幅 / 保存参数到Flash
 *             └── 数独 (MENU_SUDOKU_CFG) ：数独参数 / 盲盒设置与独立速度环 / 保存参数到Flash
 *     传感器监控 (MENU_SENSORS)         ：左右轮转速 / 陀螺仪 MPU6050 / 视觉数据 / 故障记录
 *
 *   导航结构
 *     组和组内项都组织成环形双向链表：节点表定义名字/所属组/项号，
 *     初始化时把 prev/next 连好。UP/DOWN 只沿 prev/next 走一步，
 *     不需要按数组长度取模，也不存在“走到头”的特殊分支。
 * ============================================================================
 */

#include <stdint.h>

#include "Drv_Gyro.h"
#include "Drv_Key.h"
#include "Task_Fsm.h"
#include "Track_Fsm.h"
#include "Pid_Storage.h"
#include "Proto_Vision.h"
#include "Sudoku.h"

/* ---------------------------------------------------------------------------
 * 菜单刷新节拍
 * 功能：主循环每隔多少毫秒重画一行，10 行刷完整屏约 1.2 s。
 * 取值：120 ms。调小会让屏幕更“跟手”，但会挤占陀螺采样与遥测发送。
 * ------------------------------------------------------------------------- */
#define MENU_REFRESH_MS          120U   /* 单行刷新间隔，毫秒 */

/* ---------------------------------------------------------------------------
 * 发车条件严格度
 * 功能：1 = 原来的严格条件（曲率有效、非单边估计、置信度 ≥0.35、
 *          会话与上一场不同、连续 3 帧确认）；
 *       0 = 只要视觉握手进入 BOUND（链路在线、会话已绑定、有新鲜 TYPE=1）
 *          就放行，不再检查道路/曲率/置信度/帧数。
 * 取值：当前需求为 0；需要恢复严格条件时改成 1。
 * ------------------------------------------------------------------------- */
#ifndef MENU_LAUNCH_REQUIRE_ROAD
#define MENU_LAUNCH_REQUIRE_ROAD 0
#endif

typedef enum {
    MENU_RACE = 0,     /* 顶层 1：发车页 (发车控制 / 数独显示) */
    MENU_TUNE,         /* 顶层 2：调参页 (第一圈 / 第二圈) */
    MENU_SENSORS,      /* 顶层 3：传感器监控 (左右轮转速 / 陀螺仪 / 视觉数据 / 故障记录) */

    MENU_LAUNCH_CTRL,  /* 发车页 -> 发车控制 (发车启动 / 比赛状态 / 一二圈轮速与预瞄 / 保存) */
    MENU_TUNE_LAP1,    /* 调参页 -> 第一圈 (常态 / 环岛) */
    MENU_TUNE_LAP2,    /* 调参页 -> 第二圈 (常态 / 环岛 / 数独) */

    MENU_LAP1_NORMAL,  /* 第一圈 -> 常态 (轮速/预瞄 + 闭环页 + 限幅) */
    MENU_LAP1_RING,    /* 第一圈 -> 环岛 (环岛轮速/预瞄 + 环岛闭环 + 速度环 + 限幅 + 保存) */
    MENU_LAP2_NORMAL,  /* 第二圈 -> 常态 (轮速/预瞄 + 闭环页 + 限幅) */
    MENU_LAP2_RING,    /* 第二圈 -> 环岛 (环岛轮速/预瞄 + 环岛闭环 + 速度环 + 限幅 + 保存) */
    MENU_SUDOKU_CFG,   /* 第二圈 -> 数独 (数独轮速 / 数独预瞄距离 / 保存) */

    /* 共用闭环与限幅子页（由各态子页经多级导航栈进入，BACK 精准返回原入口） */
    MENU_LEFT_PID,     /* 双轮速度环 */
    MENU_RIGHT_PID,    /* 兼容保留速度环槽位 */
    MENU_YAW,          /* 角速度环 */
    MENU_NAV,          /* 航向与横向环 */
    MENU_RING,         /* 一圈环岛闭环PID（独立菜单组，专管第一圈大环岛） */
    MENU_RING_LAP2,    /* 二圈环岛闭环PID（独立菜单组，专管第二圈小环岛） */
    MENU_CURVE,        /* 转向限幅 */
    MENU_GUIDE,        /* 排错速查 (OK直达对应参数) */
    MENU_GROUPS
} MenuGroup;

/* 发车页 (MENU_RACE) 项号 */
enum {
    RACE_ITEM_LAUNCH_CTRL = 0, /* 发车控制 */
    RACE_ITEM_SUDOKU,          /* 数独显示(采集页) */
    RACE_ITEM_COUNT
};

/* 发车控制页 (MENU_LAUNCH_CTRL) 项号 */
enum {
    LAUNCH_ITEM_START = 0,     /* 发车启动 */
    LAUNCH_ITEM_STATUS,        /* 比赛状态 */
    LAUNCH_ITEM_LAP1_RPM,      /* 一圈轮速 */
    LAUNCH_ITEM_LAP1_LA,       /* 一圈预瞄距离 */
    LAUNCH_ITEM_LAP2_RPM,      /* 二圈轮速 */
    LAUNCH_ITEM_LAP2_LA,       /* 二圈预瞄距离 */
    LAUNCH_ITEM_LAP1_RING_RPM, /* 一圈环岛轮速 */
    LAUNCH_ITEM_LAP2_RING_RPM, /* 二圈环岛轮速 */
    LAUNCH_ITEM_SUDOKU_RPM,    /* 数独轮速 (二圈过斑马线 5 s 低速与数独区识别速度) */
    LAUNCH_ITEM_YELLOW_RPM,    /* 黄障轮速 (识别/绕障/回正缓冲) */
    LAUNCH_ITEM_YELLOW_OFFSET, /* 黄障右绕横向偏移 (15..35 cm, 步进1cm) */
    LAUNCH_ITEM_GAP_RPM,       /* 断路轮速 (0=随圈速, 20..900 rpm) */
    LAUNCH_ITEM_GAP_OUT_ACCEL, /* 出断加速 (0.20..2.00 m/s², 步进0.10) */
    LAUNCH_ITEM_RING_OUT_ACCEL, /* 出环加速 (0.20..2.00 m/s², 步进0.10) */
    LAUNCH_ITEM_DIFF_OUT,      /* 外轮增速系数 (0.00..2.00) */
    LAUNCH_ITEM_DIFF_IN,       /* 内轮减速系数 (0.00..2.00) */
    LAUNCH_ITEM_SAVE,          /* 保存参数到Flash */
    LAUNCH_ITEM_ORBIT_TEST,    /* 独立盲盒调试：从首项按上键可到达 */
    LAUNCH_ITEM_COUNT
};

/* 调参页 (MENU_TUNE) 项号 */
enum {
    TUNE_ITEM_LAP1 = 0,        /* 第一圈 */
    TUNE_ITEM_LAP2,            /* 第二圈 */
    TUNE_ITEM_COUNT
};

/* 第一圈子页 (MENU_TUNE_LAP1) 项号 */
enum {
    TUNE_LAP1_ITEM_NORMAL = 0, /* 常态 */
    TUNE_LAP1_ITEM_RING,       /* 环岛 */
    TUNE_LAP1_ITEM_COUNT
};

/* 第二圈子页 (MENU_TUNE_LAP2) 项号 */
enum {
    TUNE_LAP2_ITEM_NORMAL = 0, /* 常态 */
    TUNE_LAP2_ITEM_RING,       /* 环岛 */
    TUNE_LAP2_ITEM_SUDOKU,     /* 数独 */
    TUNE_LAP2_ITEM_COUNT
};

/* 第一/二圈常态子页 (MENU_LAP1_NORMAL / MENU_LAP2_NORMAL) 项号：轮速/预瞄 + 闭环页 + 限幅 */
enum {
    NORMAL_ITEM_RPM = 0,       /* 本圈常态轮速 */
    NORMAL_ITEM_LOOKAHEAD,     /* 本圈预瞄距离 */
    NORMAL_ITEM_SPEED_PID,     /* 双轮速度环 */
    NORMAL_ITEM_YAW,           /* 角速度环 */
    NORMAL_ITEM_NAV,           /* 航向与横向环 */
    NORMAL_ITEM_CURVE,         /* 转向限幅 */
    NORMAL_ITEM_GUIDE,         /* 排错速查 */
    NORMAL_ITEM_YELLOW_RPM,    /* 黄障轮速 */
    NORMAL_ITEM_YELLOW_OFFSET, /* 黄障右绕横向偏移 (15..35 cm) */
    NORMAL_ITEM_GAP_RPM,       /* 断路轮速 (0=随圈速, 20..900 rpm) */
    NORMAL_ITEM_GAP_OUT_ACCEL, /* 出断加速 (0.20..2.00 m/s², 步进0.10) */
    NORMAL_ITEM_RING_OUT_ACCEL, /* 出环加速 (0.20..2.00 m/s², 步进0.10) */
    NORMAL_ITEM_DIFF_OUT,      /* 外轮增速系数 (0.00..2.00) */
    NORMAL_ITEM_DIFF_IN,       /* 内轮减速系数 (0.00..2.00) */
    NORMAL_ITEM_COUNT
};

/* 第一/二圈环岛子页 (MENU_LAP1_RING / MENU_LAP2_RING) 项号：环岛轮速/预瞄 + 环岛闭环 + 限幅 */
enum {
    RING_CFG_ITEM_RPM = 0,     /* 本圈环岛轮速 */
    RING_CFG_ITEM_LOOKAHEAD,   /* 本圈环岛预瞄距离 */
    RING_CFG_ITEM_PID,         /* 环岛闭环PID */
    RING_CFG_ITEM_SPEED_PID,   /* 双轮速度环 */
    RING_CFG_ITEM_CURVE,       /* 转向限幅 */
    RING_CFG_ITEM_SAVE,        /* 保存参数到Flash */
    RING_CFG_ITEM_COUNT
};

/* 角速度环子页的项号，顺序参与菜单显示与测试。 */
enum {
    YAW_ITEM_ENABLE = 0,
    YAW_ITEM_KP,
    YAW_ITEM_KI,
    YAW_ITEM_KD,
    YAW_ITEM_SAVE,
    YAW_ITEM_COUNT
};

/* 航向与横向环子页的项号，顺序参与菜单显示与测试。 */
enum {
    NAV_ITEM_ENABLE = 0,      /* 复合导航开关 (0/1) */
    NAV_ITEM_K_PSI,           /* 航向增益 Kpsi (不限上限，>=0) */
    NAV_ITEM_K_Y,             /* 横向增益 Ky (0.00..15.00 /s) */
    NAV_ITEM_FF_GAIN,         /* 曲率前馈系数 (0.00..2.00) */
    NAV_ITEM_VIS_ALPHA,       /* 视觉融合权重 (0.05..1.00) */
    NAV_ITEM_LAG_MS,          /* 视觉延迟补偿 (0..80 ms) */
    NAV_ITEM_V0,              /* 低速软化 V0 (0.05..1.00 m/s) */
    NAV_ITEM_HEADING_KP,      /* 角度环/回退航向锁 Kp (不限上限，>=0) */
    NAV_ITEM_LAT_ACCEL,       /* 侧向加速度上限 a_lat_limit (2.50..25.00 m/s², 步进0.50) */
    NAV_ITEM_CURVE_SLOW,      /* 曲率阈值降速开关 (0=恒速, 1=降速) */
    NAV_ITEM_ERR_SLOW,        /* 降速惩罚倍率 (0%/30%/60%/100%) */
    NAV_ITEM_PURE_STANLEY,    /* 纯斯坦利开关 (1=屏蔽曲率,仅用横偏+航向角) */
    NAV_ITEM_SAVE,            /* 保存参数到Flash */
    NAV_ITEM_COUNT
};

/* 环岛专用闭环 PID 子页（RUNNING 开始到出环 OUT 期间自动生效；按第一/二圈独立保存至 Flash v7）。 */
enum {
    RING_ITEM_YAW_KP = 0,     /* 环岛角速度 Kp (不限上限，>=0) */
    RING_ITEM_YAW_KI,         /* 环岛角速度 Ki (0.00..500.00) */
    RING_ITEM_YAW_KD,         /* 环岛陀螺阻尼 Kd (0.00..100.00) */
    RING_ITEM_K_PSI,          /* 环岛航向增益 Kpsi (不限上限，>=0) */
    RING_ITEM_K_Y,            /* 环岛横向增益 Ky (0.00..15.00) */
    RING_ITEM_SAVE,           /* 保存参数到Flash */
    RING_ITEM_COUNT
};

/* 数独区参数子页（调参页 -> 第二圈 -> 数独，第二圈识别到数独自动切换）。 */
enum {
    SUDOKU_ITEM_RPM = 0,       /* 数独轮速/后退限速 (20..900 rpm) */
    SUDOKU_ITEM_LOOKAHEAD,     /* 数独预瞄距离 (1..500 px) */
    SUDOKU_ITEM_ENTRY_BACK,    /* 数独初退距离 (0..100 cm, 步进 5) */
    SUDOKU_ITEM_YAW_KP,        /* 数独区独立角速度环 Kp (不限上限，>=0) */
    SUDOKU_ITEM_YAW_KI,        /* 数独区独立角速度环 Ki (0.00..500.00) */
    SUDOKU_ITEM_YAW_KD,        /* 数独区独立角速度环 Kd (0.00..10000.00) */
    SUDOKU_ITEM_STOP_CM,       /* 板近缘停车距离 cm */
    SUDOKU_ITEM_ORBIT_RADIUS,  /* 绕桩半径 cm */
    SUDOKU_ITEM_ORBIT_ENABLE,  /* 盲盒开关 */
    SUDOKU_ITEM_ORBIT_KP,      /* 盲盒双轮速度环 Kp */
    SUDOKU_ITEM_ORBIT_KI,      /* 盲盒双轮速度环 Ki */
    SUDOKU_ITEM_ORBIT_KD,      /* 盲盒双轮速度环 Kd */
    /* 盲盒运行参数（仅本次通电有效，无范围限制），顺序与 Orbit.h 的 ORBIT_TUNE_* 一致 */
    SUDOKU_ITEM_ORBIT_TRIGGER_DIST, /* 路障切入盲盒触发距离 cm */
    SUDOKU_ITEM_ORBIT_LOCK,       /* 视觉冻结(锁桩)距离 cm */
    SUDOKU_ITEM_ORBIT_STOP,       /* 首次停车距离 0.1cm */
    SUDOKU_ITEM_ORBIT_PIVOT,      /* 原地右转角 0.1deg */
    SUDOKU_ITEM_ORBIT_VMAX,       /* 接近限速 0.1cm/s */
    SUDOKU_ITEM_ORBIT_STEER,      /* 接近转向增益 x100 */
    SUDOKU_ITEM_ORBIT_BRAKE,      /* 接近减速增益 x100 */
    SUDOKU_ITEM_ORBIT_STILL,      /* 停稳判定时间 ms */
    SUDOKU_ITEM_ORBIT_CIRCLE_V,   /* 绕行限速 0.1cm/s */
    SUDOKU_ITEM_ORBIT_CENTER_RIGHT, /* 冻结圆心向右推偏移 cm */
    SUDOKU_ITEM_ORBIT_CENTER_FWD,   /* 冻结圆心向前推偏移 cm */
    SUDOKU_ITEM_SAVE,          /* 保存参数到Flash */
    SUDOKU_ITEM_COUNT
};

/* 排错速查页的项号：7 类高频实车现象，按 OK 直达对应调节项。 */
enum {
    GUIDE_ITEM_HF_SHAKE = 0,  /* 1. 高频细颤/电机响 -> 角速度 Kp / Kd */
    GUIDE_ITEM_WEAVE,         /* 2. 直道1-3Hz画龙   -> 横向增益 Ky / Kpsi */
    GUIDE_ITEM_OFFSET,        /* 3. 沿中线一侧偏跑   -> 横向增益 Ky / kVehicleX */
    GUIDE_ITEM_UNDERSTEER,    /* 4. 入弯迟钝往外冲   -> ay_max / 角速度 Kp */
    GUIDE_ITEM_OVERSTEER,     /* 5. 进弯猛扎弯心     -> 曲率前馈 / 延迟补偿 */
    GUIDE_ITEM_EXIT_SURGE,    /* 6. 出弯瞬间往前窜   -> 弯道限速 / 速度 Ki */
    GUIDE_ITEM_SINGLE_EDGE,   /* 7. 切单边瞬间抖动   -> 回退航向锁 Kp */
    GUIDE_ITEM_COUNT
};

/* 转向限幅页的项号：曲率限幅 + 角速度限幅 + 保存页（曲率滤波已删除）。 */
enum {
    CURVE_ITEM_LIMIT_KAPPA = 0, /* 曲率硬限幅，0.001/m */
    CURVE_ITEM_LIMIT_OMEGA,     /* 总角速度限幅，0.001 rad/s */
    CURVE_ITEM_SAVE,
    CURVE_ITEM_COUNT
};

/* 视觉自动握手阶段：由平台层用 STATUS/会话/新鲜帧计算，菜单与发车条件共用。 */
typedef enum {
    VISION_HS_OFF = 0,       /* 视觉功能未编译/配置关闭 */
    VISION_HS_OFFLINE,       /* 视觉已启用，但链路没有合法帧 */
    VISION_HS_WAIT_HELLO,    /* 链路在线，尚未绑定 HELLO 会话 */
    VISION_HS_STALE,         /* 已绑定会话，但没有新鲜 TYPE=1 */
    VISION_HS_BOUND,         /* 已绑定会话，且有新鲜 TYPE=1 */
    VISION_HS_ERROR,         /* 最近拒绝原因是字段/类型/数独块错误 */
    VISION_HS_COUNT
} VisionHandshakePhase;

/* 握手快照：所有字段在同一拍内取值，避免菜单显示新旧混合状态。 */
typedef struct {
    uint8_t enabled;         /* BOARD_VISION_ENABLE */
    uint8_t link_alive;      /* !Uart_VisionFault() && CarVision_LinkAlive */
    uint8_t session_valid;   /* 已绑定视觉会话 */
    uint8_t fresh;           /* 200 ms 内有新鲜 TYPE=1 */
    uint8_t reject;          /* 最近一次业务拒绝原因，取值见 VISION_REJECT_* */
    VisionHandshakePhase phase;
} VisionHandshake;

/* 发车条件：只有 START_READY 才允许 OK 发车；START_COUNT 只用于边界检查。 */
typedef enum { START_READY, START_STOP_FIRST, START_MOVING, START_RESULT,
               START_NO_VISION, START_NO_SESSION, START_NO_FRAME,
               START_VISION_ERROR, START_NO_ROAD, START_NEW_SESSION,
               START_COUNT } StartCondition;

/* 菜单动作：返回给平台层执行。 */
typedef enum { MENU_IDLE, MENU_LAUNCH, MENU_SAVE_PARAMS, MENU_LAUNCH_ORBIT_TEST } MenuAction;

/* 等待视觉时锁定发车类型；页面切换后不得用另一种方式发车。 */
enum { MENU_ARM_RACE = 1, MENU_ARM_ORBIT_TEST = 2 };

/* 发车确认：连续收到 3 个同一会话、序号递增、未过期的有效赛道帧才 READY。 */
typedef struct {
    uint32_t session;      /* 确认中的视觉会话号 */
    uint32_t received_ms;  /* 上一确认帧的本机接收时间 */
    uint16_t sequence;     /* 上一确认帧序号 */
    uint8_t count;         /* 已连续确认的帧数 */
} MenuRoadConfirm;

#define MENU_NAV_STACK_MAX 4U

typedef struct {
    uint8_t depth, group, item[MENU_GROUPS], feedback; /* 光标层级/组/项/反馈 */
    uint8_t parent;                                    /* 当前直接父组（nav_stack 栈顶镜像） */
    uint8_t nav_stack[MENU_NAV_STACK_MAX];             /* 多级菜单返回栈 */
    uint8_t nav_sp;                                    /* 返回栈深度 (0..MENU_NAV_STACK_MAX) */
    uint8_t node;                                      /* 当前链表节点（组节点或项节点） */
    uint8_t race_armed;                                /* 0=未预备，非零为 MENU_ARM_* */
    uint8_t fault_page;                                /* 故障记录页：0=0..5，1=6..8 */
    unsigned candidate;                                /* 正在编辑的增益(×100)/转速/曲率参数 */
    uint16_t race_rpm;                                 /* 菜单设定的第一圈比赛转速，rpm */
    uint16_t race_rpm_lap2;                            /* 菜单设定的第二圈比赛转速，rpm */
    TrackCurveParams curve;                            /* 槽 0（一圈常态）转向限幅（兼容旧口径） */
    TrackNavParams nav;                                /* 一圈常态：角速度Kd与航向/横向参数 */
    TrackRingParams ring;                              /* 一圈环岛 RUNNING->OUT 专用 PID 与目标转速 */
    TrackLapProfile lap;                               /* 第一圈 / 第二圈 / 数独 / 黄障转速与预瞄配置 */
    uint8_t curve_enable;                              /* 曲率滤波开关，发车时拷进 TrackState */
    CarParamsStatus params_status;                     /* 最近一次保存结果 */
    /* ---- v7 四态独立 PID / 转向限幅 / 二圈常态 / 二圈环岛参数 ---- */
    float speed_pid[TRACK_SLOT_COUNT][3];              /* 四态独立双轮速度环 [slot][Kp,Ki,Kd] */
    uint8_t speed_pid_init;                            /* 1=speed_pid 已初始化 */
    TrackCurveParams curve_slot[TRACK_SLOT_COUNT];     /* 四态独立转向限幅（slot 0 与 curve 同步） */
    uint8_t curve_slot_init;                           /* 1=curve_slot 已初始化 */
    TrackNavParams nav_lap2;                           /* 二圈常态独立航向与横向环全部 15 项 */
    TrackRingParams ring_lap2;                         /* 二圈环岛独立闭环 PID */
    float yaw_kp_lap2, yaw_ki_lap2;                    /* 二圈常态独立角速度环 Kp/Ki */
    uint8_t yaw_enable_lap2;                           /* 二圈常态独立角速度环开关 */
    uint8_t yaw_lap2_configured;                       /* 1=二圈常态角速度环已配置 */
    uint32_t sudoku_yaw_kp_x100;                       /* 数独区独立角速度环 Kp ×100 */
    uint16_t sudoku_yaw_ki_x100;                       /* 数独区独立角速度环 Ki ×100 */
    uint32_t sudoku_gyro_kd_x100;                      /* 数独区独立角速度环 Kd ×100 */
    uint16_t sudoku_stop_cm, orbit_radius_cm;            /* 仅本次通电有效 */
    uint16_t orbit_pid_x100[3];                         /* 盲盒速度 Kp/Ki/Kd ×100，仅本次通电有效 */
    uint16_t orbit_tune[ORBIT_TUNE_COUNT];              /* 盲盒运行参数，单位见 Orbit.h，仅本次通电有效 */
    uint8_t orbit_enable;
} MenuState;

/* 一屏数据快照：平台层在临界区一次性填好，主循环逐行渲染。 */
typedef struct {
    MenuState menu;
    StartCondition start;
    uint8_t state, fault, motion, lap, phase, fresh, degraded; /* 整车/赛段/视觉状态 */
    uint8_t vis_pred_active, ring_failsafe;                    /* 陀螺前瞻预测续行 / 环岛保护状态 */
    uint8_t zebra_cross_count;                                 /* 斑马线完全过线计数 */
    uint8_t zebra_active, sudoku_zone_active, ring_active, obs_approach, bypass_stage; /* 斑马线/数独区限速/环岛中/路障预减速/绕障子阶段 */
    uint8_t orbit_stage;                                      /* 盲盒阶段，见 Orbit.h */
    uint8_t orbit_wait_yellow;                                /* 独测仍在第二圈正常巡线，等待黄障 */
    uint8_t orbit_test;                                       /* 独立盲盒调试，含校零和结果显示 */
    uint8_t sudoku_stage, sudoku_target_tile;                  /* 数独子状态(TrackSudokuStage)与当前目标块(0..3) */
    uint8_t fault_derate;                                      /* 1=当前处于故障降额（参考轮速 90%） */
    uint8_t imu_present, gyro_ok;                              /* 陀螺在位/数据新鲜 */
    uint8_t battery_valid, battery_low, battery_pct;           /* 电池电压有效 / 低电<=11.3V / 剩余电量% */
    uint16_t battery_raw;                                      /* 电池 ADC 原始 12-bit 采样值（诊断用） */
    float battery_v;                                           /* 滤波后的 3S 电池电压，V */
    uint8_t launch_calibrating;                                /* 1=发车前正在重置并校零 MPU6050 */
    uint16_t samples;                                          /* 零偏标定已采样本数 */
    uint16_t samples_target;                                   /* 本轮标定目标样本数（0=默认 2000） */
    uint8_t tile_mask;                                         /* 已收到的数独子块位图 */
    uint8_t params_dirty, params_saved;                        /* 参数是否与 Flash 一致 */
    uint8_t launch_road_count;                                 /* 发车已连续确认的有效赛道帧数 */
    uint32_t vision_ok, vision_bad, vision_rejected;           /* 视觉接收统计 */
    CarVisionCameraStatus camera_status;                       /* 摄像头状态（香橙派 TYPE=3） */
    uint8_t pi_connected, vision_enabled, bt_connected;        /* 香橙派/视觉启用/蓝牙上位机 */
    uint8_t have_obs;                                          /* 已有观测快照，用于区分数据过期/等待数据 */
    uint8_t session_valid;                                     /* 是否已绑定视觉会话 */
    uint8_t vision_phase;                                      /* VisionHandshakePhase 快照 */
    uint8_t vision_reject;                                     /* 最近一次业务拒绝原因 */
    uint16_t race_rpm;                                         /* 第一圈比赛转速，rpm */
    uint16_t race_rpm_lap2;                                    /* 第二圈比赛转速，rpm */
    uint32_t uptime_s;                                         /* 上电运行时间，秒 */
    uint32_t timing_fault_us;                                  /* 首次故障 5 的控制周期 */
    TrackFaultReason race_fault_reason;                        /* 故障 7 的赛段原因 */
    CarFaultRecord fault_log[CAR_FAULT_CODES];                 /* 每个故障码的计数/首末时间 */
    float distance, yaw_deg, gyro_dps, gyro_angle_deg, bias_dps;
    float speed[2], reference[2], pwm[2], gains[3];
    float race_cmd_rpm; /* 平均速度环收到的目标，包含赛段限速和加减速斜坡 */
    float yaw_kp, yaw_ki;                                      /* 偏航率环有效增益 */
    uint8_t yaw_enable, yaw_configured;                        /* 开关 / 是否已写入 */
    CarVisionObservation obs;
} MenuView;

/*
 * 函数名称：Menu_Init
 * 函数功能：把菜单复位到组页，并建立组/项环形链表。
 * 参数说明：m —— 菜单状态；NULL 时直接返回。
 * 返回参数：无。
 * 备注信息：只复位导航与编辑状态，params_status 回到 PARAMS_DEFAULTS；
 *           平台层随后按 Flash 加载结果覆盖它。
 */
void Menu_Init(MenuState *m);

/*
 * 函数名称：VisionHs_Phase
 * 函数功能：由视觉启用/链路/会话/新鲜帧/最近拒绝原因计算握手阶段。
 * 参数说明：enabled       —— BOARD_VISION_ENABLE；
 *           link_alive    —— 是否收到任意 CRC 正确帧；
 *           session_valid —— 是否已绑定 HELLO 会话；
 *           fresh         —— 200 ms 内是否有新鲜 TYPE=1；
 *           reject        —— 最近一次业务拒绝原因。
 * 返回参数：VisionHandshakePhase。
 * 备注信息：判定顺序固定：OFF -> OFFLINE -> ERROR -> WAIT_HELLO -> STALE -> BOUND。
 *           ERROR 只认 6/7/8（字段/类型长度/数独块），与图像端 PROTOCOL_ERROR 对齐。
 */
VisionHandshakePhase VisionHs_Phase(uint8_t enabled, uint8_t link_alive,
                                    uint8_t session_valid, uint8_t fresh, uint8_t reject);

/*
 * 函数名称：Menu_StartCondition
 * 函数功能：综合整车状态、轮速、数独收尾、握手阶段与视觉路况，给出能否发车。
 * 参数说明：confirm          —— 连续有效帧确认状态；首次传全 0；
 *           car              —— 控制对象；still —— 轮速是否近似为零；
 *           pending          —— 是否正在准备数独结果；
 *           hs               —— 本拍握手快照；
 *           road             —— 最新道路观测，NULL 表示本拍没有可用视觉帧；
 *           previous_session —— 上一场比赛的视觉会话号。
 * 返回参数：发车条件枚举；只有 START_READY 才允许发车。
 * 备注信息：要求连续 3 个同一会话、序号递增、未过期的有效赛道帧，
 *           避免单帧误检就发车；条件中断会清零确认计数。
 *           START_NO_VISION 只表示视觉未编译/配置关闭；未握手和无新帧分开报告。
 */
StartCondition Menu_StartCondition(MenuRoadConfirm *confirm, const Car_Core *car, uint8_t still, uint8_t pending, const VisionHandshake *hs, const CarVisionObservation *road, uint32_t previous_session);

/*
 * 函数名称：Menu_GetRaceRpm / Menu_Disarm
 * 函数功能：读取比赛转速（0 时回退默认值）/ 取消“预备自动发车”。
 * 参数说明：m —— 菜单状态；可为 NULL。
 * 返回参数：Menu_GetRaceRpm 返回夹紧后的转速，rpm。
 */
uint16_t Menu_GetRaceRpm(const MenuState *m);
uint16_t Menu_GetRaceRpmLap2(const MenuState *m);
void Menu_GetLapProfile(const MenuState *m, TrackLapProfile *out);
void Menu_LoadParams(MenuState *m, const CarParams *params);
void Menu_FillParams(const MenuState *m, const Car_Core *car, CarParams *out);
void Menu_GetSpeedPid(const MenuState *m, const Car_Core *car, uint8_t slot, float out_pid[3]);
void Menu_GetCurveSlots(const MenuState *m, TrackCurveParams out[TRACK_SLOT_COUNT]);
void Menu_GetNavForLap(const MenuState *m, uint8_t lap2, TrackNavParams *out);
void Menu_GetRingForLap(const MenuState *m, uint8_t lap2, TrackRingParams *out);
void Menu_GetYawForLap(const MenuState *m, const Car_Core *car, uint8_t lap2,
                       uint8_t *enable, float *kp, float *ki);
void Menu_GetSudokuPid(const MenuState *m, uint32_t *kp_x100, uint16_t *ki_x100, uint32_t *kd_x100);
void Menu_GetOrbitParams(const MenuState *m, OrbitParams *out);
void Menu_Disarm(MenuState *m);

/*
 * 函数名称：Menu_PollArmed
 * 函数功能：检查“预备发车”状态；视觉就绪时返回对应的发车动作。
 * 参数说明：m     —— 菜单状态；
 *           start —— 当前发车条件。
 * 返回参数：MENU_IDLE / MENU_LAUNCH / MENU_LAUNCH_ORBIT_TEST。
 * 备注信息：车动、故障、离开发车页或正在收尾时会自动取消预备。
 */
MenuAction Menu_PollArmed(MenuState *m, StartCondition start);

/*
 * 函数名称：Menu_Key
 * 函数功能：处理一个按键事件，推进光标或修改/应用增益，返回要执行的动作。
 * 参数说明：m —— 菜单状态；key —— 按键事件；car —— 控制对象；
 *           start —— 当前发车条件。
 * 返回参数：MENU_IDLE / MENU_LAUNCH / MENU_LAUNCH_ORBIT_TEST / MENU_SAVE_PARAMS。
 * 备注信息：增益修改只在 STOP 生效；保存请求由平台层确认静止后执行。
 */
MenuAction Menu_Key(MenuState *m, Key_Event_Struct key, Car_Core *car, StartCondition start);

/*
 * 函数名称：Menu_ShowResult
 * 函数功能：把菜单位置跳到 “Race -> Sudoku result” 页。
 * 参数说明：m —— 菜单状态。
 * 返回参数：无。
 */
void Menu_ShowResult(MenuState *m);

/*
 * 函数名称：Menu_DrawRow
 * 函数功能：按当前快照画第 row 行（0..9）。
 * 参数说明：v —— 快照；row —— 行号；board —— 数独答案；result —— 求解状态。
 * 返回参数：无。
 */
void Menu_DrawRow(const MenuView *v, unsigned row, const uint8_t board[36], uint8_t result);

#endif
