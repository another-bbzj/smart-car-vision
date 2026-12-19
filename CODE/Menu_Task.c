/*
 * ============================================================================
 * 文件名称：Menu_Task.c
 * ============================================================================
 * 模块功能
 * ----------------------------------------------------------------------------
 * 板端菜单的全部逻辑，界面只依赖 MenuView 快照，不直接读控制对象：
 *   1. Menu_Init()          ：建立组/项环形链表，菜单回到组页；
 *   2. Menu_StartCondition()：能否发车的 10 种条件 + 连续 3 帧有效赛道确认；
 *   3. Menu_Key()           ：沿链表导航、增益编辑、动作返回；
 *   4. Menu_ShowResult()    ：跳转到数独结果页；
 *   5. Menu_DrawRow()       ：按行渲染，每行只算自己需要的字段。
 *
 * 设计要点
 *   - 组和组内项都是环形双向链表（MenuNode 的 prev/next）。UP/DOWN 只沿
 *     prev/next 走一步，不按数组长度取模，也没有“走到头”的特殊分支；
 *   - 节点表同时保存显示文字，绘制和按键逻辑共用同一份数据，
 *     不会出现“显示的和实际执行的不是同一项”；
 *   - 控制中断只拿 Menu_Key() 的返回值，不在这里发车或写 Flash；
 *   - 增益编辑用“放大 100 倍的整数”做候选值，避免浮点累加误差；
 *   - 发车要求 START_READY：停车、静止、没有待处理数独、视觉路况有效、
 *     且视觉会话与上一场不同（防止一发车就吃上一场的旧帧）。
 *
 * 函数列表
 *   static void    menu_link(void)
 *   static void    menu_ensure_linked(void)
 *   static void    menu_sanitize(MenuState *m)
 *   static const char *node_name(uint8_t node)
 *   void           Menu_Init(MenuState *m)
 *   StartCondition Menu_StartCondition(...)
 *   uint16_t       Menu_GetRaceRpm(const MenuState *m)
 *   void           Menu_Disarm(MenuState *m)
 *   MenuAction     Menu_PollArmed(MenuState *m, StartCondition start)
 *   MenuAction     Menu_Key(...)
 *   void           Menu_ShowResult(MenuState *m)
 *   void           Menu_DrawRow(const MenuView *v, unsigned row, const uint8_t board[36], uint8_t result)
 * ============================================================================
 */
#include "Menu_Task.h"
#include "Drv_Lcd.h"
#include <stdio.h>
#include <math.h>

/* ---------------------------------------------------------------------------
 * 菜单节点
 * 功能：一个节点既可以是“组”，也可以是“组内项”；文字、归属和链表指针
 *       放在同一张表里。
 * 布局：组节点固定为 0..MENU_GROUPS-1，且组节点号 == MenuGroup 值；
 *       组 g 的第 i 项节点号 = s_nodes[g].first + i。
 * ------------------------------------------------------------------------- */
typedef struct {
    const char *name;       /* 显示文字（菜单项英文名集中在这里） */
    uint8_t group;          /* 项所在组；组节点就是自己的组号 */
    uint8_t item;           /* 组内项号；组节点为 0 */
    uint8_t first;          /* 组节点：第一项节点号；项节点不用 */
    uint8_t count;          /* 组节点：项数；项节点不用 */
    uint8_t prev;           /* 环形链表前一个节点 */
    uint8_t next;           /* 环形链表后一个节点 */
} MenuNode;

/* 列表区可见行数：行 1..7；行 0 标题、行 8 状态、行 9 操作提示。
 * 组内项超过这个数时，列表按选中项的窗口滚动。 */
#define MENU_LIST_ROWS 7U

enum {
    NODE_RACE_BASE        = MENU_GROUPS,
    NODE_TUNE_BASE        = NODE_RACE_BASE + RACE_ITEM_COUNT,
    NODE_SENSORS_BASE     = NODE_TUNE_BASE + TUNE_ITEM_COUNT,
    NODE_LAUNCH_CTRL_BASE = NODE_SENSORS_BASE + 4,
    NODE_TUNE_LAP1_BASE   = NODE_LAUNCH_CTRL_BASE + LAUNCH_ITEM_COUNT,
    NODE_TUNE_LAP2_BASE   = NODE_TUNE_LAP1_BASE + TUNE_LAP1_ITEM_COUNT,
    NODE_LAP1_NORMAL_BASE = NODE_TUNE_LAP2_BASE + TUNE_LAP2_ITEM_COUNT,
    NODE_LAP1_RING_BASE   = NODE_LAP1_NORMAL_BASE + NORMAL_ITEM_COUNT,
    NODE_LAP2_NORMAL_BASE = NODE_LAP1_RING_BASE + RING_CFG_ITEM_COUNT,
    NODE_LAP2_RING_BASE   = NODE_LAP2_NORMAL_BASE + NORMAL_ITEM_COUNT,
    NODE_SUDOKU_CFG_BASE  = NODE_LAP2_RING_BASE + RING_CFG_ITEM_COUNT,
    NODE_LEFT_BASE        = NODE_SUDOKU_CFG_BASE + SUDOKU_ITEM_COUNT,
    NODE_RIGHT_BASE       = NODE_LEFT_BASE + 4,
    NODE_YAW_BASE         = NODE_RIGHT_BASE + 4,
    NODE_NAV_BASE         = NODE_YAW_BASE + YAW_ITEM_COUNT,
    NODE_RING_BASE        = NODE_NAV_BASE + NAV_ITEM_COUNT,
    NODE_RING_LAP2_BASE   = NODE_RING_BASE + RING_ITEM_COUNT,
    NODE_CURVE_BASE       = NODE_RING_LAP2_BASE + RING_ITEM_COUNT,
    NODE_GUIDE_BASE       = NODE_CURVE_BASE + CURVE_ITEM_COUNT,
    MENU_NODE_COUNT       = NODE_GUIDE_BASE + GUIDE_ITEM_COUNT
};

static MenuNode s_nodes[MENU_NODE_COUNT] = {
    /* 组节点（0..MENU_GROUPS-1），顺序严格与 MenuGroup 枚举一一对应 */
    {"发车页",         MENU_RACE,        0, NODE_RACE_BASE,        RACE_ITEM_COUNT,      0, 0},
    {"调参页",         MENU_TUNE,        0, NODE_TUNE_BASE,        TUNE_ITEM_COUNT,      0, 0},
    {"传感器监控",     MENU_SENSORS,     0, NODE_SENSORS_BASE,     4,                    0, 0},
    {"发车控制",       MENU_LAUNCH_CTRL, 0, NODE_LAUNCH_CTRL_BASE, LAUNCH_ITEM_COUNT,    0, 0},
    {"第一圈",         MENU_TUNE_LAP1,   0, NODE_TUNE_LAP1_BASE,   TUNE_LAP1_ITEM_COUNT, 0, 0},
    {"第二圈",         MENU_TUNE_LAP2,   0, NODE_TUNE_LAP2_BASE,   TUNE_LAP2_ITEM_COUNT, 0, 0},
    {"一圈常态",       MENU_LAP1_NORMAL, 0, NODE_LAP1_NORMAL_BASE, NORMAL_ITEM_COUNT,    0, 0},
    {"一圈环岛",       MENU_LAP1_RING,   0, NODE_LAP1_RING_BASE,   RING_CFG_ITEM_COUNT,  0, 0},
    {"二圈常态",       MENU_LAP2_NORMAL, 0, NODE_LAP2_NORMAL_BASE, NORMAL_ITEM_COUNT,    0, 0},
    {"二圈环岛",       MENU_LAP2_RING,   0, NODE_LAP2_RING_BASE,   RING_CFG_ITEM_COUNT,  0, 0},
    {"数独区",         MENU_SUDOKU_CFG,  0, NODE_SUDOKU_CFG_BASE,  SUDOKU_ITEM_COUNT,    0, 0},
    {"双轮速度环",     MENU_LEFT_PID,    0, NODE_LEFT_BASE,        4,                    0, 0},
    {"双轮速度环",     MENU_RIGHT_PID,   0, NODE_RIGHT_BASE,       4,                    0, 0},
    {"角速度环",       MENU_YAW,         0, NODE_YAW_BASE,         YAW_ITEM_COUNT,       0, 0},
    {"航向与横向环",   MENU_NAV,         0, NODE_NAV_BASE,         NAV_ITEM_COUNT,       0, 0},
    {"一圈环岛PID",    MENU_RING,        0, NODE_RING_BASE,        RING_ITEM_COUNT,      0, 0},
    {"二圈环岛PID",    MENU_RING_LAP2,   0, NODE_RING_LAP2_BASE,   RING_ITEM_COUNT,      0, 0},
    {"转向限幅",       MENU_CURVE,       0, NODE_CURVE_BASE,       CURVE_ITEM_COUNT,     0, 0},
    {"排错速查",       MENU_GUIDE,       0, NODE_GUIDE_BASE,       GUIDE_ITEM_COUNT,     0, 0},

    /* 发车页 (MENU_RACE) 项 */
    {"发车控制",         MENU_RACE, RACE_ITEM_LAUNCH_CTRL, 0, 0, 0, 0},
    {"数独显示(采集页)", MENU_RACE, RACE_ITEM_SUDOKU,      0, 0, 0, 0},

    /* 调参页 (MENU_TUNE) 项 */
    {"第一圈",           MENU_TUNE, TUNE_ITEM_LAP1, 0, 0, 0, 0},
    {"第二圈",           MENU_TUNE, TUNE_ITEM_LAP2, 0, 0, 0, 0},

    /* 传感器监控 (MENU_SENSORS) 项 */
    {"左右轮转速",       MENU_SENSORS, 0, 0, 0, 0, 0},
    {"陀螺仪 MPU6050",   MENU_SENSORS, 1, 0, 0, 0, 0},
    {"视觉数据",         MENU_SENSORS, 2, 0, 0, 0, 0},
    {"故障记录",         MENU_SENSORS, 3, 0, 0, 0, 0},

    /* 发车控制页 (MENU_LAUNCH_CTRL) 项：发车启动/比赛状态 + 一二圈轮速与预瞄距离 + 黄障轮速 + 保存 */
    {"发车启动",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_START,      0, 0, 0, 0},
    {"比赛状态",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_STATUS,     0, 0, 0, 0},
    {"一圈轮速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_LAP1_RPM,   0, 0, 0, 0},
    {"一圈预瞄距离",     MENU_LAUNCH_CTRL, LAUNCH_ITEM_LAP1_LA,    0, 0, 0, 0},
    {"二圈轮速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_LAP2_RPM,   0, 0, 0, 0},
    {"二圈预瞄距离",     MENU_LAUNCH_CTRL, LAUNCH_ITEM_LAP2_LA,    0, 0, 0, 0},
    {"一圈环岛轮速",     MENU_LAUNCH_CTRL, LAUNCH_ITEM_LAP1_RING_RPM, 0, 0, 0, 0},
    {"二圈环岛轮速",     MENU_LAUNCH_CTRL, LAUNCH_ITEM_LAP2_RING_RPM, 0, 0, 0, 0},
    {"数独轮速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_SUDOKU_RPM, 0, 0, 0, 0},
    {"黄障轮速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_YELLOW_RPM, 0, 0, 0, 0},
    {"黄障偏移",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_YELLOW_OFFSET, 0, 0, 0, 0},
    {"断路轮速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_GAP_RPM,    0, 0, 0, 0},
    {"出断加速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_GAP_OUT_ACCEL, 0, 0, 0, 0},
    {"出环加速",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_RING_OUT_ACCEL, 0, 0, 0, 0},
    {"外轮增速系数",     MENU_LAUNCH_CTRL, LAUNCH_ITEM_DIFF_OUT,   0, 0, 0, 0},
    {"内轮减速系数",     MENU_LAUNCH_CTRL, LAUNCH_ITEM_DIFF_IN,    0, 0, 0, 0},
    {"保存参数到Flash",  MENU_LAUNCH_CTRL, LAUNCH_ITEM_SAVE,       0, 0, 0, 0},
    {"盲盒调试",         MENU_LAUNCH_CTRL, LAUNCH_ITEM_ORBIT_TEST, 0, 0, 0, 0},

    /* 调参页 -> 第一圈 (MENU_TUNE_LAP1) 项 */
    {"常态",             MENU_TUNE_LAP1, TUNE_LAP1_ITEM_NORMAL, 0, 0, 0, 0},
    {"环岛",             MENU_TUNE_LAP1, TUNE_LAP1_ITEM_RING,   0, 0, 0, 0},

    /* 调参页 -> 第二圈 (MENU_TUNE_LAP2) 项 */
    {"常态",             MENU_TUNE_LAP2, TUNE_LAP2_ITEM_NORMAL, 0, 0, 0, 0},
    {"环岛",             MENU_TUNE_LAP2, TUNE_LAP2_ITEM_RING,   0, 0, 0, 0},
    {"数独",             MENU_TUNE_LAP2, TUNE_LAP2_ITEM_SUDOKU, 0, 0, 0, 0},

    /* 第一圈 -> 常态 (MENU_LAP1_NORMAL) 项：轮速/预瞄 + 闭环页 + 限幅 */
    {"一圈常态轮速",     MENU_LAP1_NORMAL, NORMAL_ITEM_RPM,       0, 0, 0, 0},
    {"一圈预瞄距离",     MENU_LAP1_NORMAL, NORMAL_ITEM_LOOKAHEAD, 0, 0, 0, 0},
    {"双轮速度环",       MENU_LAP1_NORMAL, NORMAL_ITEM_SPEED_PID, 0, 0, 0, 0},
    {"角速度环",         MENU_LAP1_NORMAL, NORMAL_ITEM_YAW,       0, 0, 0, 0},
    {"航向与横向环",     MENU_LAP1_NORMAL, NORMAL_ITEM_NAV,       0, 0, 0, 0},
    {"转向限幅",         MENU_LAP1_NORMAL, NORMAL_ITEM_CURVE,      0, 0, 0, 0},
    {"排错速查 (OK直达)",MENU_LAP1_NORMAL, NORMAL_ITEM_GUIDE,      0, 0, 0, 0},
    {"黄障轮速",         MENU_LAP1_NORMAL, NORMAL_ITEM_YELLOW_RPM, 0, 0, 0, 0},
    {"黄障偏移",         MENU_LAP1_NORMAL, NORMAL_ITEM_YELLOW_OFFSET, 0, 0, 0, 0},
    {"断路轮速",         MENU_LAP1_NORMAL, NORMAL_ITEM_GAP_RPM,    0, 0, 0, 0},
    {"出断加速",         MENU_LAP1_NORMAL, NORMAL_ITEM_GAP_OUT_ACCEL, 0, 0, 0, 0},
    {"出环加速",         MENU_LAP1_NORMAL, NORMAL_ITEM_RING_OUT_ACCEL, 0, 0, 0, 0},
    {"外轮增速系数",     MENU_LAP1_NORMAL, NORMAL_ITEM_DIFF_OUT,   0, 0, 0, 0},
    {"内轮减速系数",     MENU_LAP1_NORMAL, NORMAL_ITEM_DIFF_IN,    0, 0, 0, 0},

    /* 第一圈 -> 环岛 (MENU_LAP1_RING) 项：一圈环岛轮速/预瞄 + 一圈环岛PID + 速度环 + 限幅 + 保存 */
    {"一圈环岛轮速",     MENU_LAP1_RING, RING_CFG_ITEM_RPM,       0, 0, 0, 0},
    {"一圈环岛预瞄",     MENU_LAP1_RING, RING_CFG_ITEM_LOOKAHEAD, 0, 0, 0, 0},
    {"一圈环岛PID",      MENU_LAP1_RING, RING_CFG_ITEM_PID,       0, 0, 0, 0},
    {"一圈环速度环",     MENU_LAP1_RING, RING_CFG_ITEM_SPEED_PID, 0, 0, 0, 0},
    {"一圈环限幅",       MENU_LAP1_RING, RING_CFG_ITEM_CURVE,     0, 0, 0, 0},
    {"保存参数到Flash",  MENU_LAP1_RING, RING_CFG_ITEM_SAVE,      0, 0, 0, 0},

    /* 第二圈 -> 常态 (MENU_LAP2_NORMAL) 项：轮速/预瞄 + 闭环页 + 限幅 */
    {"二圈常态轮速",     MENU_LAP2_NORMAL, NORMAL_ITEM_RPM,       0, 0, 0, 0},
    {"二圈预瞄距离",     MENU_LAP2_NORMAL, NORMAL_ITEM_LOOKAHEAD, 0, 0, 0, 0},
    {"双轮速度环",       MENU_LAP2_NORMAL, NORMAL_ITEM_SPEED_PID, 0, 0, 0, 0},
    {"角速度环",         MENU_LAP2_NORMAL, NORMAL_ITEM_YAW,       0, 0, 0, 0},
    {"航向与横向环",     MENU_LAP2_NORMAL, NORMAL_ITEM_NAV,       0, 0, 0, 0},
    {"转向限幅",         MENU_LAP2_NORMAL, NORMAL_ITEM_CURVE,      0, 0, 0, 0},
    {"排错速查 (OK直达)",MENU_LAP2_NORMAL, NORMAL_ITEM_GUIDE,      0, 0, 0, 0},
    {"黄障轮速",         MENU_LAP2_NORMAL, NORMAL_ITEM_YELLOW_RPM, 0, 0, 0, 0},
    {"黄障偏移",         MENU_LAP2_NORMAL, NORMAL_ITEM_YELLOW_OFFSET, 0, 0, 0, 0},
    {"断路轮速",         MENU_LAP2_NORMAL, NORMAL_ITEM_GAP_RPM,    0, 0, 0, 0},
    {"出断加速",         MENU_LAP2_NORMAL, NORMAL_ITEM_GAP_OUT_ACCEL, 0, 0, 0, 0},
    {"出环加速",         MENU_LAP2_NORMAL, NORMAL_ITEM_RING_OUT_ACCEL, 0, 0, 0, 0},
    {"外轮增速系数",     MENU_LAP2_NORMAL, NORMAL_ITEM_DIFF_OUT,   0, 0, 0, 0},
    {"内轮减速系数",     MENU_LAP2_NORMAL, NORMAL_ITEM_DIFF_IN,    0, 0, 0, 0},

    /* 第二圈 -> 环岛 (MENU_LAP2_RING) 项：二圈环岛轮速/预瞄 + 二圈环岛PID + 速度环 + 限幅 + 保存 */
    {"二圈环岛轮速",     MENU_LAP2_RING, RING_CFG_ITEM_RPM,       0, 0, 0, 0},
    {"二圈环岛预瞄",     MENU_LAP2_RING, RING_CFG_ITEM_LOOKAHEAD, 0, 0, 0, 0},
    {"二圈环岛PID",      MENU_LAP2_RING, RING_CFG_ITEM_PID,       0, 0, 0, 0},
    {"二圈环速度环",     MENU_LAP2_RING, RING_CFG_ITEM_SPEED_PID, 0, 0, 0, 0},
    {"二圈环限幅",       MENU_LAP2_RING, RING_CFG_ITEM_CURVE,     0, 0, 0, 0},
    {"保存参数到Flash",  MENU_LAP2_RING, RING_CFG_ITEM_SAVE,      0, 0, 0, 0},

    /* 第二圈 -> 数独：数独参数、盲盒设置与独立双轮速度环、保存。 */
    {"数独轮速",         MENU_SUDOKU_CFG, SUDOKU_ITEM_RPM,       0, 0, 0, 0},
    {"数独预瞄距离",     MENU_SUDOKU_CFG, SUDOKU_ITEM_LOOKAHEAD, 0, 0, 0, 0},
    {"数独后退距离",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ENTRY_BACK, 0, 0, 0, 0},
    {"数独角 Kp",        MENU_SUDOKU_CFG, SUDOKU_ITEM_YAW_KP,   0, 0, 0, 0},
    {"数独角 Ki",        MENU_SUDOKU_CFG, SUDOKU_ITEM_YAW_KI,   0, 0, 0, 0},
    {"数独阻尼 Kd",      MENU_SUDOKU_CFG, SUDOKU_ITEM_YAW_KD,   0, 0, 0, 0},
    {"数独停车距离",     MENU_SUDOKU_CFG, SUDOKU_ITEM_STOP_CM,     0, 0, 0, 0},
    {"绕桩半径",         MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_RADIUS,0, 0, 0, 0},
    {"盲盒开关",         MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_ENABLE,0, 0, 0, 0},
    {"盲盒速度 Kp",      MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_KP,   0, 0, 0, 0},
    {"盲盒速度 Ki",      MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_KI,   0, 0, 0, 0},
    {"盲盒速度 Kd",      MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_KD,   0, 0, 0, 0},
    {"盲盒触发距离",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_TRIGGER_DIST, 0, 0, 0, 0},
    {"盲盒锁桩距离",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_LOCK, 0, 0, 0, 0},
    {"盲盒首停距离",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_STOP, 0, 0, 0, 0},
    {"盲盒转向角",       MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_PIVOT, 0, 0, 0, 0},
    {"盲盒接近限速",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_VMAX,  0, 0, 0, 0},
    {"盲盒接近转向",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_STEER, 0, 0, 0, 0},
    {"盲盒接近减速",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_BRAKE, 0, 0, 0, 0},
    {"盲盒停稳时间",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_STILL, 0, 0, 0, 0},
    {"盲盒绕行限速",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_CIRCLE_V, 0, 0, 0, 0},
    {"盲盒圆心右移",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_CENTER_RIGHT, 0, 0, 0, 0},
    {"盲盒圆心前移",     MENU_SUDOKU_CFG, SUDOKU_ITEM_ORBIT_CENTER_FWD,   0, 0, 0, 0},
    {"保存参数到Flash",  MENU_SUDOKU_CFG, SUDOKU_ITEM_SAVE,      0, 0, 0, 0},

    /* 双轮速度环 (MENU_LEFT_PID) 项 */
    {"比例 Kp",           MENU_LEFT_PID, 0, 0, 0, 0, 0},
    {"积分 Ki",           MENU_LEFT_PID, 1, 0, 0, 0, 0},
    {"微分 Kd",           MENU_LEFT_PID, 2, 0, 0, 0, 0},
    {"保存参数到Flash",   MENU_LEFT_PID, 3, 0, 0, 0, 0},

    /* 兼容保留速度环槽位 (MENU_RIGHT_PID) 项 */
    {"比例 Kp",           MENU_RIGHT_PID, 0, 0, 0, 0, 0},
    {"积分 Ki",           MENU_RIGHT_PID, 1, 0, 0, 0, 0},
    {"微分 Kd",           MENU_RIGHT_PID, 2, 0, 0, 0, 0},
    {"保存参数到Flash",   MENU_RIGHT_PID, 3, 0, 0, 0, 0},

    /* 角速度环 (MENU_YAW) 项 */
    {"闭环开关",          MENU_YAW, YAW_ITEM_ENABLE, 0, 0, 0, 0},
    {"比例 Kp",           MENU_YAW, YAW_ITEM_KP,     0, 0, 0, 0},
    {"积分 Ki",           MENU_YAW, YAW_ITEM_KI,     0, 0, 0, 0},
    {"微分阻尼 Kd",       MENU_YAW, YAW_ITEM_KD,     0, 0, 0, 0},
    {"保存参数到Flash",   MENU_YAW, YAW_ITEM_SAVE,   0, 0, 0, 0},

    /* 航向与横向环 (MENU_NAV) 项 */
    {"复合导航开关",      MENU_NAV, NAV_ITEM_ENABLE,       0, 0, 0, 0},
    {"航向增益 Kpsi",     MENU_NAV, NAV_ITEM_K_PSI,        0, 0, 0, 0},
    {"横向增益 Ky",       MENU_NAV, NAV_ITEM_K_Y,          0, 0, 0, 0},
    {"曲率前馈系数",      MENU_NAV, NAV_ITEM_FF_GAIN,      0, 0, 0, 0},
    {"视觉融合权重",      MENU_NAV, NAV_ITEM_VIS_ALPHA,    0, 0, 0, 0},
    {"视觉延迟补偿",      MENU_NAV, NAV_ITEM_LAG_MS,       0, 0, 0, 0},
    {"低速软化 V0",       MENU_NAV, NAV_ITEM_V0,           0, 0, 0, 0},
    {"回退航向锁 Kp",     MENU_NAV, NAV_ITEM_HEADING_KP,   0, 0, 0, 0},
    {"侧向加速度上限",    MENU_NAV, NAV_ITEM_LAT_ACCEL,    0, 0, 0, 0},
    {"急弯降速开关",      MENU_NAV, NAV_ITEM_CURVE_SLOW,   0, 0, 0, 0},
    {"降速惩罚倍率",      MENU_NAV, NAV_ITEM_ERR_SLOW,     0, 0, 0, 0},
    {"纯斯坦利开关",      MENU_NAV, NAV_ITEM_PURE_STANLEY, 0, 0, 0, 0},
    {"保存参数到Flash",   MENU_NAV, NAV_ITEM_SAVE,         0, 0, 0, 0},

    /* 一圈环岛闭环PID (MENU_RING) 项 */
    {"1圈环角 Kp",        MENU_RING, RING_ITEM_YAW_KP, 0, 0, 0, 0},
    {"1圈环角 Ki",        MENU_RING, RING_ITEM_YAW_KI, 0, 0, 0, 0},
    {"1圈环阻尼 Kd",      MENU_RING, RING_ITEM_YAW_KD, 0, 0, 0, 0},
    {"1圈环航 Kpsi",      MENU_RING, RING_ITEM_K_PSI,  0, 0, 0, 0},
    {"1圈环横 Ky",        MENU_RING, RING_ITEM_K_Y,    0, 0, 0, 0},
    {"保存参数到Flash",   MENU_RING, RING_ITEM_SAVE,   0, 0, 0, 0},

    /* 二圈环岛闭环PID (MENU_RING_LAP2) 项 */
    {"2圈环角 Kp",        MENU_RING_LAP2, RING_ITEM_YAW_KP, 0, 0, 0, 0},
    {"2圈环角 Ki",        MENU_RING_LAP2, RING_ITEM_YAW_KI, 0, 0, 0, 0},
    {"2圈环阻尼 Kd",      MENU_RING_LAP2, RING_ITEM_YAW_KD, 0, 0, 0, 0},
    {"2圈环航 Kpsi",      MENU_RING_LAP2, RING_ITEM_K_PSI,  0, 0, 0, 0},
    {"2圈环横 Ky",        MENU_RING_LAP2, RING_ITEM_K_Y,    0, 0, 0, 0},
    {"保存参数到Flash",   MENU_RING_LAP2, RING_ITEM_SAVE,   0, 0, 0, 0},

    /* 转向限幅 (MENU_CURVE) 项 */
    {"曲率限幅",          MENU_CURVE, CURVE_ITEM_LIMIT_KAPPA, 0, 0, 0, 0},
    {"角速度限幅",        MENU_CURVE, CURVE_ITEM_LIMIT_OMEGA, 0, 0, 0, 0},
    {"保存参数到Flash",   MENU_CURVE, CURVE_ITEM_SAVE,        0, 0, 0, 0},

    /* 排错速查 (MENU_GUIDE) 项 */
    {"1.高频细颤/电机响", MENU_GUIDE, GUIDE_ITEM_HF_SHAKE,    0, 0, 0, 0},
    {"2.直道1-3Hz画龙",   MENU_GUIDE, GUIDE_ITEM_WEAVE,       0, 0, 0, 0},
    {"3.沿中线一侧偏跑",  MENU_GUIDE, GUIDE_ITEM_OFFSET,      0, 0, 0, 0},
    {"4.入弯迟钝往外冲",  MENU_GUIDE, GUIDE_ITEM_UNDERSTEER,  0, 0, 0, 0},
    {"5.进弯猛扎弯心",    MENU_GUIDE, GUIDE_ITEM_OVERSTEER,   0, 0, 0, 0},
    {"6.出弯瞬间往前窜",  MENU_GUIDE, GUIDE_ITEM_EXIT_SURGE,  0, 0, 0, 0},
    {"7.切单边瞬间抖动",  MENU_GUIDE, GUIDE_ITEM_SINGLE_EDGE, 0, 0, 0, 0},
};

/* 非节点表数据：发车原因、赛段、保存状态只用于显示，不参与导航。
 * conditions[] 必须与 StartCondition 的枚举顺序一一对应。 */
static const char *const conditions[] = {
    "条件就绪,可发车",      /* START_READY */
    "请先停车或清故障",    /* START_STOP_FIRST */
    "车轮仍在转动",        /* START_MOVING */
    "正在求解数独结果",    /* START_RESULT */
    "视觉功能已关闭",      /* START_NO_VISION */
    "等待视觉握手",        /* START_NO_SESSION */
    "视觉无新帧",          /* START_NO_FRAME */
    "视觉协议错误",        /* START_VISION_ERROR */
    "等待有效赛道",        /* START_NO_ROAD */
    "等待视觉新会话"       /* START_NEW_SESSION */
};
static const char *const phases[] = {"巡线","断路","绕障","红障停","完赛","故障"};
static const char *const orbit_stages[] = {"等待寻桩", "接近", "停稳", "转向", "绕桩", "停车", "完成", "失败", "入弯"};
/* 盲盒低速环不占用四个赛道调参槽。数值和步长都以 0.01 为单位。 */
/* 盲盒菜单参数不设范围限制，上下键只受 uint16 存储上限约束。 */
static const struct {
    uint16_t initial, step, repeat;
} orbit_pid_cfg[3] = {
    {ORBIT_KP_DEFAULT_X100, 10U, 50U},
    {ORBIT_KI_DEFAULT_X100,  1U, 10U},
    {ORBIT_KD_DEFAULT_X100,  1U, 10U}
};
/* 盲盒运行参数表：下标与 Orbit.h 的 ORBIT_TUNE_* 一一对应，单位见注释。
 * 仅本次通电有效，不写 Flash；不设范围限制。 */
static const struct {
    uint16_t initial, step, repeat;
} orbit_tune_cfg[ORBIT_TUNE_COUNT] = {
    { 75U,  1U,   5U},  /* TRIGGER_DIST cm */
    { 39U,  1U,   5U},  /* LOCK cm */
    {305U,  5U,  20U},  /* STOP 0.1cm（30.5 cm，车尾完全入 90 cm 圈且不碰桩） */
    {320U, 10U,  50U},  /* PIVOT 0.1deg（32.0°） */
    {430U, 10U,  50U},  /* VMAX 0.1cm/s（43.0 cm/s） */
    {340U, 10U,  50U},  /* STEER 增益 x100（3.40） */
    {155U,  5U,  25U},  /* BRAKE 增益 x100（1.55） */
    {ORBIT_STILL_MS_DEFAULT, 50U, 200U}, /* STILL ms */
    {255U, 10U,  50U},  /* CIRCLE_V 0.1cm/s（25.5 cm/s） */
    {ORBIT_CENTER_RIGHT_SHIFT_CM_DEFAULT, 1U, 5U}, /* CENTER_RIGHT cm */
    {ORBIT_CENTER_FWD_SHIFT_CM_DEFAULT,   1U, 5U}  /* CENTER_FWD cm */
};
/* 故障记录页的简称，下标与 CAR_*_FAULT 一致。 */
static const char *const fault_names[CAR_FAULT_CODES] = {
    "无故障", "通信超时", "堵转", "方向异常", "接收异常",
    "控制周期", "控制器", "比赛故障", "超速"
};
enum { FB_NONE, FB_APPLIED, FB_STOP, FB_INVALID, FB_VISION };

static uint8_t s_linked;

/* 顶层组顺序（仅 3 项，清晰对应 发车 / 调参 / 监控；子页经多级导航栈进入）。 */
static const uint8_t s_top_groups[] = { MENU_RACE, MENU_TUNE, MENU_SENSORS };
#define MENU_TOP_GROUPS ((unsigned)(sizeof s_top_groups / sizeof s_top_groups[0]))

static int is_top_group(unsigned g)
{
    unsigned i;
    for (i = 0; i < MENU_TOP_GROUPS; i++) {
        if (s_top_groups[i] == g) return 1;
    }
    return 0;
}

/* 查询某组某项是否指向下级子菜单；返回 1 并写入 *child，否则为叶子页返回 0。 */
static int menu_child_group(unsigned group, unsigned item, uint8_t *child)
{
    uint8_t next = MENU_GROUPS;
    switch (group) {
    case MENU_RACE:
        if (item == RACE_ITEM_LAUNCH_CTRL) next = MENU_LAUNCH_CTRL;
        break;
    case MENU_TUNE:
        if (item == TUNE_ITEM_LAP1) next = MENU_TUNE_LAP1;
        else if (item == TUNE_ITEM_LAP2) next = MENU_TUNE_LAP2;
        break;
    case MENU_TUNE_LAP1:
        if (item == TUNE_LAP1_ITEM_NORMAL) next = MENU_LAP1_NORMAL;
        else if (item == TUNE_LAP1_ITEM_RING) next = MENU_LAP1_RING;
        break;
    case MENU_TUNE_LAP2:
        if (item == TUNE_LAP2_ITEM_NORMAL) next = MENU_LAP2_NORMAL;
        else if (item == TUNE_LAP2_ITEM_RING) next = MENU_LAP2_RING;
        else if (item == TUNE_LAP2_ITEM_SUDOKU) next = MENU_SUDOKU_CFG;
        break;
    case MENU_LAP1_NORMAL:
    case MENU_LAP2_NORMAL:
        if (item == NORMAL_ITEM_SPEED_PID) next = MENU_LEFT_PID;
        else if (item == NORMAL_ITEM_YAW) next = MENU_YAW;
        else if (item == NORMAL_ITEM_NAV) next = MENU_NAV;
        else if (item == NORMAL_ITEM_CURVE) next = MENU_CURVE;
        else if (item == NORMAL_ITEM_GUIDE) next = MENU_GUIDE;
        break;
    case MENU_LAP1_RING:
        if (item == RING_CFG_ITEM_PID) next = MENU_RING;
        else if (item == RING_CFG_ITEM_SPEED_PID) next = MENU_LEFT_PID;
        else if (item == RING_CFG_ITEM_CURVE) next = MENU_CURVE;
        break;
    case MENU_LAP2_RING:
        if (item == RING_CFG_ITEM_PID) next = MENU_RING_LAP2;
        else if (item == RING_CFG_ITEM_SPEED_PID) next = MENU_LEFT_PID;
        else if (item == RING_CFG_ITEM_CURVE) next = MENU_CURVE;
        break;
    default:
        break;
    }
    if (next < MENU_GROUPS) {
        if (child != NULL) *child = next;
        return 1;
    }
    return 0;
}

static void menu_push_subpage(MenuState *m, uint8_t child)
{
    if (m->nav_sp < MENU_NAV_STACK_MAX) {
        m->nav_stack[m->nav_sp++] = m->group;
    }
    m->parent = (m->nav_sp > 0U) ? m->nav_stack[m->nav_sp - 1U] : 0U;
    m->group = child;
    m->depth = 1U;
    if (child == MENU_RING || child == MENU_RING_LAP2 || child == MENU_LEFT_PID ||
        child == MENU_YAW || child == MENU_NAV || child == MENU_CURVE) {
        m->item[child] = 0U;
    }
    m->node = (uint8_t)(s_nodes[child].first + m->item[child]);
}

static void menu_pop_subpage(MenuState *m)
{
    if (m->nav_sp > 0U) {
        uint8_t prev = m->nav_stack[--m->nav_sp];
        m->group = prev;
        m->parent = (m->nav_sp > 0U) ? m->nav_stack[m->nav_sp - 1U] : 0U;
        m->depth = 1U;
        m->node = (uint8_t)(s_nodes[prev].first + m->item[prev]);
    } else {
        m->depth = 0U;
        m->parent = 0U;
        if (!is_top_group(m->group)) m->group = MENU_RACE;
        m->node = m->group;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     建立组/项环形双向链表
//-------------------------------------------------------------------------------------------------------------------
/*
 * 函数名称：menu_link
 * 函数功能：为所有组节点和项节点填写 prev/next。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：节点号固定，循环次数由表中的 count 决定，没有无界遍历。
 *           重复调用是安全的，Menu_Init() 可以用它修复被破坏的链表。
 */
static void menu_link(void)
{
    uint8_t g, i, base, count;

    /* 顶层组：4 个可见组首尾相接；闭环子页组不在这一层。 */
    for (i = 0; i < MENU_TOP_GROUPS; i++) {
        g = s_top_groups[i];
        s_nodes[g].prev = s_top_groups[(i + MENU_TOP_GROUPS - 1U) % MENU_TOP_GROUPS];
        s_nodes[g].next = s_top_groups[(i + 1U) % MENU_TOP_GROUPS];
    }
    /* 子页组自环：正常导航不会用到，坏状态也不会沿未定义链走出表。 */
    for (g = 0; g < MENU_GROUPS; g++) {
        if (!is_top_group(g)) {
            s_nodes[g].prev = g;
            s_nodes[g].next = g;
        }
    }

    /* 每个组内部：项节点首尾相接；节点范围异常时跳过，绝不越界写 */
    for (g = 0; g < MENU_GROUPS; g++) {
        base = s_nodes[g].first;
        count = s_nodes[g].count;
        if (count == 0U || (unsigned)base + count > MENU_NODE_COUNT) {
            continue;
        }
        for (i = 0; i < count; i++) {
            s_nodes[base + i].prev = (uint8_t)(base + ((i + count - 1U) % count));
            s_nodes[base + i].next = (uint8_t)(base + ((i + 1U) % count));
        }
    }
    s_linked = 1;
}

/* 第一次导航前按需建链；不依赖调用方是否先调 Menu_Init()。 */
static void menu_ensure_linked(void)
{
    if (!s_linked) {
        menu_link();
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把菜单状态夹回合法范围
//-------------------------------------------------------------------------------------------------------------------
/*
 * 函数名称：menu_sanitize
 * 函数功能：校验 depth/group/item，并据此重新算出当前节点号。
 * 参数说明：m —— 菜单状态；可为 NULL。
 * 返回参数：无。
 * 备注信息：防止外部误写 RAM、旧快照或未初始化状态把索引带到表外。
 *           item 越界时回到该组第一项；group 越界时回到 Race。
 */
static void menu_sanitize(MenuState *m)
{
    uint8_t g;

    if (m == NULL) {
        return;
    }
    if (m->depth > 2U) {
        m->depth = 0U;
    }
    if (m->group >= MENU_GROUPS) {
        m->group = MENU_RACE;
    }
    if (m->depth == 0U) {
        if (!is_top_group(m->group)) {
            m->group = MENU_RACE;              /* 子页组不能出现在顶层 */
        }
        m->nav_sp = 0U;
        m->parent = 0U;
    } else {
        if (m->nav_sp > MENU_NAV_STACK_MAX) {
            m->nav_sp = 0U;
        }
        for (g = 0; g < m->nav_sp; g++) {
            if (m->nav_stack[g] >= MENU_GROUPS) {
                m->nav_sp = 0U;
                break;
            }
        }
        m->parent = (m->nav_sp > 0U) ? m->nav_stack[m->nav_sp - 1U] : 0U;
    }
    if (m->fault_page > 1U) {
        m->fault_page = 0U;
    }
    for (g = 0; g < MENU_GROUPS; g++) {
        if (m->item[g] >= s_nodes[g].count) {
            m->item[g] = 0U;
        }
    }
    if (m->nav.ay_max_x100 == 0U) {
        Track_NavDefaults(&m->nav);
    }
    if (m->ring.rpm == 0U) {
        Track_RingDefaults(&m->ring);
    }
    if (m->ring.rpm_lap2 == 0U) {
        m->ring.rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
    }
    if (m->lap.lap1_lookahead_px == 0U || m->lap.sudoku_rpm == 0U) {
        Track_LapDefaults(&m->lap);
        if (m->race_rpm != 0U) m->lap.lap1_rpm = m->race_rpm;
        if (m->race_rpm_lap2 != 0U) m->lap.lap2_rpm = m->race_rpm_lap2;
        if (m->ring.rpm != 0U) m->lap.lap1_ring_rpm = m->ring.rpm;
        if (m->ring.rpm_lap2 != 0U) m->lap.lap2_ring_rpm = m->ring.rpm_lap2;
    }
    m->node = (m->depth == 0U) ? m->group
                               : (uint8_t)(s_nodes[m->group].first + m->item[m->group]);
    if (m->node >= MENU_NODE_COUNT) {
        m->node = m->group;
    }
}

/* 按节点号取显示文字；越界时返回 "?"，绘制不会因为坏索引越界。 */
static const char *node_name(uint8_t node)
{
    return node < MENU_NODE_COUNT ? s_nodes[node].name : "?";
}

/*
 * 函数名称：Menu_Init
 * 函数功能：把菜单复位到组页，并建立组/项环形链表。
 * 参数说明：m —— 菜单状态；NULL 时直接返回。
 * 返回参数：无。
 * 备注信息：只复位导航与编辑状态，params_status 回到 PARAMS_DEFAULTS；
 *           平台层随后按 Flash 加载结果覆盖它。
 */
void Menu_Init(MenuState *m)
{
    uint8_t i;

    if (m == NULL) {
        return;
    }
    menu_link();
    m->depth = 0U;
    m->group = MENU_RACE;
    m->parent = 0U;
    m->nav_sp = 0U;
    for (i = 0; i < MENU_NAV_STACK_MAX; i++) {
        m->nav_stack[i] = 0U;
    }
    m->node = MENU_RACE;
    for (i = 0; i < MENU_GROUPS; i++) {
        m->item[i] = 0U;
    }
    m->feedback = FB_NONE;
    m->candidate = 0U;
    m->race_armed = 0U;
    m->fault_page = 0U;
    m->race_rpm = TRACK_DEFAULT_RPM;
    m->race_rpm_lap2 = TRACK_DEFAULT_LAP2_RPM;
    m->params_status = PARAMS_DEFAULTS;
    Track_CurveDefaults(&m->curve);
    for (i = 0; i < TRACK_SLOT_COUNT; i++) {
        m->speed_pid[i][0] = PID_DEFAULT_KP;
        m->speed_pid[i][1] = PID_DEFAULT_KI;
        m->speed_pid[i][2] = PID_DEFAULT_KD;
        Track_CurveDefaults(&m->curve_slot[i]);
    }
    m->speed_pid_init = 1U;
    m->curve_slot_init = 1U;
    Track_NavDefaults(&m->nav);
    Track_NavDefaults(&m->nav_lap2);
    Track_RingDefaults(&m->ring);
    Track_RingDefaults(&m->ring_lap2);
    m->ring_lap2.rpm = TRACK_RING_LAP2_DEFAULT_RPM;
    m->yaw_enable_lap2 = 1U;
    m->yaw_kp_lap2 = TRACK_YAW_KP;
    m->yaw_ki_lap2 = TRACK_YAW_KI;
    m->yaw_lap2_configured = 1U;
    m->sudoku_stop_cm = 35U;
    m->orbit_radius_cm = 21U;
    m->orbit_enable = 1U;
    for (i = 0U; i < 3U; ++i) m->orbit_pid_x100[i] = orbit_pid_cfg[i].initial;
    for (i = 0U; i < ORBIT_TUNE_COUNT; ++i) m->orbit_tune[i] = orbit_tune_cfg[i].initial;
    m->sudoku_yaw_kp_x100 = TRACK_SUDOKU_YAW_KP_DEFAULT_X100;
    m->sudoku_yaw_ki_x100 = TRACK_SUDOKU_YAW_KI_DEFAULT_X100;
    m->sudoku_gyro_kd_x100 = TRACK_SUDOKU_GYRO_KD_DEFAULT_X100;
    Track_LapDefaults(&m->lap);
    m->curve_enable = 0U;                              /* 曲率滤波已删除，固定直通 */
}

static int is_ring_group(unsigned group)
{
    return group == MENU_RING || group == MENU_RING_LAP2;
}

/* 根据当前组与导航栈判断正在编辑的四态参数槽（一圈常态/一圈环岛/二圈常态/二圈环岛）。 */
static uint8_t menu_active_slot(const MenuState *m)
{
    unsigned i;
    if (m == NULL) return TRACK_SLOT_LAP1_NORMAL;
    if (m->group == MENU_RING || m->group == MENU_LAP1_RING) return TRACK_SLOT_LAP1_RING;
    if (m->group == MENU_RING_LAP2 || m->group == MENU_LAP2_RING) return TRACK_SLOT_LAP2_RING;
    if (m->group == MENU_LAP2_NORMAL) return TRACK_SLOT_LAP2_NORMAL;
    if (m->group == MENU_LAP1_NORMAL) return TRACK_SLOT_LAP1_NORMAL;
    for (i = m->nav_sp; i > 0U; --i) {
        uint8_t g = m->nav_stack[i - 1U];
        if (g == MENU_LAP1_RING)   return TRACK_SLOT_LAP1_RING;
        if (g == MENU_LAP2_NORMAL) return TRACK_SLOT_LAP2_NORMAL;
        if (g == MENU_LAP2_RING)   return TRACK_SLOT_LAP2_RING;
        if (g == MENU_LAP1_NORMAL) return TRACK_SLOT_LAP1_NORMAL;
    }
    if (m->parent == MENU_LAP1_RING)   return TRACK_SLOT_LAP1_RING;
    if (m->parent == MENU_LAP2_NORMAL) return TRACK_SLOT_LAP2_NORMAL;
    if (m->parent == MENU_LAP2_RING)   return TRACK_SLOT_LAP2_RING;
    return TRACK_SLOT_LAP1_NORMAL;
}

static uint8_t menu_active_lap(const MenuState *m)
{
    return (menu_active_slot(m) >= TRACK_SLOT_LAP2_NORMAL) ? 1U : 0U;
}

/* 视觉功能是否编译进固件：关闭视觉时不允许“预备”，也不能发车。 */
static int vision_compiled(void)
{
#if BOARD_VISION_ENABLE
    return 1;
#else
    return 0;
#endif
}

/* 发车转速夹紧与步进；口径与 Track_Fsm 的 TRACK_* 宏保持一致。 */
static uint16_t clamp_rpm(unsigned rpm)
{
    unsigned hi = (unsigned)TRACK_MAX_RPM;

    if ((float)hi > BOARD_RPM_LIMIT) hi = (unsigned)BOARD_RPM_LIMIT;
    if (rpm < TRACK_MIN_RPM) return (uint16_t)TRACK_MIN_RPM;
    if (rpm > hi) return (uint16_t)hi;
    return (uint16_t)rpm;
}

static uint16_t step_rpm(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned hi = (unsigned)TRACK_MAX_RPM;
    unsigned step = key_type == KEY_EVENT_REPEAT ? TRACK_RPM_STEP_COARSE : TRACK_RPM_STEP_FINE;

    if ((float)hi > BOARD_RPM_LIMIT) hi = (unsigned)BOARD_RPM_LIMIT;
    current = clamp_rpm(current);
    if (key_id == KEY_UP) {
        return (uint16_t)(current + step > hi ? hi : current + step);
    }
    return (uint16_t)(current < TRACK_MIN_RPM + step ? TRACK_MIN_RPM : current - step);
}

static uint16_t clamp_gap_rpm(unsigned rpm)
{
    if (rpm < TRACK_MIN_RPM) return 0U;
    return clamp_rpm(rpm);
}

static uint16_t step_gap_rpm(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned hi = (unsigned)TRACK_MAX_RPM;
    unsigned step = key_type == KEY_EVENT_REPEAT ? TRACK_RPM_STEP_COARSE : TRACK_RPM_STEP_FINE;

    if ((float)hi > BOARD_RPM_LIMIT) hi = (unsigned)BOARD_RPM_LIMIT;
    current = clamp_gap_rpm(current);
    if (key_id == KEY_UP) {
        if (current == 0U) {
            return (uint16_t)(TRACK_GAP_FIRST_STEP_RPM <= hi ? TRACK_GAP_FIRST_STEP_RPM : hi);
        }
        return (uint16_t)(current + step > hi ? hi : current + step);
    }
    if (current == 0U || current < TRACK_MIN_RPM + step) {
        return 0U;
    }
    return (uint16_t)(current - step);
}

static uint16_t clamp_diff_pct(unsigned pct)
{
    if (pct > TRACK_DIFF_MAX_PCT) return (uint16_t)TRACK_DIFF_MAX_PCT;
    return (uint16_t)pct;
}

static uint16_t step_diff_pct(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned step = (key_type == KEY_EVENT_REPEAT) ? 10U : 2U; /* 单按 ±0.02，连发 ±0.10 */
    current = clamp_diff_pct(current);
    if (key_id == KEY_UP) {
        return (uint16_t)(current + step > TRACK_DIFF_MAX_PCT ? TRACK_DIFF_MAX_PCT : current + step);
    }
    return (uint16_t)(current < step ? 0U : current - step);
}

static uint16_t clamp_yellow_offset_cm(unsigned cm)
{
    if (cm < TRACK_YELLOW_OFFSET_MIN_CM) return (uint16_t)TRACK_YELLOW_OFFSET_MIN_CM;
    if (cm > TRACK_YELLOW_OFFSET_MAX_CM) return (uint16_t)TRACK_YELLOW_OFFSET_MAX_CM;
    return (uint16_t)cm;
}

static uint16_t step_yellow_offset_cm(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned step = (key_type == KEY_EVENT_REPEAT)
                  ? TRACK_YELLOW_OFFSET_REPEAT_CM : TRACK_YELLOW_OFFSET_STEP_CM;
    current = clamp_yellow_offset_cm(current ? current : TRACK_YELLOW_OFFSET_DEFAULT_CM);
    if (key_id == KEY_UP) {
        return (uint16_t)(current + step > TRACK_YELLOW_OFFSET_MAX_CM
                        ? TRACK_YELLOW_OFFSET_MAX_CM : current + step);
    }
    return (uint16_t)(current < TRACK_YELLOW_OFFSET_MIN_CM + step
                    ? TRACK_YELLOW_OFFSET_MIN_CM : current - step);
}

static uint16_t clamp_gap_out_accel_x100(unsigned acc)
{
    if (acc < TRACK_GAP_OUT_ACCEL_MIN_X100) return (uint16_t)TRACK_GAP_OUT_ACCEL_MIN_X100;
    if (acc > TRACK_GAP_OUT_ACCEL_MAX_X100) return (uint16_t)TRACK_GAP_OUT_ACCEL_MAX_X100;
    return (uint16_t)((acc / TRACK_GAP_OUT_ACCEL_STEP_X100) * TRACK_GAP_OUT_ACCEL_STEP_X100);
}

static uint16_t step_gap_out_accel_x100(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned step = (key_type == KEY_EVENT_REPEAT)
                  ? TRACK_GAP_OUT_ACCEL_REPEAT_X100 : TRACK_GAP_OUT_ACCEL_STEP_X100;
    current = clamp_gap_out_accel_x100(current ? current : TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
    if (key_id == KEY_UP) {
        return (uint16_t)(current + step > TRACK_GAP_OUT_ACCEL_MAX_X100
                        ? TRACK_GAP_OUT_ACCEL_MAX_X100 : current + step);
    }
    return (uint16_t)(current < TRACK_GAP_OUT_ACCEL_MIN_X100 + step
                    ? TRACK_GAP_OUT_ACCEL_MIN_X100 : current - step);
}

static uint16_t clamp_ring_out_accel_x100(unsigned acc)
{
    if (acc < TRACK_RING_OUT_ACCEL_MIN_X100) return (uint16_t)TRACK_RING_OUT_ACCEL_MIN_X100;
    if (acc > TRACK_RING_OUT_ACCEL_MAX_X100) return (uint16_t)TRACK_RING_OUT_ACCEL_MAX_X100;
    return (uint16_t)((acc / TRACK_RING_OUT_ACCEL_STEP_X100) * TRACK_RING_OUT_ACCEL_STEP_X100);
}

static uint16_t step_ring_out_accel_x100(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned step = (key_type == KEY_EVENT_REPEAT)
                  ? TRACK_RING_OUT_ACCEL_REPEAT_X100 : TRACK_RING_OUT_ACCEL_STEP_X100;
    current = clamp_ring_out_accel_x100(current ? current : TRACK_RING_OUT_ACCEL_DEFAULT_X100);
    if (key_id == KEY_UP) {
        return (uint16_t)(current + step > TRACK_RING_OUT_ACCEL_MAX_X100
                        ? TRACK_RING_OUT_ACCEL_MAX_X100 : current + step);
    }
    return (uint16_t)(current < TRACK_RING_OUT_ACCEL_MIN_X100 + step
                    ? TRACK_RING_OUT_ACCEL_MIN_X100 : current - step);
}

static uint16_t clamp_sudoku_entry_back_cm(unsigned cm)
{
    if (cm > TRACK_SUDOKU_ENTRY_BACK_MAX_CM) cm = TRACK_SUDOKU_ENTRY_BACK_MAX_CM;
    return (uint16_t)((cm / TRACK_SUDOKU_ENTRY_BACK_STEP_CM) * TRACK_SUDOKU_ENTRY_BACK_STEP_CM);
}

static uint16_t step_sudoku_entry_back_cm(unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned step = (key_type == KEY_EVENT_REPEAT)
                  ? TRACK_SUDOKU_ENTRY_BACK_REPEAT_CM : TRACK_SUDOKU_ENTRY_BACK_STEP_CM;
    current = clamp_sudoku_entry_back_cm(current);
    if (key_id == KEY_UP) {
        return (uint16_t)(current + step > TRACK_SUDOKU_ENTRY_BACK_MAX_CM
                        ? TRACK_SUDOKU_ENTRY_BACK_MAX_CM : current + step);
    }
    return (uint16_t)(current < step ? 0U : current - step);
}

static uint16_t clamp_lookahead(unsigned px, unsigned max_px)
{
    unsigned hi = (max_px >= TRACK_LOOKAHEAD_MIN_PX && max_px <= TRACK_LOOKAHEAD_MAX_PX)
                ? max_px : TRACK_LOOKAHEAD_MAX_PX;
    if (px < TRACK_LOOKAHEAD_MIN_PX) return (uint16_t)TRACK_LOOKAHEAD_MIN_PX;
    if (px > hi) return (uint16_t)hi;
    return (uint16_t)px;
}

static uint16_t step_lookahead(unsigned current, unsigned max_px, uint8_t key_id, uint8_t key_type)
{
    unsigned hi = (max_px >= TRACK_LOOKAHEAD_MIN_PX && max_px <= TRACK_LOOKAHEAD_MAX_PX)
                ? max_px : TRACK_LOOKAHEAD_MAX_PX;
    unsigned step = key_type == KEY_EVENT_REPEAT ? TRACK_LOOKAHEAD_STEP_COARSE : TRACK_LOOKAHEAD_STEP_FINE;

    current = clamp_lookahead(current, hi);
    if (key_id == KEY_UP) {
        if (current < step && step <= hi) return (uint16_t)step;
        return (uint16_t)(current + step > hi ? hi : current + step);
    }
    return (uint16_t)(current < TRACK_LOOKAHEAD_MIN_PX + step ? TRACK_LOOKAHEAD_MIN_PX : current - step);
}

/* 只有左右轮 PID 组使用 3 增益 + 保存页的布局；曲率组编号更大但语义不同。 */
static int is_pid_group(unsigned group)
{
    return group == MENU_LEFT_PID || group == MENU_RIGHT_PID;
}

/*
 * 偏航率环有效值：命令 9 或菜单写过就用 RAM 值，否则回退到 Track_Fsm.h
 * 的编译默认值。菜单显示和编辑都走这一处，避免显示 0/0 与实际发车默认值
 * 不一致。
 */
static void yaw_current(const Car_Core *c, float *kp, float *ki, uint8_t *enable)
{
    if (c != NULL && c->yaw_configured) {
        *kp = c->yaw_kp;
        *ki = c->yaw_ki;
        *enable = c->yaw_enable;
    } else {
        *kp = TRACK_YAW_KP;
        *ki = TRACK_YAW_KI;
        *enable = 1U;
    }
}

void Menu_GetYawForLap(const MenuState *m, const Car_Core *car, uint8_t lap2,
                       uint8_t *enable, float *kp, float *ki)
{
    if (lap2) {
        if (m != NULL && m->yaw_lap2_configured) {
            if (enable) *enable = m->yaw_enable_lap2 ? 1U : 0U;
            if (kp) *kp = m->yaw_kp_lap2;
            if (ki) *ki = m->yaw_ki_lap2;
            return;
        }
        if (enable) *enable = 1U;
        if (kp) *kp = TRACK_YAW_KP;
        if (ki) *ki = TRACK_YAW_KI;
        return;
    }
    {
        float k_p, k_i;
        uint8_t en;
        yaw_current(car, &k_p, &k_i, &en);
        if (enable) *enable = en;
        if (kp) *kp = k_p;
        if (ki) *ki = k_i;
    }
}

void Menu_GetSudokuPid(const MenuState *m, uint32_t *kp_x100, uint16_t *ki_x100, uint32_t *kd_x100)
{
    if (kp_x100) *kp_x100 = m ? m->sudoku_yaw_kp_x100 : TRACK_SUDOKU_YAW_KP_DEFAULT_X100;
    if (ki_x100) *ki_x100 = m ? m->sudoku_yaw_ki_x100 : TRACK_SUDOKU_YAW_KI_DEFAULT_X100;
    if (kd_x100) *kd_x100 = m ? m->sudoku_gyro_kd_x100 : TRACK_SUDOKU_GYRO_KD_DEFAULT_X100;
}

static int orbit_tune_initialized(const MenuState *m)
{
    return m != NULL &&
           (m->orbit_tune[ORBIT_TUNE_TRIGGER_DIST] != 0U ||
            m->orbit_tune[ORBIT_TUNE_LOCK] != 0U ||
            m->orbit_tune[ORBIT_TUNE_STOP] != 0U ||
            m->orbit_tune[ORBIT_TUNE_VMAX] != 0U);
}

void Menu_GetOrbitParams(const MenuState *m, OrbitParams *out)
{
    uint16_t v[ORBIT_TUNE_COUNT];
    unsigned i;
    const float deg01_to_rad = 3.14159265f / 1800.0f;
    const int init_ok = orbit_tune_initialized(m);

    if (!out) return;
    Orbit_ParamsDefaults(out);
    for (i = 0U; i < ORBIT_TUNE_COUNT; ++i)
        v[i] = (init_ok && (m->orbit_tune[i] || i == ORBIT_TUNE_CENTER_RIGHT ||
                            i == ORBIT_TUNE_CENTER_FWD || i == ORBIT_TUNE_STILL))
             ? m->orbit_tune[i] : orbit_tune_cfg[i].initial;
    out->trigger_dist_m = (float)v[ORBIT_TUNE_TRIGGER_DIST] * 0.01f;
    out->lock_m = (float)v[ORBIT_TUNE_LOCK] * 0.01f;
    out->stop_m = (float)v[ORBIT_TUNE_STOP] * 0.001f;
    out->pivot_rad = (float)v[ORBIT_TUNE_PIVOT] * deg01_to_rad;
    out->approach_vmax = (float)v[ORBIT_TUNE_VMAX] * 0.001f;
    out->approach_steer_gain = (float)v[ORBIT_TUNE_STEER] * 0.01f;
    out->approach_brake_gain = (float)v[ORBIT_TUNE_BRAKE] * 0.01f;
    out->still_ms = v[ORBIT_TUNE_STILL];
    out->circle_vmax = (float)v[ORBIT_TUNE_CIRCLE_V] * 0.001f;
    out->center_right_shift_m = (float)v[ORBIT_TUNE_CENTER_RIGHT] * 0.01f;
    out->center_fwd_shift_m = (float)v[ORBIT_TUNE_CENTER_FWD] * 0.01f;
}

static TrackNavParams nav_effective_lap(const MenuState *m, uint8_t lap2)
{
    TrackNavParams n;

    if (m != NULL) {
        const TrackNavParams *src = lap2 ? &m->nav_lap2 : &m->nav;
        if (src->ay_max_x100 != 0U) {
            return *src;
        }
    }
    Track_NavDefaults(&n);
    return n;
}

static TrackNavParams nav_effective(const MenuState *m)
{
    return nav_effective_lap(m, menu_active_lap(m));
}

void Menu_GetNavForLap(const MenuState *m, uint8_t lap2, TrackNavParams *out)
{
    if (out == NULL) return;
    *out = nav_effective_lap(m, lap2);
}

static TrackRingParams ring_effective_lap(const MenuState *m, uint8_t lap2)
{
    TrackRingParams rp;

    if (m != NULL) {
        const TrackRingParams *src = lap2 ? &m->ring_lap2 : &m->ring;
        if (src->rpm != 0U) {
            rp = *src;
            if (rp.rpm_lap2 == 0U) rp.rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
            return rp;
        }
    }
    Track_RingDefaults(&rp);
    if (lap2) {
        rp.rpm = TRACK_RING_LAP2_DEFAULT_RPM;
        rp.rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
    }
    return rp;
}

static TrackRingParams ring_effective(const MenuState *m)
{
    return ring_effective_lap(m, menu_active_lap(m));
}

void Menu_GetRingForLap(const MenuState *m, uint8_t lap2, TrackRingParams *out)
{
    if (out == NULL) return;
    *out = ring_effective_lap(m, lap2);
}

static TrackCurveParams curve_effective_slot(const MenuState *m, uint8_t slot)
{
    TrackCurveParams c;

    if (slot >= TRACK_SLOT_COUNT) slot = TRACK_SLOT_LAP1_NORMAL;
    if (m != NULL) {
        if (slot == TRACK_SLOT_LAP1_NORMAL) {
            if (m->curve.curve_limit_milli >= TRACK_CURVE_LIMIT_MIN_MILLI &&
                m->curve.omega_limit_milli >= TRACK_OMEGA_LIMIT_MIN_MILLI) {
                return m->curve;
            }
        }
        if (m->curve_slot_init &&
            m->curve_slot[slot].curve_limit_milli >= TRACK_CURVE_LIMIT_MIN_MILLI &&
            m->curve_slot[slot].omega_limit_milli >= TRACK_OMEGA_LIMIT_MIN_MILLI) {
            return m->curve_slot[slot];
        }
        if (m->curve.curve_limit_milli >= TRACK_CURVE_LIMIT_MIN_MILLI &&
            m->curve.omega_limit_milli >= TRACK_OMEGA_LIMIT_MIN_MILLI) {
            return m->curve;
        }
    }
    Track_CurveDefaults(&c);
    return c;
}

void Menu_GetCurveSlots(const MenuState *m, TrackCurveParams out[TRACK_SLOT_COUNT])
{
    unsigned s;
    if (out == NULL) return;
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
        out[s] = curve_effective_slot(m, (uint8_t)s);
    }
}

void Menu_GetSpeedPid(const MenuState *m, const Car_Core *car, uint8_t slot, float out_pid[3])
{
    if (out_pid == NULL) return;
    if (slot >= TRACK_SLOT_COUNT) slot = TRACK_SLOT_LAP1_NORMAL;
    if (slot == TRACK_SLOT_LAP1_NORMAL && car != NULL && car->motion != CAR_MOTION_RACE) {
        out_pid[0] = car->pid_speed[0].kp;
        out_pid[1] = car->pid_speed[0].ki;
        out_pid[2] = car->pid_speed[0].kd;
        return;
    }
    if (m != NULL && m->speed_pid_init) {
        out_pid[0] = m->speed_pid[slot][0];
        out_pid[1] = m->speed_pid[slot][1];
        out_pid[2] = m->speed_pid[slot][2];
        return;
    }
    if (car != NULL) {
        out_pid[0] = car->pid_speed[0].kp;
        out_pid[1] = car->pid_speed[0].ki;
        out_pid[2] = car->pid_speed[0].kd;
        return;
    }
    out_pid[0] = PID_DEFAULT_KP;
    out_pid[1] = PID_DEFAULT_KI;
    out_pid[2] = PID_DEFAULT_KD;
}

void Menu_LoadParams(MenuState *m, const CarParams *params)
{
    unsigned s;
    if (m == NULL || params == NULL) return;
    m->curve = params->curve;
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
        m->curve_slot[s] = params->curve_slot[s];
        m->speed_pid[s][0] = params->speed_pid[s][0];
        m->speed_pid[s][1] = params->speed_pid[s][1];
        m->speed_pid[s][2] = params->speed_pid[s][2];
    }
    m->speed_pid[TRACK_SLOT_LAP1_NORMAL][0] = params->gain[0][0];
    m->speed_pid[TRACK_SLOT_LAP1_NORMAL][1] = params->gain[0][1];
    m->speed_pid[TRACK_SLOT_LAP1_NORMAL][2] = params->gain[0][2];
    m->speed_pid_init = 1U;
    m->curve_slot[TRACK_SLOT_LAP1_NORMAL] = params->curve;
    m->curve_slot_init = 1U;
    m->curve_enable = params->curve_enable;
    m->nav = params->nav;
    m->nav_lap2 = params->nav_lap2;
    m->yaw_enable_lap2 = params->yaw_enable_lap2 ? 1U : 0U;
    m->yaw_kp_lap2 = params->yaw_kp_lap2;
    m->yaw_ki_lap2 = params->yaw_ki_lap2;
    m->yaw_lap2_configured = 1U;
    m->ring = params->ring_lap[0];
    m->ring_lap2 = params->ring_lap[1];
    m->lap = params->lap;
    m->race_rpm = params->lap.lap1_rpm;
    m->race_rpm_lap2 = params->lap.lap2_rpm;
    m->ring.rpm = params->lap.lap1_ring_rpm;
    m->ring.rpm_lap2 = params->lap.lap2_ring_rpm;
    m->ring_lap2.rpm = params->lap.lap2_ring_rpm;
    m->ring_lap2.rpm_lap2 = params->lap.lap2_ring_rpm;
}

void Menu_FillParams(const MenuState *m, const Car_Core *car, CarParams *out)
{
    unsigned s;
    if (out == NULL) return;
    if (car != NULL) {
        CarParams_Capture(car, out);
    } else {
        CarParams_InitDefaults(out);
    }
    if (m == NULL) return;
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
        Menu_GetSpeedPid(m, car, (uint8_t)s, out->speed_pid[s]);
        out->curve_slot[s] = curve_effective_slot(m, (uint8_t)s);
    }
    if (car != NULL && car->motion == CAR_MOTION_RACE) {
        out->gain[0][0] = out->speed_pid[0][0];
        out->gain[0][1] = out->speed_pid[0][1];
        out->gain[0][2] = out->speed_pid[0][2];
        out->gain[1][0] = out->speed_pid[0][0];
        out->gain[1][1] = out->speed_pid[0][1];
        out->gain[1][2] = out->speed_pid[0][2];
    } else {
        out->speed_pid[0][0] = out->gain[0][0];
        out->speed_pid[0][1] = out->gain[0][1];
        out->speed_pid[0][2] = out->gain[0][2];
    }
    out->curve = out->curve_slot[TRACK_SLOT_LAP1_NORMAL];
    out->curve_enable = m->curve_enable;
    out->nav = nav_effective_lap(m, 0U);
    out->nav_lap2 = nav_effective_lap(m, 1U);
    Menu_GetYawForLap(m, car, 1U, &out->yaw_enable_lap2, &out->yaw_kp_lap2, &out->yaw_ki_lap2);
    out->ring_lap[0] = ring_effective_lap(m, 0U);
    out->ring_lap[1] = ring_effective_lap(m, 1U);
    Menu_GetLapProfile(m, &out->lap);
    out->ring_lap[0].rpm = out->lap.lap1_ring_rpm;
    out->ring_lap[0].rpm_lap2 = out->lap.lap2_ring_rpm;
    out->ring_lap[1].rpm = out->lap.lap2_ring_rpm;
    out->ring_lap[1].rpm_lap2 = out->lap.lap2_ring_rpm;
}

static unsigned ring_value(const TrackRingParams *rp, unsigned item)
{
    switch (item) {
    case RING_ITEM_YAW_KP:   return rp->yaw_kp_x100;
    case RING_ITEM_YAW_KI:   return rp->yaw_ki_x100;
    case RING_ITEM_YAW_KD:   return rp->gyro_kd_x100;
    case RING_ITEM_K_PSI:    return rp->k_psi_x100;
    case RING_ITEM_K_Y:      return rp->k_y_x100;
    default:                 return 0U;
    }
}

/* 无上限 Kp 步进：单按固定 0.10（精细可调），长按连发按当前数量级自动加速。 */
static unsigned kp_step_amount(unsigned current, uint8_t key_type)
{
    if (key_type != KEY_EVENT_REPEAT) return 10U;
    if (current < 2000U) return 50U;
    if (current < 10000U) return 200U;
    if (current < 100000U) return 1000U;
    return 5000U;
}

/* 陀螺微分阻尼 Kd（0..10000.00）自适应步进：低段保持 ±1/±5 精细可调，高段加速便于快速调至数千。 */
static unsigned kd_step_amount(unsigned current, uint8_t key_type)
{
    if (current < 10000U)  return (key_type == KEY_EVENT_REPEAT) ? 500U   : 100U;
    if (current < 100000U) return (key_type == KEY_EVENT_REPEAT) ? 5000U  : 1000U;
    return (key_type == KEY_EVENT_REPEAT) ? 20000U : 5000U;
}

static unsigned ring_step(unsigned item, unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned max, step;

    if (item == RING_ITEM_YAW_KP || item == RING_ITEM_K_PSI) {
        max = ~0U;
        step = kp_step_amount(current, key_type);
    } else if (item == RING_ITEM_YAW_KI) {
        max = 50000U;
        step = key_type == KEY_EVENT_REPEAT ? 10U : 1U;
    } else if (item == RING_ITEM_YAW_KD) {
        max = TRACK_GYRO_KD_MAX_X100;
        step = kd_step_amount(current, key_type);
    } else {
        max = 1500U;
        step = key_type == KEY_EVENT_REPEAT ? 50U : 10U;
    }
    if (key_id == KEY_UP) {
        return current > max - step ? max : current + step;
    }
    return current < step ? 0U : current - step;
}

static uint8_t ring_apply(MenuState *m, Car_Core *car, unsigned item, unsigned candidate)
{
    uint8_t lap2 = menu_active_lap(m);
    TrackRingParams *dst = lap2 ? &m->ring_lap2 : &m->ring;

    if (car->state != CAR_STOP) {
        return FB_STOP;
    }
    if (dst->rpm == 0U) {
        Track_RingDefaults(dst);
        if (lap2) {
            dst->rpm = TRACK_RING_LAP2_DEFAULT_RPM;
            dst->rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
        }
    }
    switch (item) {
    case RING_ITEM_YAW_KP:
        dst->yaw_kp_x100 = (uint32_t)candidate;
        return FB_APPLIED;
    case RING_ITEM_YAW_KI:
        if (candidate > 50000U) return FB_INVALID;
        dst->yaw_ki_x100 = (uint16_t)candidate;
        return FB_APPLIED;
    case RING_ITEM_YAW_KD:
        if (candidate > TRACK_GYRO_KD_MAX_X100) return FB_INVALID;
        dst->gyro_kd_x100 = (uint32_t)candidate;
        return FB_APPLIED;
    case RING_ITEM_K_PSI:
        dst->k_psi_x100 = (uint32_t)candidate;
        return FB_APPLIED;
    case RING_ITEM_K_Y:
        if (candidate > 1500U) return FB_INVALID;
        dst->k_y_x100 = (uint16_t)candidate;
        return FB_APPLIED;
    default:
        return FB_INVALID;
    }
}

static int orbit_tune_index(unsigned item)
{
    if (item < SUDOKU_ITEM_ORBIT_TRIGGER_DIST || item > SUDOKU_ITEM_ORBIT_CENTER_FWD) return -1;
    return (int)(item - SUDOKU_ITEM_ORBIT_TRIGGER_DIST);
}

static int sudoku_runtime_item(unsigned group, unsigned item)
{
    return group == MENU_SUDOKU_CFG && item >= SUDOKU_ITEM_YAW_KP &&
           item <= SUDOKU_ITEM_ORBIT_CENTER_FWD;
}

static int orbit_pid_item(unsigned item)
{
    return item >= SUDOKU_ITEM_ORBIT_KP && item <= SUDOKU_ITEM_ORBIT_KD;
}

static unsigned sudoku_runtime_value(const MenuState *m, unsigned item)
{
    int ti = orbit_tune_index(item);
    if (ti >= 0) {
        unsigned k = (unsigned)ti;
        if (orbit_tune_initialized(m) &&
            (m->orbit_tune[k] || k == ORBIT_TUNE_CENTER_RIGHT ||
             k == ORBIT_TUNE_CENTER_FWD || k == ORBIT_TUNE_STILL))
            return m->orbit_tune[k];
        return orbit_tune_cfg[k].initial;
    }
    if (item == SUDOKU_ITEM_STOP_CM) return m ? m->sudoku_stop_cm : 35U;
    if (item == SUDOKU_ITEM_ORBIT_RADIUS) return m ? m->orbit_radius_cm : 21U;
    if (item == SUDOKU_ITEM_ORBIT_ENABLE) return m ? m->orbit_enable : 1U;
    if (orbit_pid_item(item)) {
        unsigned i = item - SUDOKU_ITEM_ORBIT_KP;
        return m ? m->orbit_pid_x100[i] : orbit_pid_cfg[i].initial;
    }
    if (item == SUDOKU_ITEM_YAW_KP) return m ? m->sudoku_yaw_kp_x100 : TRACK_SUDOKU_YAW_KP_DEFAULT_X100;
    if (item == SUDOKU_ITEM_YAW_KI) return m ? m->sudoku_yaw_ki_x100 : TRACK_SUDOKU_YAW_KI_DEFAULT_X100;
    return m ? m->sudoku_gyro_kd_x100 : TRACK_SUDOKU_GYRO_KD_DEFAULT_X100;
}

static unsigned sudoku_runtime_step(unsigned item, unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned max, step, min = 0U;
    int ti = orbit_tune_index(item);
    if (item == SUDOKU_ITEM_ORBIT_ENABLE) return key_id == KEY_UP ? 1U : 0U;
    if (ti >= 0) {
        unsigned k = (unsigned)ti;
        max = 0xFFFFU;
        step = key_type == KEY_EVENT_REPEAT ? orbit_tune_cfg[k].repeat : orbit_tune_cfg[k].step;
    } else if (item == SUDOKU_ITEM_STOP_CM) {
        min = 15U; max = 65U; step = 5U;
    } else if (item == SUDOKU_ITEM_ORBIT_RADIUS) {
        max = 0xFFFFU; step = 1U;
    } else if (orbit_pid_item(item)) {
        unsigned i = item - SUDOKU_ITEM_ORBIT_KP;
        max = 0xFFFFU;
        step = key_type == KEY_EVENT_REPEAT ? orbit_pid_cfg[i].repeat : orbit_pid_cfg[i].step;
    } else if (item == SUDOKU_ITEM_YAW_KP) {
        max = ~0U;
        step = kp_step_amount(current, key_type);
    } else if (item == SUDOKU_ITEM_YAW_KI) {
        max = 50000U;
        step = key_type == KEY_EVENT_REPEAT ? 10U : 1U;
    } else {
        max = TRACK_GYRO_KD_MAX_X100;
        step = kd_step_amount(current, key_type);
    }
    if (key_id == KEY_UP) return current > max - step ? max : current + step;
    return current < min + step ? min : current - step;
}

static uint8_t sudoku_runtime_apply(MenuState *m, Car_Core *car, unsigned item, unsigned candidate)
{
    int ti = orbit_tune_index(item);
    if (car->state != CAR_STOP) return FB_STOP;
    if (ti >= 0) {
        unsigned k = (unsigned)ti;
        if (m->race_armed || !(fabsf(car->speed[0]) < 2.f && fabsf(car->speed[1]) < 2.f)) return FB_STOP;
        if (candidate > 0xFFFFU) return FB_INVALID;
        m->orbit_tune[k] = (uint16_t)candidate;
    } else if (item == SUDOKU_ITEM_YAW_KP) {
        m->sudoku_yaw_kp_x100 = candidate;
    } else if (item == SUDOKU_ITEM_YAW_KI) {
        if (candidate > 50000U) return FB_INVALID;
        m->sudoku_yaw_ki_x100 = (uint16_t)candidate;
    } else if (item == SUDOKU_ITEM_YAW_KD) {
        if (candidate > TRACK_GYRO_KD_MAX_X100) return FB_INVALID;
        m->sudoku_gyro_kd_x100 = candidate;
    } else if (item == SUDOKU_ITEM_STOP_CM && candidate >= 15U && candidate <= 65U && candidate % 5U == 0U) {
        m->sudoku_stop_cm = (uint16_t)candidate;
    } else if (item == SUDOKU_ITEM_ORBIT_RADIUS && candidate <= 0xFFFFU) {
        m->orbit_radius_cm = (uint16_t)candidate;
    } else if (item == SUDOKU_ITEM_ORBIT_ENABLE && candidate <= 1U) {
        m->orbit_enable = (uint8_t)candidate;
    } else if (orbit_pid_item(item)) {
        unsigned i = item - SUDOKU_ITEM_ORBIT_KP;
        if (m->race_armed || !(fabsf(car->speed[0]) < 2.f && fabsf(car->speed[1]) < 2.f)) return FB_STOP;
        if (candidate > 0xFFFFU) return FB_INVALID;
        m->orbit_pid_x100[i] = (uint16_t)candidate;
    } else {
        return FB_INVALID;
    }
    m->candidate = candidate;
    return FB_APPLIED;
}

void Menu_GetLapProfile(const MenuState *m, TrackLapProfile *out)
{
    TrackLapProfile lp;

    if (out == NULL) return;
    Track_LapDefaults(&lp);
    if (m != NULL) {
        if (m->lap.lap1_lookahead_px != 0U && m->lap.sudoku_rpm != 0U) {
            lp = m->lap;
        }
        if (m->race_rpm != 0U) lp.lap1_rpm = m->race_rpm;
        if (m->race_rpm_lap2 != 0U) lp.lap2_rpm = m->race_rpm_lap2;
        if (m->ring.rpm != 0U) lp.lap1_ring_rpm = m->ring.rpm;
        if (m->ring.rpm_lap2 != 0U) lp.lap2_ring_rpm = m->ring.rpm_lap2;
    }
    lp.lap1_rpm               = clamp_rpm(lp.lap1_rpm);
    lp.lap1_lookahead_px      = clamp_lookahead(lp.lap1_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    lp.lap1_ring_rpm          = clamp_rpm(lp.lap1_ring_rpm);
    lp.lap1_ring_lookahead_px = clamp_lookahead(lp.lap1_ring_lookahead_px, TRACK_RING_LOOKAHEAD_MAX_PX);
    lp.lap2_rpm               = clamp_rpm(lp.lap2_rpm);
    lp.lap2_lookahead_px      = clamp_lookahead(lp.lap2_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    lp.lap2_ring_rpm          = clamp_rpm(lp.lap2_ring_rpm);
    lp.lap2_ring_lookahead_px = clamp_lookahead(lp.lap2_ring_lookahead_px, TRACK_RING_LOOKAHEAD_MAX_PX);
    lp.sudoku_rpm             = clamp_rpm(lp.sudoku_rpm);
    lp.sudoku_lookahead_px    = clamp_lookahead(lp.sudoku_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    lp.sudoku_entry_back_cm   = clamp_sudoku_entry_back_cm(lp.sudoku_entry_back_cm);
    lp.yellow_rpm             = clamp_rpm(lp.yellow_rpm >= TRACK_MIN_RPM ? lp.yellow_rpm : TRACK_YELLOW_DEFAULT_RPM);
    lp.yellow_offset_cm       = clamp_yellow_offset_cm(lp.yellow_offset_cm ? lp.yellow_offset_cm : TRACK_YELLOW_OFFSET_DEFAULT_CM);
    lp.gap_rpm                = clamp_gap_rpm(lp.gap_rpm);
    lp.gap_out_accel_x100     = clamp_gap_out_accel_x100(lp.gap_out_accel_x100 ? lp.gap_out_accel_x100 : TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
    lp.ring_out_accel_x100    = clamp_ring_out_accel_x100(lp.ring_out_accel_x100 ? lp.ring_out_accel_x100 : TRACK_RING_OUT_ACCEL_DEFAULT_X100);
    lp.diff_out_pct           = clamp_diff_pct(lp.diff_out_pct);
    lp.diff_in_pct            = clamp_diff_pct(lp.diff_in_pct);
    if (lp.diff_out_pct == 0U && lp.diff_in_pct == 0U) {
        lp.diff_out_pct = TRACK_DIFF_DEFAULT_PCT;
        lp.diff_in_pct  = TRACK_DIFF_DEFAULT_PCT;
    }
    *out = lp;
}

/* 统一映射“发车控制 / 一二圈常态 / 一二圈环岛 / 数独”共用的 15 个轮速/预瞄/差速/黄障字段，保证单一数据源零偏差。 */
typedef enum {
    LAP_PARAM_NONE = 0,
    LAP_PARAM_LAP1_RPM,
    LAP_PARAM_LAP1_LA,
    LAP_PARAM_LAP1_RING_RPM,
    LAP_PARAM_LAP1_RING_LA,
    LAP_PARAM_LAP2_RPM,
    LAP_PARAM_LAP2_LA,
    LAP_PARAM_LAP2_RING_RPM,
    LAP_PARAM_LAP2_RING_LA,
    LAP_PARAM_SUDOKU_RPM,
    LAP_PARAM_SUDOKU_LA,
    LAP_PARAM_SUDOKU_ENTRY_BACK,
    LAP_PARAM_YELLOW_RPM,
    LAP_PARAM_YELLOW_OFFSET,
    LAP_PARAM_GAP_RPM,
    LAP_PARAM_GAP_OUT_ACCEL,
    LAP_PARAM_RING_OUT_ACCEL,
    LAP_PARAM_DIFF_OUT,
    LAP_PARAM_DIFF_IN
} LapParamField;

static LapParamField lap_param_for(unsigned group, unsigned item)
{
    if (group == MENU_LAUNCH_CTRL) {
        if (item == LAUNCH_ITEM_LAP1_RPM)   return LAP_PARAM_LAP1_RPM;
        if (item == LAUNCH_ITEM_LAP1_LA)    return LAP_PARAM_LAP1_LA;
        if (item == LAUNCH_ITEM_LAP2_RPM)   return LAP_PARAM_LAP2_RPM;
        if (item == LAUNCH_ITEM_LAP2_LA)    return LAP_PARAM_LAP2_LA;
        if (item == LAUNCH_ITEM_LAP1_RING_RPM) return LAP_PARAM_LAP1_RING_RPM;
        if (item == LAUNCH_ITEM_LAP2_RING_RPM) return LAP_PARAM_LAP2_RING_RPM;
        if (item == LAUNCH_ITEM_SUDOKU_RPM) return LAP_PARAM_SUDOKU_RPM;
        if (item == LAUNCH_ITEM_YELLOW_RPM) return LAP_PARAM_YELLOW_RPM;
        if (item == LAUNCH_ITEM_YELLOW_OFFSET) return LAP_PARAM_YELLOW_OFFSET;
        if (item == LAUNCH_ITEM_GAP_RPM)    return LAP_PARAM_GAP_RPM;
        if (item == LAUNCH_ITEM_GAP_OUT_ACCEL) return LAP_PARAM_GAP_OUT_ACCEL;
        if (item == LAUNCH_ITEM_RING_OUT_ACCEL) return LAP_PARAM_RING_OUT_ACCEL;
        if (item == LAUNCH_ITEM_DIFF_OUT)   return LAP_PARAM_DIFF_OUT;
        if (item == LAUNCH_ITEM_DIFF_IN)    return LAP_PARAM_DIFF_IN;
    } else if (group == MENU_LAP1_NORMAL) {
        if (item == NORMAL_ITEM_RPM)        return LAP_PARAM_LAP1_RPM;
        if (item == NORMAL_ITEM_LOOKAHEAD)  return LAP_PARAM_LAP1_LA;
        if (item == NORMAL_ITEM_YELLOW_RPM) return LAP_PARAM_YELLOW_RPM;
        if (item == NORMAL_ITEM_YELLOW_OFFSET) return LAP_PARAM_YELLOW_OFFSET;
        if (item == NORMAL_ITEM_GAP_RPM)    return LAP_PARAM_GAP_RPM;
        if (item == NORMAL_ITEM_GAP_OUT_ACCEL) return LAP_PARAM_GAP_OUT_ACCEL;
        if (item == NORMAL_ITEM_RING_OUT_ACCEL) return LAP_PARAM_RING_OUT_ACCEL;
        if (item == NORMAL_ITEM_DIFF_OUT)   return LAP_PARAM_DIFF_OUT;
        if (item == NORMAL_ITEM_DIFF_IN)    return LAP_PARAM_DIFF_IN;
    } else if (group == MENU_LAP1_RING) {
        if (item == RING_CFG_ITEM_RPM)       return LAP_PARAM_LAP1_RING_RPM;
        if (item == RING_CFG_ITEM_LOOKAHEAD) return LAP_PARAM_LAP1_RING_LA;
    } else if (group == MENU_LAP2_NORMAL) {
        if (item == NORMAL_ITEM_RPM)        return LAP_PARAM_LAP2_RPM;
        if (item == NORMAL_ITEM_LOOKAHEAD)  return LAP_PARAM_LAP2_LA;
        if (item == NORMAL_ITEM_YELLOW_RPM) return LAP_PARAM_YELLOW_RPM;
        if (item == NORMAL_ITEM_YELLOW_OFFSET) return LAP_PARAM_YELLOW_OFFSET;
        if (item == NORMAL_ITEM_GAP_RPM)    return LAP_PARAM_GAP_RPM;
        if (item == NORMAL_ITEM_GAP_OUT_ACCEL) return LAP_PARAM_GAP_OUT_ACCEL;
        if (item == NORMAL_ITEM_RING_OUT_ACCEL) return LAP_PARAM_RING_OUT_ACCEL;
        if (item == NORMAL_ITEM_DIFF_OUT)   return LAP_PARAM_DIFF_OUT;
        if (item == NORMAL_ITEM_DIFF_IN)    return LAP_PARAM_DIFF_IN;
    } else if (group == MENU_LAP2_RING) {
        if (item == RING_CFG_ITEM_RPM)       return LAP_PARAM_LAP2_RING_RPM;
        if (item == RING_CFG_ITEM_LOOKAHEAD) return LAP_PARAM_LAP2_RING_LA;
    } else if (group == MENU_SUDOKU_CFG) {
        if (item == SUDOKU_ITEM_RPM)        return LAP_PARAM_SUDOKU_RPM;
        if (item == SUDOKU_ITEM_LOOKAHEAD)  return LAP_PARAM_SUDOKU_LA;
        if (item == SUDOKU_ITEM_ENTRY_BACK) return LAP_PARAM_SUDOKU_ENTRY_BACK;
    }
    return LAP_PARAM_NONE;
}

static unsigned lap_cfg_value(const MenuState *m, unsigned group, unsigned item)
{
    TrackLapProfile lp;
    Menu_GetLapProfile(m, &lp);
    switch (lap_param_for(group, item)) {
    case LAP_PARAM_LAP1_RPM:      return lp.lap1_rpm;
    case LAP_PARAM_LAP1_LA:       return lp.lap1_lookahead_px;
    case LAP_PARAM_LAP1_RING_RPM: return lp.lap1_ring_rpm;
    case LAP_PARAM_LAP1_RING_LA:  return lp.lap1_ring_lookahead_px;
    case LAP_PARAM_LAP2_RPM:      return lp.lap2_rpm;
    case LAP_PARAM_LAP2_LA:       return lp.lap2_lookahead_px;
    case LAP_PARAM_LAP2_RING_RPM: return lp.lap2_ring_rpm;
    case LAP_PARAM_LAP2_RING_LA:  return lp.lap2_ring_lookahead_px;
    case LAP_PARAM_SUDOKU_RPM:    return lp.sudoku_rpm;
    case LAP_PARAM_SUDOKU_LA:     return lp.sudoku_lookahead_px;
    case LAP_PARAM_SUDOKU_ENTRY_BACK: return lp.sudoku_entry_back_cm;
    case LAP_PARAM_YELLOW_RPM:    return lp.yellow_rpm;
    case LAP_PARAM_YELLOW_OFFSET: return lp.yellow_offset_cm;
    case LAP_PARAM_GAP_RPM:       return lp.gap_rpm;
    case LAP_PARAM_GAP_OUT_ACCEL: return lp.gap_out_accel_x100;
    case LAP_PARAM_RING_OUT_ACCEL: return lp.ring_out_accel_x100;
    case LAP_PARAM_DIFF_OUT:      return lp.diff_out_pct;
    case LAP_PARAM_DIFF_IN:       return lp.diff_in_pct;
    default:                      return 0U;
    }
}

static int lap_cfg_is_lookahead(unsigned group, unsigned item)
{
    LapParamField f = lap_param_for(group, item);
    return f == LAP_PARAM_LAP1_LA || f == LAP_PARAM_LAP1_RING_LA ||
           f == LAP_PARAM_LAP2_LA || f == LAP_PARAM_LAP2_RING_LA ||
           f == LAP_PARAM_SUDOKU_LA;
}

static int lap_cfg_allows_zero(unsigned group, unsigned item)
{
    LapParamField f = lap_param_for(group, item);
    return f == LAP_PARAM_GAP_RPM || f == LAP_PARAM_DIFF_OUT || f == LAP_PARAM_DIFF_IN ||
           f == LAP_PARAM_SUDOKU_ENTRY_BACK;
}

static unsigned lap_cfg_max_px(unsigned group, unsigned item)
{
    LapParamField f = lap_param_for(group, item);
    if (f == LAP_PARAM_LAP1_RING_LA || f == LAP_PARAM_LAP2_RING_LA) {
        return TRACK_RING_LOOKAHEAD_MAX_PX;
    }
    return TRACK_LOOKAHEAD_MAX_PX;
}

static unsigned lap_cfg_step(unsigned group, unsigned item, unsigned current, uint8_t key_id, uint8_t key_type)
{
    LapParamField f = lap_param_for(group, item);
    if (lap_cfg_is_lookahead(group, item)) {
        return step_lookahead(current ? current : TRACK_LAP1_LOOKAHEAD_DEFAULT_PX,
                              lap_cfg_max_px(group, item), key_id, key_type);
    }
    if (f == LAP_PARAM_GAP_RPM) {
        return step_gap_rpm(current, key_id, key_type);
    }
    if (f == LAP_PARAM_GAP_OUT_ACCEL) {
        return step_gap_out_accel_x100(current, key_id, key_type);
    }
    if (f == LAP_PARAM_RING_OUT_ACCEL) {
        return step_ring_out_accel_x100(current, key_id, key_type);
    }
    if (f == LAP_PARAM_SUDOKU_ENTRY_BACK) {
        return step_sudoku_entry_back_cm(current, key_id, key_type);
    }
    if (f == LAP_PARAM_DIFF_OUT || f == LAP_PARAM_DIFF_IN) {
        return step_diff_pct(current, key_id, key_type);
    }
    if (f == LAP_PARAM_YELLOW_OFFSET) {
        return step_yellow_offset_cm(current, key_id, key_type);
    }
    return step_rpm(current ? current : TRACK_DEFAULT_RPM, key_id, key_type);
}

static uint8_t lap_cfg_apply(MenuState *m, Car_Core *car, unsigned group, unsigned item, unsigned candidate)
{
    TrackLapProfile lp;

    if (car->state != CAR_STOP || m->race_armed) {
        return FB_STOP;
    }
    Menu_GetLapProfile(m, &lp);
    switch (lap_param_for(group, item)) {
    case LAP_PARAM_LAP1_RPM:
        lp.lap1_rpm = clamp_rpm(candidate);
        m->race_rpm = lp.lap1_rpm;
        m->candidate = lp.lap1_rpm;
        break;
    case LAP_PARAM_LAP1_LA:
        lp.lap1_lookahead_px = clamp_lookahead(candidate, TRACK_LOOKAHEAD_MAX_PX);
        m->candidate = lp.lap1_lookahead_px;
        break;
    case LAP_PARAM_LAP1_RING_RPM:
        lp.lap1_ring_rpm = clamp_rpm(candidate);
        m->ring.rpm = lp.lap1_ring_rpm;
        m->candidate = lp.lap1_ring_rpm;
        break;
    case LAP_PARAM_LAP1_RING_LA:
        lp.lap1_ring_lookahead_px = clamp_lookahead(candidate, TRACK_RING_LOOKAHEAD_MAX_PX);
        m->candidate = lp.lap1_ring_lookahead_px;
        break;
    case LAP_PARAM_LAP2_RPM:
        lp.lap2_rpm = clamp_rpm(candidate);
        m->race_rpm_lap2 = lp.lap2_rpm;
        m->candidate = lp.lap2_rpm;
        break;
    case LAP_PARAM_LAP2_LA:
        lp.lap2_lookahead_px = clamp_lookahead(candidate, TRACK_LOOKAHEAD_MAX_PX);
        m->candidate = lp.lap2_lookahead_px;
        break;
    case LAP_PARAM_LAP2_RING_RPM:
        lp.lap2_ring_rpm = clamp_rpm(candidate);
        m->ring.rpm_lap2 = lp.lap2_ring_rpm;
        m->ring_lap2.rpm = lp.lap2_ring_rpm;
        m->ring_lap2.rpm_lap2 = lp.lap2_ring_rpm;
        m->candidate = lp.lap2_ring_rpm;
        break;
    case LAP_PARAM_LAP2_RING_LA:
        lp.lap2_ring_lookahead_px = clamp_lookahead(candidate, TRACK_RING_LOOKAHEAD_MAX_PX);
        m->candidate = lp.lap2_ring_lookahead_px;
        break;
    case LAP_PARAM_SUDOKU_RPM:
        lp.sudoku_rpm = clamp_rpm(candidate);
        m->candidate = lp.sudoku_rpm;
        break;
    case LAP_PARAM_SUDOKU_LA:
        lp.sudoku_lookahead_px = clamp_lookahead(candidate, TRACK_LOOKAHEAD_MAX_PX);
        m->candidate = lp.sudoku_lookahead_px;
        break;
    case LAP_PARAM_SUDOKU_ENTRY_BACK:
        lp.sudoku_entry_back_cm = clamp_sudoku_entry_back_cm(candidate);
        m->candidate = lp.sudoku_entry_back_cm;
        break;
    case LAP_PARAM_YELLOW_RPM:
        lp.yellow_rpm = clamp_rpm(candidate);
        m->candidate = lp.yellow_rpm;
        break;
    case LAP_PARAM_YELLOW_OFFSET:
        lp.yellow_offset_cm = clamp_yellow_offset_cm(candidate);
        m->candidate = lp.yellow_offset_cm;
        break;
    case LAP_PARAM_GAP_RPM:
        lp.gap_rpm = clamp_gap_rpm(candidate);
        m->candidate = lp.gap_rpm;
        break;
    case LAP_PARAM_GAP_OUT_ACCEL:
        lp.gap_out_accel_x100 = clamp_gap_out_accel_x100(candidate);
        m->candidate = lp.gap_out_accel_x100;
        break;
    case LAP_PARAM_RING_OUT_ACCEL:
        lp.ring_out_accel_x100 = clamp_ring_out_accel_x100(candidate);
        m->candidate = lp.ring_out_accel_x100;
        break;
    case LAP_PARAM_DIFF_OUT: {
        uint16_t v = clamp_diff_pct(candidate);
        if (v == 0U && lp.diff_in_pct == 0U) return FB_INVALID;
        lp.diff_out_pct = v;
        m->candidate = lp.diff_out_pct;
        break;
    }
    case LAP_PARAM_DIFF_IN: {
        uint16_t v = clamp_diff_pct(candidate);
        if (v == 0U && lp.diff_out_pct == 0U) return FB_INVALID;
        lp.diff_in_pct = v;
        m->candidate = lp.diff_in_pct;
        break;
    }
    default:
        return FB_INVALID;
    }
    m->lap = lp;
    return FB_APPLIED;
}

/* 菜单候选值统一放大 100 倍存成整数，和蓝牙命令 9 的编码一致；按第一/二圈自动隔离。 */
static unsigned yaw_value(const MenuState *m, const Car_Core *car, unsigned item)
{
    uint8_t lap2 = menu_active_lap(m);
    float kp, ki;
    uint8_t enable;

    if (item == YAW_ITEM_KD) {
        return nav_effective_lap(m, lap2).gyro_kd_x100;
    }
    Menu_GetYawForLap(m, car, lap2, &enable, &kp, &ki);
    if (item == YAW_ITEM_ENABLE) return enable ? 1U : 0U;
    if (item == YAW_ITEM_KP) return (unsigned)((double)kp * 100.0 + 0.5);
    return (unsigned)((double)ki * 100.0 + 0.5);
}

/*
 * 偏航率参数步进：Kp 去掉上限（单按 0.10、连发自适应加速）；
 * Ki 单按 0.01、连发 0.10（上限 500.00）；Kd 单按 1.00、连发 5.00（上限 100.00）；
 * 开关项只接受 0/1。
 */
static unsigned yaw_step(unsigned item, unsigned current, uint8_t key_id, uint8_t key_type)
{
    unsigned max, step;

    if (item == YAW_ITEM_ENABLE) {
        return key_id == KEY_UP ? 1U : 0U;
    }
    if (item == YAW_ITEM_KP) {
        max = ~0U;
        step = kp_step_amount(current, key_type);
    } else if (item == YAW_ITEM_KI) {
        max = 50000U;
        step = key_type == KEY_EVENT_REPEAT ? 10U : 1U;
    } else {
        max = TRACK_GYRO_KD_MAX_X100;
        step = kd_step_amount(current, key_type);
    }
    if (key_id == KEY_UP) {
        return current > max - step ? max : current + step;
    }
    return current < step ? 0U : current - step;
}

/* 把候选值写进 Car_Core（第一圈）或 m->yaw_*_lap2（第二圈）及对应圈 nav.gyro_kd；只在 STOP 状态接受。 */
static uint8_t yaw_apply(MenuState *m, Car_Core *car, unsigned item, unsigned candidate)
{
    uint8_t lap2 = menu_active_lap(m);
    float kp, ki;
    uint8_t enable, result;

    if (car->state != CAR_STOP) {
        return FB_STOP;
    }
    if (item == YAW_ITEM_KD) {
        TrackNavParams *dst = lap2 ? &m->nav_lap2 : &m->nav;
        if (candidate > TRACK_GYRO_KD_MAX_X100) {
            return FB_INVALID;
        }
        if (dst->ay_max_x100 == 0U) {
            Track_NavDefaults(dst);
        }
        dst->gyro_kd_x100 = (uint32_t)candidate;
        return FB_APPLIED;
    }
    Menu_GetYawForLap(m, car, lap2, &enable, &kp, &ki);
    if (item == YAW_ITEM_ENABLE) {
        enable = candidate ? 1U : 0U;
    } else if (item == YAW_ITEM_KP) {
        kp = (float)((double)candidate / 100.0);
    } else {
        if (candidate > 50000U) candidate = 50000U;
        ki = candidate / 100.0f;
    }
    if (lap2) {
        m->yaw_enable_lap2 = enable;
        m->yaw_kp_lap2 = kp;
        m->yaw_ki_lap2 = ki;
        m->yaw_lap2_configured = 1U;
        return FB_APPLIED;
    }
    result = Car_SetYaw(car, enable, kp, ki);
    return result == 0U ? FB_APPLIED : (result == 1U ? FB_STOP : FB_INVALID);
}

static const char *const s_yaw_desc[YAW_ITEM_SAVE] = {
    "旁路仅靠前馈,用于查内环",  /* YAW_ITEM_ENABLE */
    "高频颤降1 | 入弯肉增Kp",    /* YAW_ITEM_KP */
    "消直道跑偏 | 过大S弯拖尾",  /* YAW_ITEM_KI */
    "抑甩尾过冲 | 啸叫降4",      /* YAW_ITEM_KD */
};

typedef struct {
    uint16_t lo;
    uint32_t hi;
    uint16_t step_fine;
    uint16_t step_coarse;
    const char *range_hint;
    const char *desc;
} NavItemSpec;

static const NavItemSpec s_nav_specs[NAV_ITEM_SAVE] = {
    {  0U,          1U,  1U,  1U, "关闭后仅跑曲率+航向锁", "关=仅曲率+航向锁,便调内环" }, /* NAV_ITEM_ENABLE */
    {  0U, 0xFFFFFFFFU, 10U, 50U, "范围 不限上限 (>=0)",    "环3航向纠偏 | 画龙大减小" }, /* NAV_ITEM_K_PSI */
    {  0U,       1500U, 10U, 50U, "范围 0.00..15.00",       "环4回中 | 偏跑增/画龙减半" }, /* NAV_ITEM_K_Y */
    {  0U,        200U,  5U, 20U, "范围 0.00..2.00",        "曲率前馈 | 猛扎弯心降0.1" }, /* NAV_ITEM_FF_GAIN */
    {  5U,        100U,  5U, 10U, "范围 0.05..1.00",        "视觉融合权重 | 抖动调小" }, /* NAV_ITEM_VIS_ALPHA */
    {  0U,         80U,  1U,  5U, "范围 0..80 ms",          "延迟补偿 | 过转向内切降5" }, /* NAV_ITEM_LAG_MS */
    {  5U,        100U,  5U, 10U, "范围 0.05..1.00",        "低速软化偏置 | 防低速猛摆" }, /* NAV_ITEM_V0 */
    {  0U, 0xFFFFFFFFU, 10U, 50U, "范围 不限上限 (>=0)",    "角度环航向锁 | 抖则调小" }, /* NAV_ITEM_HEADING_KP */
    { 250U, 2500U, 50U, 100U, "范围 2.50..25.00 m/s2",   "连续曲率限速 | 默认4.50" }, /* NAV_ITEM_LAT_ACCEL */
    {  0U,          1U,  1U,  1U, "关则关闭曲率阈值档位降速", "关=恒速过弯,防U弯降速卡死" }, /* NAV_ITEM_CURVE_SLOW */
    {  0U,          3U,  1U,  1U, "档位 0% / 30% / 60% / 100%", "跟踪误差降速力度,0%关闭" }, /* NAV_ITEM_ERR_SLOW */
    {  0U,          1U,  1U,  1U, "开=屏蔽曲率,仅横偏+航向角", "纯Stanley(关曲率) | 关=默认" }, /* NAV_ITEM_PURE_STANLEY */
};

static const uint8_t s_err_slow_levels[4] = { 0U, 30U, 60U, 100U };

static unsigned err_slow_to_idx(uint8_t pct)
{
    unsigned i;
    for (i = 0U; i < 4U; i++) {
        if (s_err_slow_levels[i] == pct) return i;
    }
    return 3U;
}

typedef struct {
    const char *loop;
    const char *act1;
    const char *act2;
    const char *note;
    const char *cta;
    uint8_t jump_group;
    uint8_t jump_item;
} GuideCard;

static const GuideCard s_guide_cards[GUIDE_ITEM_COUNT] = {
    {"环2 | 角速度内环",       "降角速度 Kp (-1.0)",         "电机啸叫降 Kd (-4.0)",         "特征: >5Hz细颤/电机滋滋响", "OK直达 -> 角速度环 Kp",   MENU_YAW, YAW_ITEM_KP},
    {"环3(航向) 或 环4(横向)", "先把横向 Ky 减半测试",       "还晃则降 Kpsi 或视觉权重",    "特征: 直道1~3Hz明显摆头",   "OK直达 -> 横向增益 Ky",   MENU_NAV, NAV_ITEM_K_Y},
    {"环4(横向角) 或 中心标定","增大横向增益 Ky (+0.5)",     "恒偏固定几cm查 kVehicleX",    "特征: 平行偏移回不到中线",  "OK直达 -> 横向增益 Ky",   MENU_NAV, NAV_ITEM_K_Y},
    {"弯道限速 / 环2",          "降侧向加速度上限",           "并查入弯发肉: 增 Kpsi",       "特征: 入弯发肉直冲外线",    "OK直达 -> 侧向加速度",    MENU_NAV, NAV_ITEM_LAT_ACCEL},
    {"环3 | 前馈与延迟补偿",   "降曲率前馈 (1.0 -> 0.90)",   "或降视觉延迟补偿 (-5 ms)",    "特征: 一进弯过转向内切",    "OK直达 -> 曲率前馈系数",  MENU_NAV, NAV_ITEM_FF_GAIN},
    {"环1(速度环) + 弯道限速",  "降侧向加速度上限",           "并降速度环 Ki (0.8 -> 0.5)",  "特征: 急弯出弯往前猛窜",    "OK直达 -> 侧向加速度",    MENU_NAV, NAV_ITEM_LAT_ACCEL},
    {"单边回退 | 航向锁 Kp",   "降回退航向锁Kp (5.5->4.0)",  "或微调上位机 --lookahead",    "特征: 切到单边瞬间突抖",    "OK直达 -> 回退航向锁 Kp", MENU_NAV, NAV_ITEM_HEADING_KP},
};

static int is_save_item(unsigned group, unsigned item)
{
    return (is_pid_group(group) && item == 3U) ||
           (group == MENU_CURVE && item == CURVE_ITEM_SAVE) ||
           (group == MENU_YAW && item == YAW_ITEM_SAVE) ||
           (group == MENU_NAV && item == NAV_ITEM_SAVE) ||
           (is_ring_group(group) && item == RING_ITEM_SAVE) ||
           (group == MENU_LAUNCH_CTRL && item == LAUNCH_ITEM_SAVE) ||
           ((group == MENU_LAP1_RING || group == MENU_LAP2_RING) && item == RING_CFG_ITEM_SAVE) ||
           (group == MENU_SUDOKU_CFG && item == SUDOKU_ITEM_SAVE);
}

static unsigned nav_value(const TrackNavParams *n, unsigned item)
{
    switch (item) {
    case NAV_ITEM_ENABLE:     return n->stanley_enable ? 1U : 0U;
    case NAV_ITEM_K_PSI:      return n->k_psi_x100;
    case NAV_ITEM_K_Y:        return n->k_y_x100;
    case NAV_ITEM_FF_GAIN:    return n->ff_gain_x100;
    case NAV_ITEM_VIS_ALPHA:  return n->vis_alpha_x100;
    case NAV_ITEM_LAG_MS:     return n->vision_lag_ms;
    case NAV_ITEM_V0:         return n->v0_x100;
    case NAV_ITEM_HEADING_KP: return n->heading_kp_x100;
    case NAV_ITEM_LAT_ACCEL: return n->ay_max_x100 ? n->ay_max_x100
                                                     : (unsigned)(TRACK_LAT_ACCEL_DEFAULT_MPS2 * 100.0f + 0.5f);
    case NAV_ITEM_CURVE_SLOW:   return n->curve_slow_enable ? 1U : 0U;
    case NAV_ITEM_ERR_SLOW:     return err_slow_to_idx(n->err_slow_pct);
    case NAV_ITEM_PURE_STANLEY: return n->pure_stanley_enable ? 1U : 0U;
    default:                    return 0U;
    }
}

static unsigned nav_step(unsigned item, unsigned current, uint8_t key_id, uint8_t key_type)
{
    const NavItemSpec *sp;
    unsigned step;

    if (item >= NAV_ITEM_SAVE) {
        return 0U;
    }
    if (item == NAV_ITEM_ENABLE || item == NAV_ITEM_CURVE_SLOW ||
        item == NAV_ITEM_PURE_STANLEY) {
        return key_id == KEY_UP ? 1U : 0U;
    }
    sp = &s_nav_specs[item];
    if (item == NAV_ITEM_K_PSI || item == NAV_ITEM_HEADING_KP) {
        step = kp_step_amount(current, key_type);
    } else {
        step = key_type == KEY_EVENT_REPEAT ? sp->step_coarse : sp->step_fine;
    }
    if (current < sp->lo) current = sp->lo;
    if (current > sp->hi) current = sp->hi;
    if (key_id == KEY_UP) {
        return current > sp->hi - step ? sp->hi : current + step;
    }
    return current < (unsigned)sp->lo + step ? sp->lo : current - step;
}

static uint8_t nav_apply(MenuState *m, Car_Core *car, unsigned item, unsigned candidate)
{
    const NavItemSpec *sp;
    uint8_t lap2 = menu_active_lap(m);
    TrackNavParams *dst = lap2 ? &m->nav_lap2 : &m->nav;

    if (car->state != CAR_STOP) {
        return FB_STOP;
    }
    if (item >= NAV_ITEM_SAVE) {
        return FB_INVALID;
    }
    sp = &s_nav_specs[item];
    if (candidate < sp->lo || candidate > sp->hi) {
        return FB_INVALID;
    }
    if (dst->ay_max_x100 == 0U) {
        Track_NavDefaults(dst);
    }
    if (dst->gentle_thresh_x100 == 0U) dst->gentle_thresh_x100 = TRACK_BAND_GENTLE_DEFAULT_X100;
    if (dst->sharp_thresh_x100 == 0U) dst->sharp_thresh_x100 = TRACK_BAND_SHARP_DEFAULT_X100;
    switch (item) {
    case NAV_ITEM_ENABLE:     dst->stanley_enable  = candidate ? 1U : 0U; break;
    case NAV_ITEM_K_PSI:      dst->k_psi_x100      = (uint32_t)candidate; break;
    case NAV_ITEM_K_Y:        dst->k_y_x100        = (uint16_t)candidate; break;
    case NAV_ITEM_FF_GAIN:    dst->ff_gain_x100    = (uint16_t)candidate; break;
    case NAV_ITEM_VIS_ALPHA:  dst->vis_alpha_x100  = (uint16_t)candidate; break;
    case NAV_ITEM_LAG_MS:     dst->vision_lag_ms   = (uint8_t)candidate;  break;
    case NAV_ITEM_V0:         dst->v0_x100         = (uint16_t)candidate; break;
    case NAV_ITEM_HEADING_KP: dst->heading_kp_x100 = (uint32_t)candidate; break;
    case NAV_ITEM_LAT_ACCEL:
        if (candidate < 250U || candidate > 2500U || (candidate % 50U) != 0U) return FB_INVALID;
        dst->ay_max_x100 = (uint16_t)candidate;
        break;
    case NAV_ITEM_CURVE_SLOW:   dst->curve_slow_enable = candidate ? 1U : 0U; break;
    case NAV_ITEM_ERR_SLOW:     dst->err_slow_pct      = s_err_slow_levels[candidate]; break;
    case NAV_ITEM_PURE_STANLEY: dst->pure_stanley_enable = candidate ? 1U : 0U; break;
    default:                    return FB_INVALID;
    }
    return FB_APPLIED;
}

/* 转向限幅项当前值：单位 0.001（曲率 /m，角速度 rad/s）。 */
static unsigned curve_value(const TrackCurveParams *c, unsigned item)
{
    switch (item) {
    case CURVE_ITEM_LIMIT_KAPPA:  return c->curve_limit_milli;
    case CURVE_ITEM_LIMIT_OMEGA:  return c->omega_limit_milli;
    default:                      return 0U;
    }
}

/* 转向限幅步进：单按 0.10、连发 0.50。 */
static unsigned curve_step(const MenuState *m, unsigned item, unsigned current,
                           uint8_t key_id, uint8_t key_type)
{
    unsigned lo = TRACK_CURVE_LIMIT_MIN_MILLI;
    unsigned hi = TRACK_CURVE_LIMIT_MAX_MILLI;
    unsigned step = key_type == KEY_EVENT_REPEAT ? 500U : 100U;

    (void)m;
    if (item == CURVE_ITEM_LIMIT_OMEGA) {
        lo = TRACK_OMEGA_LIMIT_MIN_MILLI;
        hi = TRACK_OMEGA_LIMIT_MAX_MILLI;
    }
    if (current < lo) current = lo;
    if (current > hi) current = hi;
    if (key_id == KEY_UP) return current + step > hi ? hi : current + step;
    return current < lo + step ? lo : current - step;
}

/* 把转向限幅编辑值写回当前态对应的 curve_slot[slot]（槽 0 同步镜像到 menu.curve）。 */
static int curve_apply(MenuState *m, unsigned item, unsigned value)
{
    uint8_t slot = menu_active_slot(m);
    TrackCurveParams *c;

    if (!m->curve_slot_init) {
        unsigned s;
        TrackCurveParams base = curve_effective_slot(m, TRACK_SLOT_LAP1_NORMAL);
        for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
            m->curve_slot[s] = base;
        }
        m->curve_slot_init = 1U;
    }
    c = &m->curve_slot[slot];
    if (item == CURVE_ITEM_LIMIT_KAPPA) {
        if (value < TRACK_CURVE_LIMIT_MIN_MILLI || value > TRACK_CURVE_LIMIT_MAX_MILLI) return 0;
        c->curve_limit_milli = (uint16_t)value;
        if (slot == TRACK_SLOT_LAP1_NORMAL) m->curve.curve_limit_milli = c->curve_limit_milli;
        return 1;
    }
    if (item == CURVE_ITEM_LIMIT_OMEGA) {
        if (value < TRACK_OMEGA_LIMIT_MIN_MILLI || value > TRACK_OMEGA_LIMIT_MAX_MILLI) return 0;
        c->omega_limit_milli = (uint16_t)value;
        if (slot == TRACK_SLOT_LAP1_NORMAL) m->curve.omega_limit_milli = c->omega_limit_milli;
        return 1;
    }
    return 0;
}

/*
 * 函数名称：VisionHs_Phase
 * 函数功能：由视觉启用/链路/会话/新鲜帧/最近拒绝原因计算握手阶段。
 * 参数说明：enabled       —— BOARD_VISION_ENABLE；
 *           link_alive    —— 是否收到任意 CRC 正确帧；
 *           session_valid —— 是否已绑定 HELLO 会话；
 *           fresh         —— 200 ms 内是否有新鲜 TYPE=1；
 *           reject        —— 最近一次业务拒绝原因。
 * 返回参数：VisionHandshakePhase。
 * 备注信息：判定顺序固定，菜单和发车条件共用同一份结果，避免两处判断漂移。
 */
VisionHandshakePhase VisionHs_Phase(uint8_t enabled, uint8_t link_alive,
                                    uint8_t session_valid, uint8_t fresh, uint8_t reject)
{
    if (!enabled) return VISION_HS_OFF;
    if (!link_alive) return VISION_HS_OFFLINE;
    if (reject == VISION_REJECT_PAYLOAD || reject == VISION_REJECT_TYPE_LENGTH ||
        reject == VISION_REJECT_TILE)
        return VISION_HS_ERROR;
    if (!session_valid) return VISION_HS_WAIT_HELLO;
    if (!fresh) return VISION_HS_STALE;
    return VISION_HS_BOUND;
}

/*
 * 函数名称：start_condition
 * 函数功能：计算“这一帧如果有效，是否满足发车的静态条件”。
 * 参数说明：car/still/pending/hs/road/previous_session 同 Menu_StartCondition。
 * 返回参数：START_READY 表示可以进入连续帧确认；其余为具体原因。
 * 备注信息：判断顺序即优先级，不能随意交换：
 *           1) 非 STOP -> 先停车/清故障；2) 车还在动 -> 等停稳；
 *           3) 正在算数独 -> 等结果；4) 视觉未编译 -> 视觉功能已关闭；
 *           5) 未绑定会话 -> 等待握手；6) 已绑定但无新帧 -> 视觉无新帧；
 *           7) 协议错误 -> 视觉协议错误；
 *           8) 有帧但会话号与上一场相同 -> 视觉端没重新开始；
 *           9) 曲率无效/单边估计/置信度 <0.35 -> 等有效赛道；
 *              元素只显示，不再阻止发车（十字/环岛等可由操作员自行判断）。
 */
static StartCondition start_condition(const Car_Core *car, uint8_t still, uint8_t pending,
                                      const VisionHandshake *hs,
                                      const CarVisionObservation *road, uint32_t previous_session)
{
    if (car == NULL) return START_STOP_FIRST;
    if (car->state != CAR_STOP) return START_STOP_FIRST;
    if (!still) return START_MOVING;
    if (pending) return START_RESULT;
    if (!vision_compiled()) return START_NO_VISION;
    if (hs == NULL) return START_NO_SESSION;

    switch (hs->phase) {
    case VISION_HS_OFF:
        return START_NO_VISION;
    case VISION_HS_ERROR:
        return START_VISION_ERROR;
    case VISION_HS_OFFLINE:
        return hs->session_valid ? START_NO_FRAME : START_NO_SESSION;
    case VISION_HS_WAIT_HELLO:
        return START_NO_SESSION;
    case VISION_HS_STALE:
        return START_NO_FRAME;
    case VISION_HS_BOUND:
        break;
    default:
        return START_NO_SESSION;
    }

#if MENU_LAUNCH_REQUIRE_ROAD
    if (!road || road->session == 0U) return START_NO_FRAME;
    if (road->session == previous_session) return START_NEW_SESSION;
    /* 单边估计曲率只能用于巡线转向，不能作为发车依据。
     * 元素（十字/环岛/红黄灯等）只显示、不阻止发车：由操作员结合菜单/网页
     * 判断是否在该位置起步；曲率有效性与置信度仍然必须满足。 */
    if (!(road->valid_mask & VISION_CURVATURE_VALID) ||
        (road->valid_mask & VISION_CURVATURE_ESTIMATED) ||
        !(road->confidence >= 0.35f))
        return START_NO_ROAD;
#else
    /* 简化条件：视觉握手已 BOUND（链路在线、会话已绑定、有新鲜 TYPE=1）
     * 就放行，不再检查本帧道路/曲率/置信度。 */
    (void)road;
    (void)previous_session;
#endif
    return START_READY;
}

/*
 * 函数名称：Menu_StartCondition
 * 函数功能：判断“现在能不能发车”，返回具体原因供菜单显示。
 * 参数说明：confirm          —— 连续有效帧确认状态；首次传全 0；
 *           car              —— 控制对象，只用 state 判断是否停车；
 *           still            —— 轮速是否近似为零（由平台层用 speed[] 判定）；
 *           pending          —— 是否正在准备数独结果（完赛收尾期间禁止新车）；
 *           hs               —— 本拍握手快照；
 *           road             —— 最新道路观测，NULL 表示本拍没有可用视觉帧；
 *           previous_session —— 上一场比赛绑定的视觉会话号。
 * 返回参数：发车条件枚举，只有 START_READY 才允许按 OK 发车。
 * 备注信息：静态条件通过后，还要连续 3 个同一会话、序号递增、未过期的
 *           有效赛道帧才算 READY，防止单帧误检就发车。条件一旦中断，
 *           确认计数立即清零。
 */
StartCondition Menu_StartCondition(MenuRoadConfirm *confirm, const Car_Core *car, uint8_t still, uint8_t pending, const VisionHandshake *hs, const CarVisionObservation *road, uint32_t previous_session)
{
#if MENU_LAUNCH_REQUIRE_ROAD
    const unsigned required_frames = 3U;
    uint16_t delta;
#endif
    StartCondition condition;

    if (confirm == NULL) return START_NO_ROAD;
    condition = start_condition(car, still, pending, hs, road, previous_session);
#if MENU_LAUNCH_REQUIRE_ROAD
    if (condition != START_READY) {
        confirm->count = 0U;
        return condition;
    }

    /* 会话变化或两帧间隔超过视觉时效：重新开始计数。 */
    if (confirm->session != road->session ||
        (uint32_t)(road->received_ms - confirm->received_ms) > VIS_MAX_AGE_MS) {
        confirm->count = 0U;
    }
    if (confirm->count) {
        delta = (uint16_t)(road->sequence - confirm->sequence);
        if (delta == 0U) return confirm->count >= required_frames ? START_READY : START_NO_ROAD;
        if (delta >= 0x8000U) {
            confirm->count = 0U;
            return START_NO_ROAD;
        }
    }
    confirm->session = road->session;
    confirm->sequence = road->sequence;
    confirm->received_ms = road->received_ms;
    if (confirm->count < required_frames) confirm->count++;
    return confirm->count >= required_frames ? START_READY : START_NO_ROAD;
#else
    /* 简化模式：不再做 3 帧/会话确认，直接返回静态条件。 */
    return condition;
#endif
}

/* 读取第一圈比赛转速；0 或未初始化时回退到默认值，并夹到允许范围。 */
uint16_t Menu_GetRaceRpm(const MenuState *m)
{
    if (m == NULL || m->race_rpm == 0U) return clamp_rpm(TRACK_DEFAULT_RPM);
    return clamp_rpm(m->race_rpm);
}

/* 读取第二圈比赛转速；0 或未初始化时沿用第一圈转速，并夹到允许范围。 */
uint16_t Menu_GetRaceRpmLap2(const MenuState *m)
{
    if (m == NULL || m->race_rpm_lap2 == 0U) return Menu_GetRaceRpm(m);
    return clamp_rpm(m->race_rpm_lap2);
}

/* 取消“预备自动发车”；任何停车/故障/离开页面路径都可以调用。 */
void Menu_Disarm(MenuState *m)
{
    if (m != NULL) m->race_armed = 0U;
}

static uint8_t launch_arm_for_item(unsigned item)
{
    if (item == LAUNCH_ITEM_START) return MENU_ARM_RACE;
    if (item == LAUNCH_ITEM_ORBIT_TEST) return MENU_ARM_ORBIT_TEST;
    return 0U;
}

static MenuAction launch_ready(MenuState *m)
{
    uint8_t item = m->item[MENU_LAUNCH_CTRL];
    Menu_Disarm(m);
    m->item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_STATUS;
    return item == LAUNCH_ITEM_ORBIT_TEST ? MENU_LAUNCH_ORBIT_TEST : MENU_LAUNCH;
}

/*
 * 函数名称：Menu_PollArmed
 * 函数功能：检查“预备发车”状态；视觉就绪时返回对应的发车动作。
 * 参数说明：m     —— 菜单状态；
 *           start —— 当前发车条件。
 * 返回参数：MENU_IDLE / MENU_LAUNCH / MENU_LAUNCH_ORBIT_TEST。
 * 备注信息：车动、故障、离开发车页或正在收尾时自动取消预备；
 *           真正发车仍由平台层调用 Car_StartRace() 执行。
 */
MenuAction Menu_PollArmed(MenuState *m, StartCondition start)
{
    if (m == NULL || !m->race_armed) return MENU_IDLE;
    if (!vision_compiled() || m->depth != 2U || m->group != MENU_LAUNCH_CTRL ||
        m->race_armed != launch_arm_for_item(m->item[MENU_LAUNCH_CTRL]) ||
        start == START_STOP_FIRST ||
        start == START_MOVING || start == START_RESULT ||
        start == START_VISION_ERROR) {
        m->race_armed = 0U;
        return MENU_IDLE;
    }
    if (start == START_READY) {
        if (m->race_armed == MENU_ARM_RACE) m->race_rpm = Menu_GetRaceRpm(m);
        return launch_ready(m);
    }
    return MENU_IDLE;
}

/*
 * 函数名称：Menu_Key
 * 函数功能：处理一个按键事件，沿链表移动光标或修改/应用增益，返回要执行的动作。
 * 参数说明：m     —— 菜单状态（层级 depth、组 group、各组光标 item[]、当前节点 node）；
 *           key   —— 按键事件（键号 + 按下/连发）；
 *           car   —— 控制对象，应用增益与判断状态时读写；
 *           start —— 当前发车条件，只有 READY 才允许发车。
 * 返回参数：MENU_IDLE 什么也不做；MENU_LAUNCH 比赛发车；MENU_LAUNCH_ORBIT_TEST 盲盒调试；
 *           MENU_SAVE_PARAMS 请求平台写 Flash 保存参数。
 * 备注信息：导航深度 0/1/2：
 *           第 0 级选顶层组（沿可见组链表循环）；第 1 级选组内项；
 *           第 2 级是“值/动作”。闭环组在第 1 级选子页，按 OK 切换到子页组
 *           但仍停在项列表层，因此用户看到的是“闭环 -> 子页 -> 项 -> 值”。
 *           UP/DOWN 只走 prev/next 一步。
 *           增益编辑用“放大 100 倍的整数”存候选值（candidate）：
 *             - 单位与蓝牙命令 4 的编码一致（float×100 -> uint16）；
 *             - Kp：单按 ±10（0.10），连发 ±50（0.50）；
 *             - Ki/Kd：单按 ±1（0.01），连发 ±10（0.10）；
 *             - 只有按 OK 才真正调用 Car_SetPid，按 BACK 直接丢弃候选值。
 *           本函数不写 Flash、不启动电机，只返回“要做什么”，副作用集中在平台层。
 *           入口先把状态夹回合法范围，坏索引不会把 prev/next 带到表外。
 */
static void load_edit_candidate(MenuState *m, const Car_Core *car)
{
    uint8_t group = m->group;
    uint8_t item = m->item[group];

    if (lap_param_for(group, item) != LAP_PARAM_NONE) {
        m->candidate = lap_cfg_value(m, group, item);
    } else if (sudoku_runtime_item(group, item)) {
        m->candidate = sudoku_runtime_value(m, item);
    } else if (group == MENU_CURVE && item < CURVE_ITEM_SAVE) {
        TrackCurveParams c = curve_effective_slot(m, menu_active_slot(m));
        m->candidate = curve_value(&c, item);
    } else if (is_pid_group(group) && item < 3U) {
        float gains[3];
        Menu_GetSpeedPid(m, car, menu_active_slot(m), gains);
        m->candidate = (unsigned)((double)gains[item] * 100.0 + 0.5);
    } else if (group == MENU_YAW && item < YAW_ITEM_SAVE) {
        m->candidate = yaw_value(m, car, item);
    } else if (group == MENU_NAV && item < NAV_ITEM_SAVE) {
        TrackNavParams n = nav_effective(m);
        m->candidate = nav_value(&n, item);
    } else if (is_ring_group(group) && item < RING_ITEM_SAVE) {
        TrackRingParams rp = ring_effective(m);
        m->candidate = ring_value(&rp, item);
    }
}

MenuAction Menu_Key(MenuState *m, Key_Event_Struct key, Car_Core *car, StartCondition start)
{
    uint8_t item, pid, yaw, nav_page, ring_page, guide_page, is_lap_param, next;
    int start_page, curve_page;

    if (m == NULL || car == NULL || key.id >= KEY_NUM) {
        return MENU_IDLE;
    }
    menu_ensure_linked();
    menu_sanitize(m);

    if (m->params_status == PARAMS_BUSY) {
        return MENU_IDLE;
    }
    m->feedback = FB_NONE;
    item = m->item[m->group];
    pid = (uint8_t)is_pid_group(m->group);
    yaw = (uint8_t)(m->group == MENU_YAW);
    nav_page = (uint8_t)(m->group == MENU_NAV);
    ring_page = (uint8_t)is_ring_group(m->group);
    guide_page = (uint8_t)(m->group == MENU_GUIDE);
    is_lap_param = (uint8_t)(lap_param_for(m->group, item) != LAP_PARAM_NONE);
    start_page = (m->group == MENU_LAUNCH_CTRL && launch_arm_for_item(item) != 0U);
    curve_page = (m->group == MENU_CURVE);

    /* 车动、故障或正在收尾时一律取消预备，避免误自动发车。 */
    if (car->state != CAR_STOP || start == START_STOP_FIRST ||
        start == START_MOVING || start == START_RESULT) {
        m->race_armed = 0U;
    }

    if (key.id == KEY_BACK && key.type == KEY_EVENT_PRESS) {
        if (m->depth == 2U && start_page && m->race_armed) {
            m->race_armed = 0U;                    /* 先取消等待，不退出页面 */
        } else if (m->depth == 2U) {
            m->race_armed = 0U;
            m->depth = 1U;
            m->node = (uint8_t)(s_nodes[m->group].first + m->item[m->group]);
        } else if (m->depth == 1U) {
            m->race_armed = 0U;
            menu_pop_subpage(m);
        }
    } else if (key.id == KEY_UP || key.id == KEY_DOWN) {
        if (m->depth < 2U) {
            next = (key.id == KEY_UP) ? s_nodes[m->node].prev : s_nodes[m->node].next;
            if (next >= MENU_NODE_COUNT) {
                return MENU_IDLE;
            }
            m->node = next;
            if (m->depth == 0U) {
                m->group = next;                    /* 组节点号就是组号 */
                m->parent = 0U;
                m->nav_sp = 0U;
            } else {
                m->item[m->group] = s_nodes[next].item;
            }
        } else if (start_page) {
            /* 发车启动页可直接微调第一圈速；已预备时 UP 先取消等待，避免误改。 */
            if (m->race_armed) {
                if (key.id == KEY_UP) m->race_armed = 0U;
            } else if (item == LAUNCH_ITEM_START && car->state == CAR_STOP) {
                m->race_rpm = step_rpm(Menu_GetRaceRpm(m), key.id, key.type);
                m->lap.lap1_rpm = m->race_rpm;
            }
        } else if (is_lap_param) {
            unsigned base = lap_cfg_allows_zero(m->group, item)
                          ? m->candidate
                          : (m->candidate ? m->candidate : lap_cfg_value(m, m->group, item));
            m->candidate = lap_cfg_step(m->group, item, base, key.id, key.type);
        } else if (sudoku_runtime_item(m->group, item)) {
            m->candidate = sudoku_runtime_step(item, m->candidate, key.id, key.type);
        } else if (m->group == MENU_SENSORS && item == 3U) {
            /* 故障记录页：UP 第 1 页（0..5），DOWN 第 2 页（6..8）。 */
            m->fault_page = (key.id == KEY_UP) ? 0U : 1U;
        } else if (curve_page && item < CURVE_ITEM_SAVE) {
            m->candidate = curve_step(m, item, m->candidate, key.id, key.type);
        } else if (pid && item < 3U) {
            /* 速度环 Kp 去掉上限（单按 0.10、连发自适应加速）；Ki/Kd 保持 0..655.35。 */
            unsigned step, max;
            if (item == 0U) {
                step = kp_step_amount(m->candidate, key.type);
                max = ~0U;
            } else {
                step = key.type == KEY_EVENT_REPEAT ? 10U : 1U;
                max = 65535U;
            }
            if (key.id == KEY_UP)
                m->candidate = m->candidate > max - step ? max : m->candidate + step;
            else
                m->candidate = m->candidate < step ? 0U : m->candidate - step;
        } else if (guide_page && item < GUIDE_ITEM_COUNT) {
            /* 排错速查详情页：UP/DOWN 直接切换 7 类现象卡片。 */
            item = (uint8_t)(key.id == KEY_UP ? (item + GUIDE_ITEM_COUNT - 1U) % GUIDE_ITEM_COUNT
                                              : (item + 1U) % GUIDE_ITEM_COUNT);
            m->item[MENU_GUIDE] = item;
            m->node = (uint8_t)(s_nodes[MENU_GUIDE].first + item);
        } else if (yaw && item < YAW_ITEM_SAVE) {
            m->candidate = yaw_step(item, m->candidate, key.id, key.type);
        } else if (nav_page && item < NAV_ITEM_SAVE) {
            m->candidate = nav_step(item, m->candidate, key.id, key.type);
        } else if (ring_page && item < RING_ITEM_SAVE) {
            m->candidate = ring_step(item, m->candidate, key.id, key.type);
        }
    } else if (key.id == KEY_OK && key.type == KEY_EVENT_PRESS) {
        if (m->depth == 0U) {
            m->depth = 1U;
            m->nav_sp = 0U;
            m->parent = 0U;
            m->node = (uint8_t)(s_nodes[m->group].first + m->item[m->group]);
        } else if (m->depth == 1U) {
            uint8_t sub = 0U;
            if (menu_child_group(m->group, item, &sub)) {
                menu_push_subpage(m, sub);
            } else {
                m->depth = 2U;
                load_edit_candidate(m, car);
            }
        } else if (guide_page && item < GUIDE_ITEM_COUNT) {
            /* 排错速查页按 OK：一键直达对应参数编辑页（保持原导航栈，BACK 可逐层退回原常态页）。 */
            const GuideCard *card = &s_guide_cards[item];
            m->group = card->jump_group;
            m->item[m->group] = card->jump_item;
            m->depth = 2U;
            m->node = (uint8_t)(s_nodes[m->group].first + card->jump_item);
            load_edit_candidate(m, car);
        } else if (is_save_item(m->group, item)) {
            if (car->state != CAR_STOP || !(fabsf(car->speed[0]) < 2 && fabsf(car->speed[1]) < 2)
                || start == START_RESULT) {
                m->params_status = PARAMS_STOP_FIRST;
            } else {
                m->params_status = PARAMS_BUSY;
                return MENU_SAVE_PARAMS;
            }
        } else if (pid) {
            /* 按当前所在态（1圈常态/1圈环岛/2圈常态/2圈环岛）独立应用双轮速度环 PID。 */
            uint8_t slot = menu_active_slot(m);
            float gains[3];
            if (car->state != CAR_STOP) {
                m->feedback = FB_STOP;
            } else {
                Menu_GetSpeedPid(m, car, slot, gains);
                gains[item] = (float)((double)m->candidate / 100.0);
                if (!isfinite(gains[item]) || gains[item] < 0.0f ||
                    (item > 0U && gains[item] > 655.35f)) {
                    m->feedback = FB_INVALID;
                } else {
                    if (!m->speed_pid_init) {
                        unsigned s;
                        for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
                            m->speed_pid[s][0] = car->pid_speed[0].kp;
                            m->speed_pid[s][1] = car->pid_speed[0].ki;
                            m->speed_pid[s][2] = car->pid_speed[0].kd;
                        }
                        m->speed_pid_init = 1U;
                    }
                    if (slot == TRACK_SLOT_LAP1_NORMAL) {
                        uint8_t r0 = Car_SetPid(car, 0U, gains[0], gains[1], gains[2]);
                        uint8_t r1 = (r0 == 0U) ? Car_SetPid(car, 1U, gains[0], gains[1], gains[2]) : r0;
                        if (r0 == 0U && r1 == 0U) {
                            m->speed_pid[0][0] = gains[0];
                            m->speed_pid[0][1] = gains[1];
                            m->speed_pid[0][2] = gains[2];
                            m->feedback = FB_APPLIED;
                        } else {
                            m->feedback = (r0 == 1U || r1 == 1U) ? FB_STOP : FB_INVALID;
                        }
                    } else {
                        m->speed_pid[slot][0] = gains[0];
                        m->speed_pid[slot][1] = gains[1];
                        m->speed_pid[slot][2] = gains[2];
                        m->feedback = FB_APPLIED;
                    }
                }
            }
        } else if (yaw && item < YAW_ITEM_SAVE) {
            /* 偏航率子页：停车时应用开关/Kp/Ki/Kd，立即生效。 */
            m->feedback = yaw_apply(m, car, item, m->candidate);
        } else if (nav_page && item < NAV_ITEM_SAVE) {
            /* 航向与横向环子页：停车时按 OK 应用到内存，BACK 丢弃。 */
            m->feedback = nav_apply(m, car, item, m->candidate);
        } else if (ring_page && item < RING_ITEM_SAVE) {
            /* 环岛闭环 PID 子页：按一/二圈独立应用到内存，BACK 丢弃。 */
            m->feedback = ring_apply(m, car, item, m->candidate);
        } else if (sudoku_runtime_item(m->group, item)) {
            /* 数独和盲盒的临时设置只写菜单快照，不改常态 PID 或保存区。 */
            m->feedback = sudoku_runtime_apply(m, car, item, m->candidate);
        } else if (is_lap_param) {
            /* 轮速 / 预瞄参数：停车时按 OK 应用到内存并经 STATUS v4 实时同步视觉端。 */
            m->feedback = lap_cfg_apply(m, car, m->group, item, m->candidate);
        } else if (curve_page) {
            if (car->state != CAR_STOP) {
                m->feedback = FB_STOP;
            } else {
                m->feedback = curve_apply(m, item, m->candidate) ? FB_APPLIED : FB_INVALID;
            }
        } else if (start_page) {
            /* 发车启动页：就绪立即发车；视觉未就绪则切换“预备”，就绪后自动开跑。 */
            if (item == LAUNCH_ITEM_START) {
                m->race_rpm = Menu_GetRaceRpm(m);
                m->race_rpm_lap2 = Menu_GetRaceRpmLap2(m);
            }
            if (!vision_compiled()) {
                m->race_armed = 0U;
                m->feedback = FB_INVALID;
            } else if (car->state != CAR_STOP) {
                Menu_Disarm(m);
                m->feedback = FB_STOP;
            } else if (item == LAUNCH_ITEM_ORBIT_TEST && m->race_armed) {
                /* 就绪与取消同拍时，优先执行屏幕提示的 OK 取消。 */
                Menu_Disarm(m);
            } else if (start == START_READY) {
                return launch_ready(m);
            } else if (start == START_NO_VISION || start == START_NO_SESSION ||
                       start == START_NO_FRAME || start == START_NO_ROAD ||
                       start == START_NEW_SESSION) {
                m->race_armed = m->race_armed ? 0U : launch_arm_for_item(item);
            } else if (start == START_VISION_ERROR) {
                m->race_armed = 0U;
                m->feedback = FB_VISION;
            } else {
                m->race_armed = 0U;
                m->feedback = FB_STOP;
            }
        } else if (m->group == MENU_SENSORS && item == 3U) {
            /* 故障记录页：OK 清空历史，不停车、不改目标。 */
            Car_ClearFaultLog(car);
            m->feedback = FB_NONE;
        }
    }
    return MENU_IDLE;
}

/*
 * 函数名称：Menu_ShowResult
 * 函数功能：把菜单位置跳到 “发车页 -> 数独显示(采集页)”。
 */
void Menu_ShowResult(MenuState *m)
{
    if (m == NULL) {
        return;
    }
    menu_ensure_linked();
    m->depth = 2U;
    m->group = MENU_RACE;
    m->item[MENU_RACE] = RACE_ITEM_SUDOKU;
    m->nav_sp = 0U;
    m->parent = 0U;
    m->race_armed = 0U;
    m->feedback = FB_NONE;
    menu_sanitize(m);
}

/* 屏幕浮点显示夹紧：过滤 NaN/Inf 并限制位数，保证整行不超过 32 半角列。 */
static float clamp_display(float val, float lim)
{
    if (!isfinite(val)) return 0.0f;
    if (val > lim) return lim;
    if (val < -lim) return -lim;
    return val;
}

/*
 * 函数名称：Menu_DrawRow
 * 函数功能：按当前快照画第 row 行（0..9）。
 * 参数说明：v      —— 一屏数据快照，平台层在临界区一次性填好；
 *           row    —— 行号 0..9；
 *           board  —— 数独答案（36 格），结果页使用；
 *           result —— 数独求解状态，决定结果页显示“进度”还是“答案”。
 * 返回参数：无。
 * 备注信息：行布局：
 *             0 标题；1 项目名；2..7 内容（不同页面含义不同）；
 *             8 状态栏（STOP/FAULT/RACE/MANUAL + 故障码 + 视觉丢失提示）；
 *             9 操作提示（PE10 急停 / UP-DN 移动 / OK 进入 / BACK 返回）。
 *           只读快照，不访问控制对象，所以主循环刷新菜单不会和控制中断抢数据。
 *           入口先夹住 row/group/item/start/phase/params_status，任何坏值都不会越界。
 *           最后一行统一交给 Lcd_Print，由驱动做“逐字符比较、只重画变化部分”。
 */
void Menu_DrawRow(const MenuView *v, unsigned row, const uint8_t board[36], uint8_t result)
{
    const MenuState *m;
    UI_Style_Enum style = UI_STYLE_NORMAL;
    char s[LCD_LINE_BYTES] = "";
    unsigned group, item, count, depth, start, status, phase_count, rpm, rpm2, hs_phase;
    int test_start, test_status;

    if (v == NULL || row >= LCD_ROWS) {
        return;
    }
    m = &v->menu;
    group = m->group;
    if (group >= MENU_GROUPS) {
        group = MENU_RACE;
    }
    count = s_nodes[group].count;
    item = m->item[group];
    if (item >= count) {
        item = 0U;
    }
    depth = m->depth;
    if (depth > 2U) {
        depth = 0U;
    }
    test_start = depth == 2U && group == MENU_LAUNCH_CTRL && item == LAUNCH_ITEM_ORBIT_TEST;
    test_status = depth == 2U && group == MENU_LAUNCH_CTRL && item == LAUNCH_ITEM_STATUS && v->orbit_test;
    start = (unsigned)v->start;
    if (start >= (unsigned)START_COUNT) {
        start = (unsigned)START_NO_ROAD;
    }
    hs_phase = (unsigned)v->vision_phase;
    if (hs_phase >= (unsigned)VISION_HS_COUNT) {
        hs_phase = (unsigned)VISION_HS_OFF;
    }
    rpm = v->race_rpm ? clamp_rpm(v->race_rpm) : Menu_GetRaceRpm(m);
    rpm2 = v->race_rpm_lap2 ? clamp_rpm(v->race_rpm_lap2) : Menu_GetRaceRpmLap2(m);

    if (row == 0) {
        char title_buf[32];
        const char *title = depth == 0U ? "智能车菜单" : s_nodes[group].name;
        if (depth > 0U && (is_pid_group(group) || group == MENU_CURVE)) {
            static const char *const slot_tags[TRACK_SLOT_COUNT] = {"1圈", "1环", "2圈", "2环"};
            snprintf(title_buf, sizeof title_buf, "%s%s", slot_tags[menu_active_slot(m)], s_nodes[group].name);
            title = title_buf;
        } else if (depth > 0U && (group == MENU_YAW || group == MENU_NAV)) {
            snprintf(title_buf, sizeof title_buf, "%s%s", menu_active_lap(m) ? "2圈" : "1圈", s_nodes[group].name);
            title = title_buf;
        } else if (depth > 0U && is_ring_group(group)) {
            snprintf(title_buf, sizeof title_buf, "%s环岛PID", (group == MENU_RING_LAP2) ? "2圈" : "1圈");
            title = title_buf;
        }
        style = UI_STYLE_TITLE;
        if (test_status) {
            snprintf(s,sizeof s,"盲盒调试  T%07lus",(unsigned long)v->uptime_s);
        } else if (v->lap > 0U || v->zebra_cross_count > 0U) {
            snprintf(s,sizeof s,"%s L%u/2 过%u",title,(unsigned)v->lap,(unsigned)v->zebra_cross_count);
        } else {
            snprintf(s,sizeof s,"%s  T%07lus",title,(unsigned long)v->uptime_s);
        }
    } else if (row == 9) {
        style = UI_STYLE_HINT;
        if (v->state != CAR_STOP) {
            snprintf(s,sizeof s,"PE10: 急停/清故障");
        } else if (m->race_armed) {
            snprintf(s,sizeof s,"OK/返回/PE10: 取消等待");
        } else if (depth < 2U) {
            snprintf(s,sizeof s,"上下移动  OK进入  返回上级");
        } else if (group == MENU_SENSORS && item == 3U) {
            snprintf(s,sizeof s,"OK清空 上下翻页  返回");
        } else if (group == MENU_LAUNCH_CTRL && item == LAUNCH_ITEM_START) {
            snprintf(s,sizeof s,"上下调1圈RPM OK发车 返回");
        } else if (test_start) {
            snprintf(s,sizeof s,"OK: 调试发车  PE9: 返回");
        } else if (group == MENU_GUIDE) {
            snprintf(s,sizeof s,"上下翻条  OK直达调参  返回");
        } else if (lap_param_for(group, item) != LAP_PARAM_NONE ||
                   sudoku_runtime_item(group, item) ||
                   (is_pid_group(group) && item < 3U) ||
                   (group == MENU_YAW && item < YAW_ITEM_SAVE) ||
                   (group == MENU_NAV && item < NAV_ITEM_SAVE) ||
                   (is_ring_group(group) && item < RING_ITEM_SAVE) ||
                   (group == MENU_CURVE && item < CURVE_ITEM_SAVE)) {
            snprintf(s,sizeof s,"上下调节  OK应用  返回放弃");
        } else if (is_save_item(group, item)) {
            snprintf(s,sizeof s,"OK写入Flash  PE9返回");
        } else {
            snprintf(s,sizeof s,"PE9: 返回");
        }
    } else if (row == 8) {
        char lim[16] = "";
        if (v->fault_derate && CAR_FAULT_DERATE_PERCENT > 0U) {
            snprintf(lim,sizeof lim," 限速%u%%",(unsigned)(100U - CAR_FAULT_DERATE_PERCENT));
        }
        if (v->fault == CAR_TIMING_FAULT) {
            style = UI_STYLE_WARN;
            snprintf(s,sizeof s,"故障 5  dt=%luus%s",(unsigned long)v->timing_fault_us,lim);
        } else if (v->fault == CAR_RACE_FAULT) {
            static const char *const reasons[] = {"", "PIT dt", "视觉丢失", "断路超限", "绕障超限", "红障超时", "入环未响应", "盲盒失败"};
            unsigned why = (unsigned)v->race_fault_reason;
            style = UI_STYLE_WARN;
            snprintf(s,sizeof s,"故障 7  %s%s",
                     why < sizeof reasons / sizeof reasons[0] ? reasons[why] : "",lim);
        } else if (test_start && m->race_armed == MENU_ARM_ORBIT_TEST) {
            style = UI_STYLE_WARN;
            snprintf(s,sizeof s,"盲盒调试: 等待视觉握手");
        } else if (test_status && v->state == CAR_RUN) {
            style = UI_STYLE_EDIT;
            snprintf(s,sizeof s,"盲盒调试  故障%u",(unsigned)v->fault);
        } else if (v->state == CAR_STOP && m->race_armed) {
            style = UI_STYLE_WARN;
            snprintf(s,sizeof s,"待视觉握手 %3uRPM 故障%u",rpm,(unsigned)v->fault);
        } else {
            style = (v->state == CAR_FAULT || v->degraded) ? UI_STYLE_WARN :
                    (v->state == CAR_RUN && v->motion == CAR_MOTION_RACE) ? UI_STYLE_GOOD : UI_STYLE_HINT;
            if (v->state == CAR_RUN && v->motion == CAR_MOTION_RACE && !v->degraded) {
                snprintf(s,sizeof s,"比赛 %u/2圈 过%u 故障%u%s",
                         (unsigned)v->lap,(unsigned)v->zebra_cross_count,(unsigned)v->fault,lim);
            } else {
                snprintf(s,sizeof s,"%s%s  故障 %u%s",v->state == CAR_STOP ? "停车" :
                         (v->state == CAR_FAULT ? "故障" : (v->motion == CAR_MOTION_RACE ? "比赛" : "手动")),
                         v->degraded ? " 视觉丢失" : "", (unsigned)v->fault,lim);
            }
        }
    } else if (depth < 2U) {
        unsigned n = row-1;
        unsigned ncount = depth ? count : MENU_TOP_GROUPS;
        unsigned first = 0U;
        /* 组内项多于可见行时，滚动窗口把选中项留在最下面一行。 */
        if (depth && count > MENU_LIST_ROWS && item >= MENU_LIST_ROWS)
            first = item - (MENU_LIST_ROWS - 1U);
        if (depth ? (first + n) < count : n < ncount) {
            uint8_t entry = depth ? group : s_top_groups[n];
            unsigned index = depth ? first + n : n;
            const char *name = depth ? node_name((uint8_t)(s_nodes[group].first + index))
                                     : s_nodes[entry].name;
            unsigned selected = depth ? item : group;
            if ((depth ? index : entry) == selected) style = UI_STYLE_SELECT;
            snprintf(s,sizeof s,"%s %s",style == UI_STYLE_SELECT ? ">" : " ",name);
        } else if (depth == 1U && (group == MENU_TUNE || group == MENU_TUNE_LAP1 || group == MENU_TUNE_LAP2) && row == 7U) {
            style = (v->params_saved && v->params_dirty) ? UI_STYLE_WARN
                  : ((v->params_saved && !v->params_dirty) ? UI_STYLE_GOOD : UI_STYLE_HINT);
            snprintf(s,sizeof s,"%s", (v->params_saved && v->params_dirty)
                                      ? "*有未保存修改,请写Flash"
                                      : "全部参数支持Flash掉电保存");
        } else if (depth == 0U && row == 4U) {
            /* 首页第 4 行：常驻 3S 锂电池电压与电量（满电 12.6V，<=11.3V 红字高亮“请充电!”）；
             * 若有未保存 Flash 修改且未欠压，同屏合并显示电压与未存提醒，绝不互相遮挡。 */
            float bv = clamp_display(v->battery_v, 99.99f);
            unsigned pct = (v->battery_pct <= 100U) ? (unsigned)v->battery_pct : 100U;
            if (v->battery_valid && v->battery_low) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"电池:%.2fV %u%% 请充电!",(double)bv,pct);
            } else if (v->params_saved && v->params_dirty) {
                style = UI_STYLE_WARN;
                if (v->battery_valid) {
                    snprintf(s,sizeof s,"%.1fV *有未保存修改",(double)bv);
                } else {
                    snprintf(s,sizeof s,"*有未保存修改,请写Flash");
                }
            } else if (!v->battery_valid) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"电池:--.-V PA3=%u(%.1fV)",
                         (unsigned)v->battery_raw,(double)bv);
            } else if (pct >= 98U) {
                style = UI_STYLE_GOOD;
                snprintf(s,sizeof s,"电池:%.2fV %u%% 满电",(double)bv,pct);
            } else if (pct >= 25U) {
                style = UI_STYLE_GOOD;
                snprintf(s,sizeof s,"电池:%.2fV %u%% 正常",(double)bv,pct);
            } else {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"电池:%.2fV %u%% 偏低",(double)bv,pct);
            }
        } else if (depth == 0U && row == 5U) {
            /* 首页第 5 行：开机/复位与发车重校期间显示 MPU6050 校零进度，完成后显示 Z 轴角度/角速度。 */
            unsigned target = v->samples_target ? v->samples_target : (unsigned)GYRO_BIAS_SAMPLES;
            if (v->launch_calibrating) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"发车校零 %u/%u",(unsigned)v->samples,target);
            } else if (!v->imu_present) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"MPU6050不可用");
            } else if (v->samples < target) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"MPU校零 %u/%u",(unsigned)v->samples,target);
            } else if (v->gyro_ok) {
                float ang = clamp_display(v->gyro_angle_deg, 9999.9f);
                float dps = clamp_display(v->gyro_dps, 999.9f);
                style = UI_STYLE_GOOD;
                snprintf(s,sizeof s,"Z角:%+.1fdeg %+.1fd/s",(double)ang,(double)dps);
            } else {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"陀螺仪过期/不可用");
            }
        } else if (depth == 0U && row == 6U) {
            /* 顶层 4 组占第 1..4 行；摄像头与香橙派共用第 6 行，蓝牙保留第 7 行。
             * 摄像头由 TYPE=3 状态帧报告，不依赖比赛会话；没有状态帧但道路帧
             * 新鲜时，说明旧版香橙派仍在出图，按已连接兜底。
             * 链路已连接不等于已绑定会话：未握手仍要单独显示，避免与发车页矛盾。 */
            char cam[32], pi[32];
            unsigned cs, ps;

            if (!v->vision_enabled) {
                cs = 1U; snprintf(cam,sizeof cam,"摄像头:已关闭");
            } else if (v->camera_status == VISION_CAMERA_NO_FRAME) {
                cs = 2U; snprintf(cam,sizeof cam,"摄像头:无画面");
            } else if (v->camera_status == VISION_CAMERA_STREAMING ||
                       (v->camera_status == VISION_CAMERA_UNKNOWN && v->fresh)) {
                cs = 0U; snprintf(cam,sizeof cam,"摄像头:已连接");
            } else if (v->have_obs) {
                cs = 2U; snprintf(cam,sizeof cam,"摄像头:数据过期");
            } else if (v->pi_connected) {
                cs = 1U; snprintf(cam,sizeof cam,"摄像头:等待数据");
            } else {
                cs = 2U; snprintf(cam,sizeof cam,"摄像头:无法确认");
            }

            if (!v->vision_enabled || hs_phase == (unsigned)VISION_HS_OFF) {
                ps = 1U; snprintf(pi,sizeof pi,"香橙派:已关闭");
            } else if (hs_phase == (unsigned)VISION_HS_OFFLINE) {
                ps = 2U; snprintf(pi,sizeof pi,"香橙派:未连接");
            } else if (hs_phase == (unsigned)VISION_HS_ERROR) {
                ps = 2U; snprintf(pi,sizeof pi,"香橙派:协议错误");
            } else if (hs_phase == (unsigned)VISION_HS_WAIT_HELLO) {
                ps = 2U; snprintf(pi,sizeof pi,"香橙派:未握手");
            } else if (v->pi_connected) {
                ps = 0U; snprintf(pi,sizeof pi,"香橙派:已连接");
            } else {
                ps = 2U; snprintf(pi,sizeof pi,"香橙派:未连接");
            }
            style = (cs == 2U || ps == 2U) ? UI_STYLE_WARN :
                    (cs == 0U && ps == 0U) ? UI_STYLE_GOOD : UI_STYLE_HINT;
            snprintf(s,sizeof s,"%s %s",cam,pi);
        } else if (depth == 0U && row == 7U) {
            style = v->bt_connected ? UI_STYLE_GOOD : UI_STYLE_WARN;
            snprintf(s,sizeof s,"蓝牙上位机: %s", v->bt_connected ? "已连接" : "未连接");
        }
    } else if (row == 1) {
        if (test_status) {
            snprintf(s,sizeof s,"调试状态");
        } else if (group == MENU_SENSORS && item == 3U) {
            unsigned page = m->fault_page ? 1U : 0U;
            snprintf(s,sizeof s,"故障记录 P%u/2",page + 1U);
        } else if (group == MENU_RACE && item == RACE_ITEM_SUDOKU) {
            unsigned cnt = (unsigned)((v->tile_mask&1)+((v->tile_mask>>1)&1)+((v->tile_mask>>2)&1)+((v->tile_mask>>3)&1));
            if (result == SUDOKU_SOLVED) {
                style = UI_STYLE_GOOD;
                snprintf(s,sizeof s,"数独已解 (%u/4)",cnt ? cnt : 4U);
            } else if (result == SUDOKU_COLLECTING && v->tile_mask != 0U) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"数独实时 (%u/4)",cnt);
            } else {
                snprintf(s,sizeof s,"%s",node_name((uint8_t)(s_nodes[group].first + item)));
            }
        } else {
            snprintf(s,sizeof s,"%s",node_name((uint8_t)(s_nodes[group].first + item)));
        }
    } else if (group == MENU_LAUNCH_CTRL && (item == LAUNCH_ITEM_START || test_start)) {
        TrackLapProfile lp_view;
        Menu_GetLapProfile(m, &lp_view);
        if (row == 2 && test_start) {
            style = UI_STYLE_EDIT;
            snprintf(s,sizeof s,"独立绕桩  半径%ucm",(unsigned)m->orbit_radius_cm);
        } else if (row == 2) {
            style = (!m->race_armed && v->state == CAR_STOP) ? UI_STYLE_EDIT : UI_STYLE_NORMAL;
            snprintf(s,sizeof s,"1圈%3u/%upx 2圈%3u/%upx",
                     rpm,(unsigned)lp_view.lap1_lookahead_px,
                     rpm2,(unsigned)lp_view.lap2_lookahead_px);
        } else if (row == 3) {
            if (!v->vision_enabled || hs_phase == (unsigned)VISION_HS_OFF) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉: 配置已关闭");
            } else if (hs_phase == (unsigned)VISION_HS_OFFLINE) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉: 链路离线");
            } else if (hs_phase == (unsigned)VISION_HS_ERROR) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉: 协议错误");
            } else if (hs_phase == (unsigned)VISION_HS_WAIT_HELLO) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉: 等待握手");
            } else if (hs_phase == (unsigned)VISION_HS_STALE) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉: 握手后无帧");
            } else if (start == (unsigned)START_NEW_SESSION) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉: 等待新会话");
            } else if (start == (unsigned)START_NO_ROAD) {
                style = UI_STYLE_WARN;
                /* 元素只显示、不阻止发车；这里只提示真正阻止发车的原因。 */
                if (!(v->obs.valid_mask & VISION_CURVATURE_VALID))
                    snprintf(s,sizeof s,"无有效曲率  元素 %u",(unsigned)v->obs.element);
                else if (v->obs.valid_mask & VISION_CURVATURE_ESTIMATED)
                    snprintf(s,sizeof s,"等待实测曲率  元素 %u",(unsigned)v->obs.element);
                else if (!(v->obs.confidence >= 0.35f))
                    snprintf(s,sizeof s,"置信度 %.3f < 0.350 元素 %u",
                             (double)v->obs.confidence,(unsigned)v->obs.element);
                else
                    snprintf(s,sizeof s,"有效赛道帧 %u/3  元素 %u",
                             (unsigned)v->launch_road_count,(unsigned)v->obs.element);
            } else {
                float conf = isfinite(v->obs.confidence) ? v->obs.confidence : 0.0f;
                if (conf < 0.0f) conf = 0.0f;
                if (conf > 1.0f) conf = 1.0f;
                style = UI_STYLE_GOOD;
                snprintf(s,sizeof s,"视觉: 已开启 置信度 %.2f 元素 %u",
                         (double)conf,(unsigned)v->obs.element);
            }
        } else if (row == 4) {
            snprintf(s,sizeof s,"%s",conditions[start]);
        } else if (row == 5) {
            if (m->race_armed) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"OK/返回: 取消等待发车");
            } else if (v->vision_enabled && start == (unsigned)START_READY) {
                style = UI_STYLE_EDIT;
                if (test_start) snprintf(s,sizeof s,"OK: 启动盲盒调试");
                else snprintf(s,sizeof s,"OK: 立即发车 (%u/%u rpm)",rpm,rpm2);
            } else if (v->vision_enabled && hs_phase != (unsigned)VISION_HS_OFF &&
                       (start == (unsigned)START_NO_VISION ||
                        start == (unsigned)START_NO_SESSION ||
                        start == (unsigned)START_NO_FRAME ||
                        start == (unsigned)START_NO_ROAD ||
                        start == (unsigned)START_NEW_SESSION)) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"OK: 预备(就绪自动开跑)");
            }
        } else if (row == 6) {
            if (m->feedback == FB_STOP) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"请先停车并保持车轮静止");
            } else if (m->feedback == FB_INVALID) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"请开启 BOARD_VISION_ENABLE=1");
            } else if (m->feedback == FB_VISION) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"视觉协议错误,重启图像端");
            } else if (m->race_armed) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"电机已锁停,视觉就绪即跑");
            } else if (v->state == CAR_STOP) {
                style = UI_STYLE_HINT;
                if (test_start) snprintf(s,sizeof s,"不跑数独,直接寻桩");
                else snprintf(s,sizeof s,"上下键: +-5 rpm(长按+-20)");
            }
        } else if (row == 7) {
            style = UI_STYLE_HINT;
            if (test_start) snprintf(s,sizeof s,"速度 Kp%.2f Ki%.2f Kd%.2f",
                                     m->orbit_pid_x100[0] / 100.0, m->orbit_pid_x100[1] / 100.0,
                                     m->orbit_pid_x100[2] / 100.0);
            else snprintf(s,sizeof s,"上下调1圈RPM,返回调2圈预瞄");
        }
    } else if (group == MENU_LAUNCH_CTRL && item == LAUNCH_ITEM_STATUS) {
        TrackLapProfile lp_st;
        Menu_GetLapProfile(m, &lp_st);
        if (v->launch_calibrating) {
            unsigned target = v->samples_target ? v->samples_target : (unsigned)GYRO_LAUNCH_BIAS_SAMPLES;
            if (row == 2) { style = UI_STYLE_EDIT; snprintf(s,sizeof s,"发车校零中: 请保持静止"); }
            if (row == 3) snprintf(s,sizeof s,"零偏采样 %u/%u",(unsigned)v->samples,target);
            if (row == 4) { style = UI_STYLE_GOOD; snprintf(s,sizeof s,"校零完成自动发车"); }
            if (row == 5 && test_status) snprintf(s,sizeof s,"独立绕桩  半径%ucm",(unsigned)m->orbit_radius_cm);
            else if (row == 5) snprintf(s,sizeof s,"1圈%3u/%upx 2圈%3u/%upx",
                                   rpm,(unsigned)lp_st.lap1_lookahead_px,
                                   rpm2,(unsigned)lp_st.lap2_lookahead_px);
            if (row == 6) { style = UI_STYLE_HINT; snprintf(s,sizeof s,"电机已锁停,请保持静止"); }
            if (row == 7) { style = UI_STYLE_WARN; snprintf(s,sizeof s,"按返回键或UP取消发车"); }
        } else {
        phase_count = (unsigned)(sizeof phases / sizeof phases[0]);
        if (row == 2 && test_status) {
            if (v->fresh && v->obs.tag_id == 7U && (v->obs.valid_mask & VISION_DISTANCE_VALID) &&
                !(v->obs.valid_mask & VISION_LATERAL_VALID) &&
                (v->obs.element == VISION_ELEMENT_YELLOW || v->obs.element == VISION_ELEMENT_GREEN ||
                 v->obs.element == VISION_ELEMENT_RED)) {
                snprintf(s,sizeof s,"桩距 %.1fcm 左偏 %+.1fcm",
                         (double)clamp_display(v->obs.distance_m,9.99f) * 100.0,
                         (double)clamp_display(v->obs.lateral_m,9.99f) * 100.0);
            } else {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"桩距 --  左偏 --");
            }
        } else if (row == 2) {
            unsigned phase = v->phase;
            if (phase >= phase_count) phase = phase_count - 1U;
            snprintf(s,sizeof s,"第%u/2圈 过线%u %s",
                     (unsigned)v->lap,(unsigned)v->zebra_cross_count,
                     v->lap ? phases[phase] : "空闲");
        }
        if (row == 3 && test_status)
            snprintf(s,sizeof s,"目标 L%4.0f R%4.0f rpm",
                     (double)clamp_display(v->reference[0],999.f),
                     (double)clamp_display(v->reference[1],999.f));
        else if (row == 3) snprintf(s,sizeof s,"里程%.2fm CMD%.0f",v->distance,(double)v->race_cmd_rpm);
        if (row == 4) snprintf(s,sizeof s,"航向%.0f PWM%+.0f/%+.0f",v->yaw_deg,
                               (double)v->pwm[0],(double)v->pwm[1]);
        if (row == 5 && test_status) {
            if (v->gyro_ok) snprintf(s,sizeof s,"陀螺 %+.1f deg/s",(double)clamp_display(v->gyro_dps,9999.f));
            else { style = UI_STYLE_WARN; snprintf(s,sizeof s,"陀螺无有效数据"); }
        } else if (row == 5) snprintf(s,sizeof s,"数独子块 %u/4",
            (unsigned)((v->tile_mask&1)+((v->tile_mask>>1)&1)+((v->tile_mask>>2)&1)+((v->tile_mask>>3)&1)));
        if (row == 6) {
            if (v->orbit_wait_yellow) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"盲盒:等待路障 R%ucm",(unsigned)m->orbit_radius_cm);
            } else if (v->orbit_stage || test_status) {
                unsigned st = v->orbit_stage < sizeof orbit_stages / sizeof orbit_stages[0] ?
                              v->orbit_stage : ORBIT_ABORT;
                style = st == ORBIT_ABORT ? UI_STYLE_WARN : st == ORBIT_DONE ? UI_STYLE_GOOD : UI_STYLE_EDIT;
                snprintf(s,sizeof s,"盲盒:%s R%ucm",orbit_stages[st],(unsigned)m->orbit_radius_cm);
            } else if (v->phase == TRACK_SEGMENT_GAP) {
                style = UI_STYLE_EDIT;
                if (lp_st.gap_rpm >= TRACK_MIN_RPM) {
                    snprintf(s,sizeof s,"断路盲走:%urpm",(unsigned)lp_st.gap_rpm);
                } else {
                    snprintf(s,sizeof s,"断路盲走:随圈速");
                }
            } else if (v->phase == TRACK_SEGMENT_BYPASS) {
                static const char *const stages[] = {"", "外切变道", "平行越障", "回正接管"};
                unsigned st = v->bypass_stage < 4U ? v->bypass_stage : 0U;
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"绕障:%s %urpm",stages[st],(unsigned)lp_st.yellow_rpm);
            } else if (v->obs_approach == TRACK_APPROACH_RED) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"红障预减速: 准备停5s");
            } else if (v->obs_approach == TRACK_APPROACH_YELLOW) {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"黄障降速:%urpm",(unsigned)lp_st.yellow_rpm);
            } else if (v->sudoku_zone_active) {
                unsigned tgt = (unsigned)(v->sudoku_target_tile < 4U ? (v->sudoku_target_tile + 1U) : 4U);
                style = UI_STYLE_EDIT;
                if (v->sudoku_stage == TRACK_SUDOKU_SEARCH) {
                    snprintf(s,sizeof s,"数独寻板:%urpm",(unsigned)lp_st.sudoku_rpm);
                } else if (v->sudoku_stage == TRACK_SUDOKU_ENTRY_BACK) {
                    snprintf(s,sizeof s,"数独后退%ucm",(unsigned)lp_st.sudoku_entry_back_cm);
                } else if (v->sudoku_stage == TRACK_SUDOKU_REWIND) {
                    style = UI_STYLE_WARN;
                    snprintf(s,sizeof s,"数独无解:回退重扫");
                } else if (v->sudoku_stage == TRACK_SUDOKU_REVERSE) {
                    snprintf(s,sizeof s,"数独T%u回退识别",tgt);
                } else if (v->sudoku_stage == TRACK_SUDOKU_DWELL) {
                    snprintf(s,sizeof s,"数独T%u停帧识别",tgt);
                } else if (v->sudoku_stage == TRACK_SUDOKU_FWD) {
                    snprintf(s,sizeof s,"数独T%u前进%urpm",tgt,(unsigned)lp_st.sudoku_rpm);
                } else {
                    snprintf(s,sizeof s,"数独区限速%urpm %upx",
                             (unsigned)lp_st.sudoku_rpm,(unsigned)lp_st.sudoku_lookahead_px);
                }
            } else if (v->ring_active) {
                unsigned ring_lap = (v->lap >= 2U) ? 2U : 1U;
                unsigned ring_rpm_cur = (ring_lap == 2U) ? lp_st.lap2_ring_rpm : lp_st.lap1_ring_rpm;
                unsigned ring_la_cur = (ring_lap == 2U) ? lp_st.lap2_ring_lookahead_px : lp_st.lap1_ring_lookahead_px;
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"环岛%u圈:%urpm %upx",ring_lap,ring_rpm_cur,ring_la_cur);
            } else if (v->zebra_active) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"斑马线过线中");
            } else if (v->degraded) {
                style = UI_STYLE_WARN;
                if (v->vis_pred_active) {
                    snprintf(s,sizeof s,"视觉丢失: 陀螺预测续行");
                } else if (v->ring_failsafe >= 2U) {
                    snprintf(s,sizeof s,"视觉丢失: 陀螺恢复中");
                } else {
                    snprintf(s,sizeof s,"视觉丢失: 保持上次曲率");
                }
            } else if (nav_effective(m).pure_stanley_enable) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"纯斯坦利: 已屏蔽曲率");
            }
        }
        if (row == 7) {
            unsigned cur_rpm = (v->lap >= 2U) ? rpm2 : rpm;
            unsigned cur_la = (v->lap >= 2U) ? lp_st.lap2_lookahead_px : lp_st.lap1_lookahead_px;
            float spd0 = isfinite(v->speed[0]) ? v->speed[0] : 0.0f;
            float spd1 = isfinite(v->speed[1]) ? v->speed[1] : 0.0f;
            spd0 = fmaxf(-999.0f, fminf(999.0f, spd0));
            spd1 = fmaxf(-999.0f, fminf(999.0f, spd1));
            if (test_status) snprintf(s,sizeof s,"轮速 L%4.0f R%4.0f rpm",(double)spd0,(double)spd1);
            else snprintf(s,sizeof s,"设%3u/%upx L%4.0f R%4.0f",cur_rpm,cur_la,(double)spd0,(double)spd1);
        }
        }
    } else if (sudoku_runtime_item(group, item)) {
        unsigned cur = sudoku_runtime_value(m, item);
        unsigned edit = m->candidate;
        int ti = orbit_tune_index(item);
        if (row == 2 || row == 3) {
            unsigned value = row == 2 ? cur : edit;
            const char *label = row == 2 ? "当前" : "编辑";
            if (row == 3) style = UI_STYLE_EDIT;
            if (ti >= 0) {
                switch (ti) {
                case ORBIT_TUNE_TRIGGER_DIST:
                case ORBIT_TUNE_LOCK:
                    snprintf(s,sizeof s,"%s %u cm",label,value); break;
                case ORBIT_TUNE_STOP:
                    snprintf(s,sizeof s,"%s %u.%u cm",label,value/10U,value%10U); break;
                case ORBIT_TUNE_PIVOT:
                    snprintf(s,sizeof s,"%s %u.%u deg",label,value/10U,value%10U); break;
                case ORBIT_TUNE_VMAX:
                case ORBIT_TUNE_CIRCLE_V:
                    snprintf(s,sizeof s,"%s %u.%u cm/s",label,value/10U,value%10U); break;
                case ORBIT_TUNE_STILL:
                    snprintf(s,sizeof s,"%s %u ms",label,value); break;
                case ORBIT_TUNE_CENTER_RIGHT:
                case ORBIT_TUNE_CENTER_FWD:
                    snprintf(s,sizeof s,"%s %u cm",label,value); break;
                default: /* STEER / BRAKE 增益 ×100 */
                    snprintf(s,sizeof s,"%s %.2f",label,value / 100.0); break;
                }
            } else if (item == SUDOKU_ITEM_ORBIT_ENABLE) snprintf(s,sizeof s,"%s %s",label,value ? "开" : "关");
            else if (item == SUDOKU_ITEM_STOP_CM || item == SUDOKU_ITEM_ORBIT_RADIUS)
                snprintf(s,sizeof s,"%s %u cm",label,value);
            else snprintf(s,sizeof s,"%s %.2f",label,value / 100.0);
        }
        if ((row == 4 || row == 5) && orbit_pid_item(item)) {
            unsigned i = item - SUDOKU_ITEM_ORBIT_KP;
            style = UI_STYLE_HINT;
            if (row == 4) snprintf(s,sizeof s,"盲盒双轮速度环");
            else snprintf(s,sizeof s,"步长 %.2f  长按 %.2f",
                          orbit_pid_cfg[i].step / 100.0, orbit_pid_cfg[i].repeat / 100.0);
        } else if ((row == 4 || row == 5) && ti >= 0) {
            static const char *const tune_hints[ORBIT_TUNE_COUNT][2] = {
                {"路障降到此距进入盲盒",    "上增下减"},
                {"小于此距冻结视觉用里程",  "上增下减"},
                {"首次发停车指令的轴心距",  "上增下减"},
                {"首停后原地右转目标角",    "上增下减"},
                {"接近段最大线速度",       "上增下减"},
                {"接近横偏比例转向增益",    "上增下减"},
                {"接近减速 v=k(d-stop)",   "上增下减"},
                {"判停连续静止时间",       "上增下减"},
                {"稳定绕行最大线速度",     "上增下减"},
                {"冻结圆心时向右推偏移",   "上增下减"}
            };
            style = UI_STYLE_HINT;
            snprintf(s,sizeof s,"%s",tune_hints[ti][row-4]);
        } else if (row == 4 || row == 5) {
            static const char *const hints[][2] = {
                {"数独角速度比例 | 肉增抖降", "范围 >=0"},
                {"数独角速度积分 | 消跑偏", "范围 0.00..500.00"},
                {"数独陀螺阻尼 | 抑甩尾过冲", "范围 0.00..10000.00"},
                {"距数独板近边停车", "15..65 cm  步长5"},
                {"车轴中心到桩中心", "上增下减"},
                {"数独完成后绕桩一周", "上键开  下键关"}
            };
            style = UI_STYLE_HINT;
            snprintf(s,sizeof s,"%s",hints[item-SUDOKU_ITEM_YAW_KP][row-4]);
        }
        if (row == 6) snprintf(s,sizeof s,"%s",m->feedback == FB_APPLIED ? "已生效" :
                               (v->state != CAR_STOP || m->feedback == FB_STOP ? "请先停车再应用" :
                               (m->feedback == FB_INVALID ? "参数无效" : "按返回键放弃修改")));
        if (row == 7) { style = UI_STYLE_HINT; snprintf(s,sizeof s,"仅本次通电有效"); }
    } else if (lap_param_for(group, item) != LAP_PARAM_NONE) {
        unsigned cur_val = lap_cfg_value(m, group, item);
        int is_la = lap_cfg_is_lookahead(group, item);
        const char *flash_row7 = !v->params_saved ? "调好后进保存页写Flash"
                               : (v->params_dirty ? "*有未存修改,进保存页写Flash" : "已与Flash保存一致");
        UI_Style_Enum flash_style = (!v->params_saved) ? UI_STYLE_HINT
                                  : (v->params_dirty ? UI_STYLE_WARN : UI_STYLE_GOOD);
        if (is_la) {
            unsigned max_px = lap_cfg_max_px(group, item);
            unsigned edit_px = clamp_lookahead(m->candidate ? m->candidate : cur_val, max_px);
            if (row == 2) snprintf(s,sizeof s,"当前 %3u px",cur_val);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %3u px",edit_px);
            }
            if (row == 4) snprintf(s,sizeof s,"范围 %u..%u px  实时同步",
                                   (unsigned)TRACK_LOOKAHEAD_MIN_PX,max_px);
            if (row == 5) snprintf(s,sizeof s,"上下+-5(连发+-10)  OK确认");
        } else if (lap_param_for(group, item) == LAP_PARAM_YELLOW_OFFSET) {
            /* 黄障右绕偏移编辑页：直接给出数值 + 理论侧向净距 + 调整说明。 */
            unsigned edit_cm = clamp_yellow_offset_cm(m->candidate ? m->candidate : cur_val);
            unsigned cur_margin = cur_val > TRACK_YELLOW_HALF_CLEARANCE_CM
                                ? cur_val - TRACK_YELLOW_HALF_CLEARANCE_CM : 0U;
            unsigned edit_margin = edit_cm > TRACK_YELLOW_HALF_CLEARANCE_CM
                                 ? edit_cm - TRACK_YELLOW_HALF_CLEARANCE_CM : 0U;
            if (row == 2) snprintf(s,sizeof s,"当前右偏%2ucm 净距%2ucm",cur_val,cur_margin);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑右偏%2ucm 净距%2ucm",edit_cm,edit_margin);
            }
            if (row == 4) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"偏移=车半宽10+盘5+余量");
            }
            if (row == 5) snprintf(s,sizeof s,"大更安全/小更贴障 %u..%ucm",
                                   (unsigned)TRACK_YELLOW_OFFSET_MIN_CM,
                                   (unsigned)TRACK_YELLOW_OFFSET_MAX_CM);
        } else if (lap_param_for(group, item) == LAP_PARAM_SUDOKU_ENTRY_BACK) {
            unsigned edit_cm = clamp_sudoku_entry_back_cm(m->candidate);
            if (row == 2) snprintf(s,sizeof s,"当前 %u cm",cur_val);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %u cm",edit_cm);
            }
            if (row == 4) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"进数独区先回退的距离");
            }
            if (row == 5) snprintf(s,sizeof s,"%u..%u cm 步进%u 0=不后退",
                                   (unsigned)TRACK_SUDOKU_ENTRY_BACK_MIN_CM,
                                   (unsigned)TRACK_SUDOKU_ENTRY_BACK_MAX_CM,
                                   (unsigned)TRACK_SUDOKU_ENTRY_BACK_STEP_CM);
        } else if (lap_param_for(group, item) == LAP_PARAM_GAP_RPM) {
            unsigned edit_rpm = clamp_gap_rpm(m->candidate);
            if (row == 2) {
                if (cur_val >= TRACK_MIN_RPM) {
                    snprintf(s,sizeof s,"当前 %3u rpm (%.2f m/s)",cur_val,(double)TRACK_RPM_TO_MPS(cur_val));
                } else {
                    snprintf(s,sizeof s,"当前 随圈速(0=不限速)");
                }
            }
            if (row == 3) {
                style = UI_STYLE_EDIT;
                if (edit_rpm >= TRACK_MIN_RPM) {
                    snprintf(s,sizeof s,"编辑 %3u rpm (%.2f m/s)",edit_rpm,(double)TRACK_RPM_TO_MPS(edit_rpm));
                } else {
                    snprintf(s,sizeof s,"编辑 随圈速(0=不限速)");
                }
            }
            if (row == 4) snprintf(s,sizeof s,"0=随圈速  %u..%u rpm",(unsigned)TRACK_MIN_RPM,(unsigned)TRACK_MAX_RPM);
            if (row == 5) snprintf(s,sizeof s,"上下+-5(连发+-20)  OK确认");
        } else if (lap_param_for(group, item) == LAP_PARAM_GAP_OUT_ACCEL) {
            unsigned edit_a = clamp_gap_out_accel_x100(m->candidate ? m->candidate : cur_val);
            if (row == 2) snprintf(s,sizeof s,"当前 %.2f m/s²",cur_val / 100.0);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %.2f m/s²",edit_a / 100.0);
            }
            if (row == 4) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"仅出断后恢复车速;减速不变");
            }
            if (row == 5) snprintf(s,sizeof s,"%u.%02u..%u.%02u 0.10步进",
                                   (unsigned)(TRACK_GAP_OUT_ACCEL_MIN_X100 / 100U),
                                   (unsigned)(TRACK_GAP_OUT_ACCEL_MIN_X100 % 100U),
                                   (unsigned)(TRACK_GAP_OUT_ACCEL_MAX_X100 / 100U),
                                   (unsigned)(TRACK_GAP_OUT_ACCEL_MAX_X100 % 100U));
        } else if (lap_param_for(group, item) == LAP_PARAM_RING_OUT_ACCEL) {
            unsigned edit_a = clamp_ring_out_accel_x100(m->candidate ? m->candidate : cur_val);
            if (row == 2) snprintf(s,sizeof s,"当前 %.2f m/s²",cur_val / 100.0);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %.2f m/s²",edit_a / 100.0);
            }
            if (row == 4) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"仅环岛出环恢复;减速不变");
            }
            if (row == 5) snprintf(s,sizeof s,"%u.%02u..%u.%02u 0.10步进",
                                   (unsigned)(TRACK_RING_OUT_ACCEL_MIN_X100 / 100U),
                                   (unsigned)(TRACK_RING_OUT_ACCEL_MIN_X100 % 100U),
                                   (unsigned)(TRACK_RING_OUT_ACCEL_MAX_X100 / 100U),
                                   (unsigned)(TRACK_RING_OUT_ACCEL_MAX_X100 % 100U));
        } else if (lap_param_for(group, item) == LAP_PARAM_DIFF_OUT ||
                   lap_param_for(group, item) == LAP_PARAM_DIFF_IN) {
            TrackLapProfile lp_d;
            unsigned edit_pct = clamp_diff_pct(m->candidate);
            int is_out = (lap_param_for(group, item) == LAP_PARAM_DIFF_OUT);
            Menu_GetLapProfile(m, &lp_d);
            if (row == 2) snprintf(s,sizeof s,"当前 %.2f (%3u%%)",cur_val / 100.0,cur_val);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %.2f (%3u%%)",edit_pct / 100.0,edit_pct);
            }
            if (row == 4) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"%s", is_out
                    ? "外轮增幅 | 摆尾建议0.40~0.70"
                    : "内轮减幅 | 摆尾建议1.30~1.60");
            }
            if (row == 5) snprintf(s,sizeof s,"外%.2f+内%.2f=%.2f 建议和2.0",
                                   (is_out ? edit_pct : lp_d.diff_out_pct) / 100.0,
                                   (is_out ? lp_d.diff_in_pct : edit_pct) / 100.0,
                                   ((is_out ? edit_pct : lp_d.diff_out_pct) +
                                    (is_out ? lp_d.diff_in_pct : edit_pct)) / 100.0);
        } else {
            unsigned edit_rpm = clamp_rpm(m->candidate ? m->candidate : cur_val);
            if (row == 2) snprintf(s,sizeof s,"当前 %3u rpm (%.2f m/s)",cur_val,(double)TRACK_RPM_TO_MPS(cur_val));
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %3u rpm (%.2f m/s)",edit_rpm,(double)TRACK_RPM_TO_MPS(edit_rpm));
            }
            if (row == 4) snprintf(s,sizeof s,"范围 %u..%u rpm",(unsigned)TRACK_MIN_RPM,(unsigned)TRACK_MAX_RPM);
            if (row == 5) snprintf(s,sizeof s,"上下+-5(连发+-20)  OK确认");
        }
        if (row == 6) snprintf(s,sizeof s,"%s", m->feedback == FB_APPLIED ? "已生效" :
                               (m->feedback == FB_INVALID ? "内外系数不可同为0" :
                               (v->state != CAR_STOP || m->feedback == FB_STOP ? "请先停车再应用" :
                                "按返回键放弃修改")));
        if (row == 7) { style = flash_style; snprintf(s,sizeof s,"%s",flash_row7); }
    } else if (group == MENU_RACE && item == RACE_ITEM_SUDOKU) {
        int live_grid = (result == SUDOKU_COLLECTING && v->tile_mask != 0U);
        if (row == 2 && result != SUDOKU_SOLVED && !live_grid) {
            const char *status_text = "采集中: 识别后直接显示";
            switch (result) {
            case SUDOKU_WAITING: status_text = "已停车: 等待末尾子块"; break;
            case SUDOKU_MISSING: status_text = "缺少子块,无法求解"; break;
            case SUDOKU_INVALID: status_text = "题面冲突或无解"; break;
            case SUDOKU_AMBIGUOUS: status_text = "存在多解,非唯一解"; break;
            case SUDOKU_LIMIT: status_text = "求解超出搜索上限"; break;
            default: break;
            }
            snprintf(s,sizeof s,"%s",status_text);
        }
        if (result != SUDOKU_SOLVED && !live_grid && row >= 3 && row <= 6) {
            const char *const names[] = {"左上(Tag0/1)","右上(Tag2/3)","左下(Tag4/5)","右下(Tag6/7)"};
            unsigned t = row-3;
            snprintf(s,sizeof s,"%s  %s",names[t],(v->tile_mask & (1U<<t)) ? "已收" : "缺失");
        }
        if (live_grid && board && row >= 2 && row <= 7) {
            const uint8_t *b = board+6*(row-2);
            char c0 = (b[0] >= 1U && b[0] <= 6U) ? (char)('0' + b[0]) : '.';
            char c1 = (b[1] >= 1U && b[1] <= 6U) ? (char)('0' + b[1]) : '.';
            char c2 = (b[2] >= 1U && b[2] <= 6U) ? (char)('0' + b[2]) : '.';
            char c3 = (b[3] >= 1U && b[3] <= 6U) ? (char)('0' + b[3]) : '.';
            char c4 = (b[4] >= 1U && b[4] <= 6U) ? (char)('0' + b[4]) : '.';
            char c5 = (b[5] >= 1U && b[5] <= 6U) ? (char)('0' + b[5]) : '.';
            snprintf(s,sizeof s,"  %c  %c  %c | %c  %c  %c", c0,c1,c2,c3,c4,c5);
        }
        if (result == SUDOKU_SOLVED && board && row >= 2 && row <= 7) {
            const uint8_t *b = board+6*(row-2);
            style = UI_STYLE_GOOD;
            snprintf(s,sizeof s,"  %u  %u  %u | %u  %u  %u", b[0],b[1],b[2],b[3],b[4],b[5]);
        }
    } else if (is_save_item(group, item)) {
        static const char *const messages[] = {
            "当前使用默认参数", "已从Flash加载参数", "已保存,重启自动恢复", "参数无变化,无需重写",
            "读写失败,请重试", "参数无效", "保存中...请勿断电", "请先停车并完成结果求解"
        };
        status = (unsigned)m->params_status;
        if (status >= (unsigned)(sizeof messages / sizeof messages[0])) {
            status = (unsigned)PARAMS_ERROR;
        }
        if (row == 2) snprintf(s,sizeof s,"保存全部闭环与导航参数");
        if (row == 3) {
            style = (status == (unsigned)PARAMS_ERROR || status == (unsigned)PARAMS_INVALID)
                    ? UI_STYLE_WARN : UI_STYLE_NORMAL;
            snprintf(s,sizeof s,"%s",messages[status]);
        }
        if (row == 4) snprintf(s,sizeof s,"%s",!v->params_saved ? "Flash无已存参数" :
                              (v->params_dirty ? "有未保存的修改" : "内存与已存参数一致"));
        if (row == 5 && m->params_status != PARAMS_BUSY) {
            int ready = v->state == CAR_STOP && fabsf(v->speed[0]) < 2 && fabsf(v->speed[1]) < 2
                        && start != START_RESULT;
            style = ready ? UI_STYLE_EDIT : UI_STYLE_NORMAL;
            snprintf(s,sizeof s,"%s",ready ? "OK: 保存参数到Flash" :
                     (start == START_RESULT ? "请等待数独求解完成" : "请停车并保持轮静止"));
        }
        if (row == 6) snprintf(s,sizeof s,"仅保存已按OK生效的参数");
    } else if (group == MENU_CURVE && item < CURVE_ITEM_SAVE) {
        TrackCurveParams c_eff = curve_effective_slot(m, menu_active_slot(m));
        unsigned cur = curve_value(&c_eff, item);
        unsigned edit = m->candidate ? m->candidate : cur;
        const char *flash_row7 = !v->params_saved ? "调好后进保存页写Flash"
                               : (v->params_dirty ? "*有未存修改,进保存页写Flash" : "已与Flash保存一致");
        UI_Style_Enum flash_style = (!v->params_saved) ? UI_STYLE_HINT
                                  : (v->params_dirty ? UI_STYLE_WARN : UI_STYLE_GOOD);

        if (row == 2) {
            if (item == CURVE_ITEM_LIMIT_OMEGA)
                snprintf(s,sizeof s,"当前 %.2f rad/s",cur / 1000.0);
            else
                snprintf(s,sizeof s,"当前 %.2f /m",cur / 1000.0);
        }
        if (row == 3) {
            style = UI_STYLE_EDIT;
            if (item == CURVE_ITEM_LIMIT_OMEGA)
                snprintf(s,sizeof s,"编辑 %.2f rad/s",edit / 1000.0);
            else
                snprintf(s,sizeof s,"编辑 %.2f /m",edit / 1000.0);
        }
        if (row == 4) snprintf(s,sizeof s,"上下调节 OK应用 返回放弃");
        if (row == 5) {
            if (item == CURVE_ITEM_LIMIT_OMEGA)
                snprintf(s,sizeof s,"范围 1.00..25.00 rad/s");
            else
                snprintf(s,sizeof s,"范围 1.00..25.00 /m");
        }
        if (row == 6) snprintf(s,sizeof s,"%s",m->feedback == FB_APPLIED ? "已生效" :
                               (m->feedback == FB_STOP || v->state != CAR_STOP) ? "请先停车再应用" :
                               (m->feedback == FB_INVALID ? "参数非法" : "按返回键放弃修改"));
        if (row == 7) { style = flash_style; snprintf(s,sizeof s,"%s",flash_row7); }
    } else if (group == MENU_YAW && item < YAW_ITEM_SAVE) {
        uint8_t lap2 = menu_active_lap(m);
        uint8_t cur_en = lap2 ? (m->yaw_lap2_configured ? m->yaw_enable_lap2 : 1U) : v->yaw_enable;
        float cur_kp = lap2 ? (m->yaw_lap2_configured ? m->yaw_kp_lap2 : TRACK_YAW_KP) : v->yaw_kp;
        float cur_ki = lap2 ? (m->yaw_lap2_configured ? m->yaw_ki_lap2 : TRACK_YAW_KI) : v->yaw_ki;
        const char *desc4 = s_yaw_desc[item];
        const char *flash_row7 = !v->params_saved ? "调好后进保存页写Flash"
                               : (v->params_dirty ? "*有未存修改,进保存页写Flash" : "已与Flash保存一致");
        UI_Style_Enum flash_style = (!v->params_saved) ? UI_STYLE_HINT
                                  : (v->params_dirty ? UI_STYLE_WARN : UI_STYLE_GOOD);

        if (item == YAW_ITEM_ENABLE) {
            if (row == 2) snprintf(s,sizeof s,"当前 %s", cur_en ? "启用" : "旁路");
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %s", m->candidate ? "启用" : "旁路");
            }
            if (row == 4) { style = UI_STYLE_HINT; snprintf(s,sizeof s,"%s",desc4); }
        } else {
            unsigned cur = item == YAW_ITEM_KP ? (unsigned)((double)cur_kp * 100.0 + 0.5)
                         : (item == YAW_ITEM_KI ? (unsigned)((double)cur_ki * 100.0 + 0.5)
                                                : nav_effective_lap(m, lap2).gyro_kd_x100);
            const char *range_txt = item == YAW_ITEM_KP ? "不限上限 (>=0)"
                                  : (item == YAW_ITEM_KI ? "0.00..500.00" : "0.00..10000.00");
            if (row == 2) snprintf(s,sizeof s,"当前 %.2f",cur / 100.0);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %.2f",m->candidate / 100.0);
            }
            if (row == 4) { style = UI_STYLE_HINT; snprintf(s,sizeof s,"%s",desc4); }
            if (row == 5) snprintf(s,sizeof s,"范围 %s",range_txt);
        }
        if (row == 6) snprintf(s,sizeof s,"%s",m->feedback == FB_APPLIED ? "已生效" :
                               (v->state != CAR_STOP || m->feedback == FB_STOP ? "请先停车再应用" :
                               (m->feedback == FB_INVALID ? "参数无效" : "按返回键放弃修改")));
        if (row == 7) { style = flash_style; snprintf(s,sizeof s,"%s",flash_row7); }
    } else if (group == MENU_NAV && item < NAV_ITEM_SAVE) {
        TrackNavParams nav_eff = nav_effective(m);
        unsigned cur = nav_value(&nav_eff, item);
        const char *desc4 = s_nav_specs[item].desc;
        const char *hint5 = s_nav_specs[item].range_hint;
        const char *flash_row7 = !v->params_saved ? "调好后进保存页写Flash"
                               : (v->params_dirty ? "*有未存修改,进保存页写Flash" : "已与Flash保存一致");
        UI_Style_Enum flash_style = (!v->params_saved) ? UI_STYLE_HINT
                                  : (v->params_dirty ? UI_STYLE_WARN : UI_STYLE_GOOD);

        if (item == NAV_ITEM_ENABLE || item == NAV_ITEM_CURVE_SLOW ||
            item == NAV_ITEM_PURE_STANLEY) {
            if (row == 2) snprintf(s,sizeof s,"当前 %s", cur ? "启用" : "关闭");
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %s", m->candidate ? "启用" : "关闭");
            }
        } else if (item == NAV_ITEM_LAG_MS) {
            if (row == 2) snprintf(s,sizeof s,"当前 %u ms", cur);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %u ms", m->candidate);
            }
        } else if (item == NAV_ITEM_LAT_ACCEL) {
            if (row == 2) snprintf(s,sizeof s,"当前 %.2f m/s2", cur / 100.0);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %.2f m/s2", m->candidate / 100.0);
            }
        } else if (item == NAV_ITEM_ERR_SLOW) {
            unsigned cur_pct = s_err_slow_levels[cur < 4U ? cur : 3U];
            unsigned cand_pct = s_err_slow_levels[m->candidate < 4U ? m->candidate : 3U];
            if (row == 2) snprintf(s,sizeof s,"当前 %u%%", cur_pct);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %u%%", cand_pct);
            }
        } else {
            if (row == 2) snprintf(s,sizeof s,"当前 %.2f", cur / 100.0);
            if (row == 3) {
                style = UI_STYLE_EDIT;
                snprintf(s,sizeof s,"编辑 %.2f", m->candidate / 100.0);
            }
        }
        if (row == 4) { style = UI_STYLE_HINT; snprintf(s,sizeof s,"%s",desc4); }
        if (row == 5) snprintf(s,sizeof s,"%s",hint5);
        if (row == 6) snprintf(s,sizeof s,"%s",m->feedback == FB_APPLIED ? "已生效" :
                               (v->state != CAR_STOP || m->feedback == FB_STOP ? "请先停车再应用" :
                               (m->feedback == FB_INVALID ? "参数无效" : "按返回键放弃修改")));
        if (row == 7) { style = flash_style; snprintf(s,sizeof s,"%s",flash_row7); }
    } else if (is_ring_group(group) && item < RING_ITEM_SAVE) {
        TrackRingParams rp = ring_effective(m);
        unsigned cur = ring_value(&rp, item);
        const char *range_txt = (item == RING_ITEM_YAW_KP || item == RING_ITEM_K_PSI) ? "不限上限 (>=0)"
                              : (item == RING_ITEM_YAW_KI ? "0.00..500.00"
                              : (item == RING_ITEM_YAW_KD ? "0.00..10000.00" : "0.00..15.00"));
        const char *flash_row7 = !v->params_saved ? "调好后进保存页写Flash"
                               : (v->params_dirty ? "*有未存修改,进保存页写Flash" : "已与Flash保存一致");
        UI_Style_Enum flash_style = (!v->params_saved) ? UI_STYLE_HINT
                                  : (v->params_dirty ? UI_STYLE_WARN : UI_STYLE_GOOD);
        if (row == 2) snprintf(s,sizeof s,"当前 %.2f",cur / 100.0);
        if (row == 3) {
            style = UI_STYLE_EDIT;
            snprintf(s,sizeof s,"编辑 %.2f",m->candidate / 100.0);
        }
        if (row == 4) { style = UI_STYLE_HINT; snprintf(s,sizeof s,"第%u圈入环RUNNING生效", (group == MENU_RING_LAP2) ? 2U : 1U); }
        if (row == 5) snprintf(s,sizeof s,"范围 %s",range_txt);
        if (row == 6) snprintf(s,sizeof s,"%s",m->feedback == FB_APPLIED ? "已生效" :
                               (v->state != CAR_STOP || m->feedback == FB_STOP ? "请先停车再应用" :
                               (m->feedback == FB_INVALID ? "参数无效" : "按返回键放弃修改")));
        if (row == 7) { style = flash_style; snprintf(s,sizeof s,"%s",flash_row7); }
    } else if (group == MENU_GUIDE && item < GUIDE_ITEM_COUNT) {
        const GuideCard *card = &s_guide_cards[item];
        if (row == 2) { style = UI_STYLE_WARN;   snprintf(s,sizeof s,"%s",card->loop); }
        if (row == 3) { style = UI_STYLE_GOOD;   snprintf(s,sizeof s,"%s",card->act1); }
        if (row == 4) { style = UI_STYLE_NORMAL; snprintf(s,sizeof s,"%s",card->act2); }
        if (row == 5) { style = UI_STYLE_HINT;   snprintf(s,sizeof s,"%s",card->note); }
        if (row == 7) { style = UI_STYLE_EDIT;   snprintf(s,sizeof s,"%s",card->cta); }
    } else if (is_pid_group(group)) {
        uint8_t slot = menu_active_slot(m);
        float cur_gain = (slot == TRACK_SLOT_LAP1_NORMAL && v->motion != CAR_MOTION_RACE)
                       ? v->gains[item]
                       : (m->speed_pid_init ? m->speed_pid[slot][item] : v->gains[item]);
        const char *flash_row7 = !v->params_saved ? "调好后进保存页写Flash"
                               : (v->params_dirty ? "*有未存修改,进保存页写Flash" : "已与Flash保存一致");
        UI_Style_Enum flash_style = (!v->params_saved) ? UI_STYLE_HINT
                                  : (v->params_dirty ? UI_STYLE_WARN : UI_STYLE_GOOD);
        if (row == 2) snprintf(s,sizeof s,"当前 %.2f",cur_gain);
        if (row == 3) { style = UI_STYLE_EDIT; snprintf(s,sizeof s,"编辑 %.2f",m->candidate/100.0); }
        if (row == 4) snprintf(s,sizeof s,"左右轮同步  OK应用到内存");
        if (row == 5) snprintf(s,sizeof s,"范围 %s", item == 0U ? "不限上限 (>=0)" : "0.00..655.35");
        if (row == 6) snprintf(s,sizeof s,"%s",m->feedback == FB_APPLIED ? "已生效" :
                               (v->state != CAR_STOP || m->feedback == FB_STOP ? "请先停车再应用" :
                               (m->feedback == FB_INVALID ? "参数无效" : "按返回键放弃修改")));
        if (row == 7) { style = flash_style; snprintf(s,sizeof s,"%s",flash_row7); }
    } else if (group == MENU_SENSORS && item == 3U) {
        unsigned page = m->fault_page ? 1U : 0U;
        unsigned idx = page * 6U + (row - 2U);
        if (idx < CAR_FAULT_CODES) {
            const CarFaultRecord *r = &v->fault_log[idx];
            if (r->count == 0U) {
                style = UI_STYLE_HINT;
                snprintf(s,sizeof s,"%u %s 未发生",idx,fault_names[idx]);
            } else {
                style = UI_STYLE_WARN;
                snprintf(s,sizeof s,"%u %s x%u %lus",idx,fault_names[idx],
                         (unsigned)r->count,(unsigned long)(r->last_ms / 1000U));
            }
        }
    } else if (item == 0U) {
        if (row == 2) snprintf(s,sizeof s,"     目标   实测   PWM%%");
        if (row == 3 || row == 4) {
            unsigned w = row-3;
            snprintf(s,sizeof s,"%s %6.1f %6.1f %6.1f", w ? "右" : "左",v->reference[w],v->speed[w],v->pwm[w]);
        }
    } else if (item == 1U) {
        unsigned target = v->samples_target ? v->samples_target : (unsigned)GYRO_BIAS_SAMPLES;
        if (row == 2) {
            style = (!v->imu_present || v->samples < target || !v->gyro_ok)
                    ? UI_STYLE_WARN : UI_STYLE_GOOD;
            snprintf(s,sizeof s,"%s",!v->imu_present ? "MPU6050不可用" :
                     (v->samples < target ? "校零中: 请保持静止" :
                      (v->gyro_ok ? "陀螺仪数据正常" : "陀螺仪过期/不可用")));
        }
        if (row == 3) {
            snprintf(s,sizeof s,"零偏采样 %u/%u",(unsigned)v->samples,target);
        }
        if (row == 4 && v->samples >= target) {
            float bias = clamp_display(v->bias_dps, 999.999f);
            snprintf(s,sizeof s,"Z轴零偏 %+.3f deg/s",(double)bias);
        }
        if (row == 5 && v->gyro_ok) {
            float dps = clamp_display(v->gyro_dps, 9999.99f);
            snprintf(s,sizeof s,"Z轴速率 %+.2f deg/s",(double)dps);
        }
        if (row == 6 && v->gyro_ok) {
            float ang = clamp_display(v->gyro_angle_deg, 9999.99f);
            snprintf(s,sizeof s,"Z轴角度 %+.2f deg",(double)ang);
        }
        if (row == 7) {
            style = UI_STYLE_HINT;
            snprintf(s,sizeof s,"复位2s / 发车1s自动校零");
        }
    } else if (!v->fresh) {
        if (row == 2) snprintf(s,sizeof s,"无新鲜视觉帧");
    } else {
        if (row == 2) snprintf(s,sizeof s,"会话 %lu",(unsigned long)v->obs.session);
        if (row == 3) snprintf(s,sizeof s,"帧号 %u  置信度 %.2f",(unsigned)v->obs.sequence,v->obs.confidence);
        if (row == 4 && (v->obs.valid_mask & VISION_CURVATURE_VALID))
            snprintf(s,sizeof s,"曲率 %+.2f /m",v->obs.curvature_inv_m);
        if (row == 5) snprintf(s,sizeof s,"元素 %u",(unsigned)v->obs.element);
    }
    /* 接收统计与是否新鲜无关：bad 表示 CRC/长度错，rejected 表示 CRC 对但
     * 会话、序号、年龄或字段越界被业务层拒绝。两者持续增长说明协议不匹配。 */
    if ((group == MENU_SENSORS && item == 2U) && depth >= 2U) {
        if (row == 6) snprintf(s,sizeof s,"正常 %lu  错帧 %lu",
            (unsigned long)v->vision_ok,(unsigned long)v->vision_bad);
        if (row == 7) snprintf(s,sizeof s,"拒绝 %lu",(unsigned long)v->vision_rejected);
    }
    Lcd_Print((uint8_t)row,style,"%s",s);
}
