#ifndef NEUQ_ORBIT_H
#define NEUQ_ORBIT_H
#include <stdint.h>

/* 独立低速双轮环。与四个巡线速度槽分开，菜单按百分之一保存。 */
#define ORBIT_KP_DEFAULT_X100 1000U
#define ORBIT_KI_DEFAULT_X100   80U
#define ORBIT_KD_DEFAULT_X100    0U

/* 盲盒可调参数默认值：菜单「调参页 -> 第二圈 -> 数独」可改，仅本次通电有效。
 * 首停距离 30.5 cm / 锁桩距离 39.0 cm / 原地转向角 32.0° 均以驱动轴中点为基准；
 * 首停前移 1.3 cm + 默认绕桩半径 21 cm，保证车尾完全入 90 cm 圈且贴桩不碰桩平滑绕行。
 * 触发距离：第二圈正常巡线中障碍前向距离降到此值以下才切入盲盒状态。
 * 圆心右移：冻结圆心时把之前估计出的桩位坐标直接向右推的偏移，菜单默认 5 cm。 */
#define ORBIT_CENTER_RIGHT_SHIFT_CM_DEFAULT 5U
#define ORBIT_CENTER_FWD_SHIFT_CM_DEFAULT   0U
#define ORBIT_TRIGGER_DIST_M_DEFAULT     .75f
#define ORBIT_LOCK_M_DEFAULT             .390f
#define ORBIT_STOP_M_DEFAULT             .305f
#define ORBIT_PIVOT_RAD_DEFAULT          .5585f
#define ORBIT_APPROACH_VMAX_DEFAULT      .43f
#define ORBIT_APPROACH_STEER_DEFAULT     3.4f
#define ORBIT_APPROACH_BRAKE_DEFAULT     1.55f
#define ORBIT_CIRCLE_VMAX_DEFAULT        .255f
#define ORBIT_STILL_MS_DEFAULT           350U

enum {
    ORBIT_IDLE, ORBIT_APPROACH, ORBIT_HOLD, ORBIT_ALIGN,
    ORBIT_CIRCLE, ORBIT_BRAKE, ORBIT_DONE, ORBIT_ABORT, ORBIT_ENTRY
};

/* 菜单可调项索引：顺序与 Menu_Task.h 的 SUDOKU_ITEM_ORBIT_* 和菜单表一致。 */
enum {
    ORBIT_TUNE_TRIGGER_DIST = 0, /* 路障切入盲盒触发距离 cm */
    ORBIT_TUNE_LOCK,           /* 视觉冻结(锁桩)距离 cm */
    ORBIT_TUNE_STOP,           /* 首次停车距离 0.1cm */
    ORBIT_TUNE_PIVOT,          /* 原地右转角 0.1deg */
    ORBIT_TUNE_VMAX,           /* 接近限速 0.1cm/s */
    ORBIT_TUNE_STEER,          /* 接近转向增益 x100 */
    ORBIT_TUNE_BRAKE,          /* 接近减速增益 x100 */
    ORBIT_TUNE_STILL,          /* 停稳判定时间 ms */
    ORBIT_TUNE_CIRCLE_V,       /* 绕行限速 0.1cm/s */
    ORBIT_TUNE_CENTER_RIGHT,   /* 冻结圆心向右推偏移 cm */
    ORBIT_TUNE_CENTER_FWD,     /* 冻结圆心向前推偏移 cm（补偿视觉测距偏短） */
    ORBIT_TUNE_COUNT
};

/* 盲盒运行参数（控制单位）。Track_Start 填入默认值，平台层每拍用菜单值覆盖。 */
typedef struct {
    float trigger_dist_m;        /* 路障前向距离降到此值后切入盲盒状态 m */
    float lock_m;                /* 小于此距离冻结视觉、仅用里程计 m */
    float stop_m;                /* 首次下发停车指令的轴心距 m */
    float pivot_rad;             /* 首停后原地右转的目标桩方位角 rad */
    float approach_vmax;         /* 接近段最大线速度 m/s */
    float approach_steer_gain;   /* 接近段横偏/方位角比例转向增益 1/s */
    float approach_brake_gain;   /* 接近段减速增益 v=k(d-stop) 1/s */
    float circle_vmax;           /* 稳定绕行最大线速度 m/s */
    float center_right_shift_m;  /* 冻结圆心时估计桩位直接向右推的偏移 m */
    float center_fwd_shift_m;    /* 冻结圆心时估计桩位直接向前推的偏移 m（补偿视觉测距偏短） */
    uint16_t still_ms;           /* 判停连续静止时间 ms */
} OrbitParams;

static inline void Orbit_ParamsDefaults(OrbitParams *p)
{
    if (!p) return;
    p->trigger_dist_m = ORBIT_TRIGGER_DIST_M_DEFAULT;
    p->lock_m = ORBIT_LOCK_M_DEFAULT;
    p->stop_m = ORBIT_STOP_M_DEFAULT;
    p->pivot_rad = ORBIT_PIVOT_RAD_DEFAULT;
    p->approach_vmax = ORBIT_APPROACH_VMAX_DEFAULT;
    p->approach_steer_gain = ORBIT_APPROACH_STEER_DEFAULT;
    p->approach_brake_gain = ORBIT_APPROACH_BRAKE_DEFAULT;
    p->circle_vmax = ORBIT_CIRCLE_VMAX_DEFAULT;
    p->center_right_shift_m = 0.0f;   /* 菜单默认 5 cm，由平台层同步写入 */
    p->center_fwd_shift_m = 0.0f;     /* 菜单默认 0 cm，视觉测距偏短时直接加前向偏移 */
    p->still_ms = ORBIT_STILL_MS_DEFAULT;
}

/* 坐标系随车轴移动，x 前、y 左。圈数由车轴对桩心的极角计算，原地转向不计。 */
typedef struct {
    uint8_t enabled, stage, color, hits, searching, docking;
    uint8_t test;       /* 本次是独立盲盒调试发车 */
    uint8_t test_active;/* 0=第二圈正常巡线等待黄障；1=已见黄障进入盲盒状态 */
    uint16_t radius_cm, seq;
    uint32_t stage_ms, seen_ms, still_ms, progress_ms, last_tick_ms;
    float x, y, radius, angle, travel, progress, dock_k;
    float search_odom, search_yaw, initial_yaw, initial_beta, v, w, candidate_odom;
    OrbitParams params;
} OrbitState;

/* 正式赛沿线找桩时仍用原巡线环；两帧确认并接管后才切换。
 * 独测在“等待黄障”阶段同样使用正常巡线控制，看到黄障进入盲盒状态后才接管车轮。 */
static inline uint8_t Orbit_ControlsWheels(const OrbitState *b)
{
    return (uint8_t)((b->test && b->test_active && b->stage == ORBIT_IDLE) ||
                     b->stage == ORBIT_ENTRY || (b->stage >= ORBIT_APPROACH && b->stage <= ORBIT_BRAKE));
}
#endif
