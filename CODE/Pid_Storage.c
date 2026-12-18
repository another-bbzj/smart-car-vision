/*
 * ============================================================================
 * 文件名称：Pid_Storage.c
 * ============================================================================
 * 模块功能
 * ----------------------------------------------------------------------------
 * 内环 PID 增益的掉电保存。分三层：
 *
 *   第一层  参数搬运    CarParams_Capture / Apply / Equal
 *           在“控制对象里的 pid_speed[] / 偏航率开关”和参数结构之间转换；
 *           曲率参数与滤波开关由平台层从菜单补入。
 *
 *   第二层  记录编解码   valid / crc / decode / scan / Load / Save
 *           一条记录 64 字节 = 16 个 32 位字：
 *             [0] magic 0x50494431        [1] 版本 = 4（向后兼容 v1/v2/v3）
 *             [2] 序号（越大越新）         [3] 数据字数 = 10
 *             [4..9] 左右轮 Kp/Ki/Kd
 *             [10..13] v4 打包角速度 Kp/Ki/Kd、转向限幅、开关与全部 TrackNavParams
 *             [14] CRC32（覆盖前 14 字）  [15] commit 0x434F4D54
 *           写入顺序固定：先写数据，最后写 commit。掉电时只要 commit 没写进去，
 *           这条记录就作废，上一份有效记录仍在另一个扇区。
 *
 *   第三层  片内 Flash  S6/S7 两个扇区轮换读写（可编译开关 PID_STORAGE_WITH_FLASH）
 *           写之前先擦“另一个”扇区，保证任何时刻至少有一份完整旧参数。
 *
 * 参数传递约定（重要）
 *   CarParamsIO 把 Flash 访问抽象成三个回调（read/erase/program），
 *   参数是 (ctx, bank, 扇区内偏移, 数据)。bank=0 对应 S6、bank=1 对应 S7，
 *   这样上层逻辑完全不关心具体地址，PC 单测可以用内存数组实现同样的接口。
 *
 * 函数列表
 *   static int      valid(const CarParams *p)
 *   void            CarParams_Capture / CarParams_Apply / CarParams_Equal
 *   static uint32_t crc(const uint32_t *words)
 *   static int      decode(const uint32_t *r, CarParams *p)
 *   static int      scan(const CarParamsIO *io, Scan *s)
 *   int             CarParams_Load(const CarParamsIO *io, CarParams *p)
 *   CarParamsStatus CarParams_Save(const CarParamsIO *io, const CarParams *p)
 *   static int      flash_read / flash_erase / flash_program
 *   CarParamsStatus CarParams_FlashSave(const CarParams *params)
 * ============================================================================
 */
#include "Pid_Storage.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

/* 1=编译片内 Flash 读写实现（固件）；0=只在 PC 单测里编译记录编解码。
 * 片内 Flash 部分依赖 HAL_FLASH，单测环境没有 HAL，用 0 关掉即可。 */
#ifndef PID_STORAGE_WITH_FLASH
#define PID_STORAGE_WITH_FLASH 1
#endif

#define PID_PARAM_MAGIC  0x50494431U   /* 记录头 "PID1"，识别这是参数区而不是随机数据 */
#define PID_PARAM_COMMIT 0x434F4D54U   /* 提交标记 "COMT"，最后一个写入，写不进去则记录作废 */

/* 扫描结果：每个扇区用到哪里、最新一条有效记录的序号/所在扇区/内容。 */
typedef struct {
    uint32_t used[2];    /* 每个扇区已用字节数（至少写到这里），用于追加写 */
    uint32_t sequence;   /* 当前最新记录的序号，0 表示还没有 */
    unsigned bank;       /* 最新记录所在扇区：0=S6、1=S7 */
    int found;           /* 是否找到有效记录 */
    CarParams params;    /* 有效记录的内容 */
} Scan;

/*
 * 函数名称：valid
 * 函数功能：检查 6 个增益是否都是有限、非负且不超过 655.35 的合法值。
 * 参数说明：p —— 待检查参数。
 * 返回参数：1 合法；0 非法。
 * 备注信息：上限 655.35 不是随手取的：蓝牙命令 4 与菜单都用“uint16 放大 100 倍”
 *           表示增益，655.35 正好是 uint16 能表示的最大增益值，
 *           这样从任何入口写进来的参数都能被无损保存和回读。
 */
static int valid_curve(const TrackCurveParams *c) {
    return c->tau_straight_ms >= 5U && c->tau_straight_ms <= 500U &&
           c->tau_medium_ms >= 5U && c->tau_medium_ms <= 500U &&
           c->tau_sharp_ms >= 5U && c->tau_sharp_ms <= 500U &&
           c->kappa1_milli >= 50U && c->kappa1_milli <= 5000U &&
           c->kappa2_milli > c->kappa1_milli && c->kappa2_milli <= 20000U &&
           c->rate_milli >= 1000U &&
           c->curve_limit_milli >= TRACK_CURVE_LIMIT_MIN_MILLI &&
           c->curve_limit_milli <= TRACK_CURVE_LIMIT_MAX_MILLI &&
           c->omega_limit_milli >= TRACK_OMEGA_LIMIT_MIN_MILLI &&
           c->omega_limit_milli <= TRACK_OMEGA_LIMIT_MAX_MILLI;
}

static uint16_t u16_round100(float v) {
    return (uint16_t)(v * 100.0f + 0.5f);
}

/* 16 位自适应量程无符号增益编码（速度环 Kp 与角速度环 Kp 掉电存储）：
 *   0xxxxxxxxxxxxxxx (15b): 0.00 .. 327.67   步进 0.01（常用区无损）
 *   10xxxxxxxxxxxxxx (14b): 327.7 .. 1638.3  步进 0.10
 *   110xxxxxxxxxxxxx (13b): 1639 .. 8191     步进 1.00
 *   111xxxxxxxxxxxxx (13b): 8200 .. 819100   步进 100.0 */
static uint16_t gain16_encode(float v) {
    if (!(v > 0.0f) || !isfinite(v)) return 0U;
    if (v <= 327.674f) {
        uint32_t q = (uint32_t)(v * 100.0f + 0.5f);
        if (q > 0x7FFFU) q = 0x7FFFU;
        return (uint16_t)q;
    }
    if (v <= 1638.34f) {
        uint32_t q = (uint32_t)(v * 10.0f + 0.5f);
        if (q > 0x3FFFU) q = 0x3FFFU;
        return (uint16_t)(0x8000U | q);
    }
    if (v <= 8191.4f) {
        uint32_t q = (uint32_t)(v + 0.5f);
        if (q > 0x1FFFU) q = 0x1FFFU;
        return (uint16_t)(0xC000U | q);
    }
    {
        double qd = (double)v * 0.01 + 0.5;
        uint32_t q = (qd >= 8191.0) ? 0x1FFFU : (uint32_t)qd;
        return (uint16_t)(0xE000U | q);
    }
}

static float gain16_decode(uint16_t code) {
    if ((code & 0x8000U) == 0U) return (float)code * 0.01f;
    if ((code & 0x4000U) == 0U) return (float)(code & 0x3FFFU) * 0.1f;
    if ((code & 0x2000U) == 0U) return (float)(code & 0x1FFFU);
    return (float)(code & 0x1FFFU) * 100.0f;
}

/* 16 位自适应无符号 ×100 增益编码（环岛角速度 Kp 与环岛航向 Kpsi 无上限掉电保存）：
 *   0xxxxxxxxxxxxxxx (15b): 0.00 .. 327.67   步进 0.01（常用区精确无损）
 *   10xxxxxxxxxxxxxx (14b): 327.7 .. 1638.3  步进 0.10
 *   110xxxxxxxxxxxxx (13b): 1639 .. 8191     步进 1.00
 *   111xxxxxxxxxxxxx (13b): 8200 .. 819100   步进 100.0 */
static uint16_t gain16_encode_x100(uint32_t x100) {
    if (x100 <= 32767U) return (uint16_t)x100;
    if (x100 <= 163834U) {
        uint32_t q = (x100 + 5U) / 10U;
        if (q > 0x3FFFU) q = 0x3FFFU;
        return (uint16_t)(0x8000U | q);
    }
    if (x100 <= 819149U) {
        uint32_t q = (x100 + 50U) / 100U;
        if (q > 0x1FFFU) q = 0x1FFFU;
        return (uint16_t)(0xC000U | q);
    }
    {
        uint32_t q = (x100 >= 81910000U) ? 0x1FFFU : ((x100 + 5000U) / 10000U);
        if (q > 0x1FFFU) q = 0x1FFFU;
        return (uint16_t)(0xE000U | q);
    }
}

static uint32_t gain16_decode_x100(uint16_t code) {
    if ((code & 0x8000U) == 0U) return (uint32_t)code;
    if ((code & 0x4000U) == 0U) return (uint32_t)(code & 0x3FFFU) * 10U;
    if ((code & 0x2000U) == 0U) return (uint32_t)(code & 0x1FFFU) * 100U;
    return (uint32_t)(code & 0x1FFFU) * 10000U;
}

/* 11 位自适应量程编码（航向增益 Kpsi ×100 与角度环航向锁 Kp ×100 掉电存储）：
 *   0xxxxxxxxxx (10b): 0.00 .. 102.30  步进 0.10（常用区无损）
 *   10xxxxxxxxx ( 9b): 103 .. 511      步进 1.00
 *   110xxxxxxxx ( 8b): 520 .. 2550     步进 10.0
 *   111xxxxxxxx ( 8b): 2600 .. 25500   步进 100.0 */
static uint16_t gain11_encode_x100(uint32_t x100) {
    if (x100 <= 10234U) {
        uint32_t q = (x100 + 5U) / 10U;
        if (q > 0x3FFU) q = 0x3FFU;
        return (uint16_t)q;
    }
    if (x100 <= 51149U) {
        uint32_t q = (x100 + 50U) / 100U;
        if (q > 0x1FFU) q = 0x1FFU;
        return (uint16_t)(0x400U | q);
    }
    if (x100 <= 255499U) {
        uint32_t q = (x100 + 500U) / 1000U;
        if (q > 0xFFU) q = 0xFFU;
        return (uint16_t)(0x600U | q);
    }
    {
        uint32_t q = (x100 >= 2550000U) ? 0xFFU : ((x100 + 5000U) / 10000U);
        return (uint16_t)(0x700U | q);
    }
}

static uint32_t gain11_decode_x100(uint16_t code) {
    if ((code & 0x400U) == 0U) return (uint32_t)(code & 0x3FFU) * 10U;
    if ((code & 0x200U) == 0U) return (uint32_t)(code & 0x1FFU) * 100U;
    if ((code & 0x100U) == 0U) return (uint32_t)(code & 0xFFU) * 1000U;
    return (uint32_t)(code & 0xFFU) * 10000U;
}

/* 11 位自适应陀螺阻尼 Kd 编码（0..10000.00，高 4 位为 0 时 0..127 与旧 v6/v7 7 位完全同码）：
 *   0..1023    : 0 .. 1023.00      步进 1.00
 *   1024..1921 : 1030 .. 10000.00  步进 10.0 */
static uint16_t kd11_encode_x100(uint32_t x100) {
    uint32_t whole = (x100 + 50U) / 100U;
    if (whole <= 1023U) return (uint16_t)whole;
    if (whole <= 1030U) return 1024U;
    if (whole >= 10000U) return 1921U;
    return (uint16_t)(1024U + ((whole - 1030U + 5U) / 10U));
}

static uint32_t kd11_decode_x100(uint16_t code) {
    code &= 0x7FFU;
    if (code <= 1023U) return (uint32_t)code * 100U;
    if (code > 1921U) code = 1921U;
    return (1030U + (uint32_t)(code - 1024U) * 10U) * 100U;
}

static uint16_t quantize_step(uint16_t v, uint16_t step) {
    return (uint16_t)(((uint32_t)v + (step / 2U)) / step);
}

static uint32_t err_slow_encode(uint8_t pct) {
    if (pct == 0U) return 1U;
    if (pct == 30U) return 2U;
    if (pct == 60U) return 3U;
    return 0U;
}

static uint8_t err_slow_decode(uint32_t code) {
    switch (code & 3U) {
    case 1U: return 0U;
    case 2U: return 30U;
    case 3U: return 60U;
    default: return 100U;
    }
}

/* 把一对合法曲率阈值 (gentle < sharp) 组合编号为 0..1710 的 11 位码，
 * 利用有序约束在 Flash 中比单独存两个 6 位码省 1 位。 */
static uint32_t thresh_pair_encode(uint16_t gentle_x100, uint16_t sharp_x100) {
    uint32_t g = ((uint32_t)gentle_x100 - TRACK_BAND_THRESH_MIN_X100) / TRACK_BAND_THRESH_STEP_X100;
    uint32_t sc = ((uint32_t)sharp_x100 - TRACK_BAND_THRESH_MIN_X100) / TRACK_BAND_THRESH_STEP_X100;
    uint32_t rank = 0U, i;
    for (i = 0U; i < g; i++) rank += 58U - i;
    rank += sc - g - 1U;
    return rank;
}

static void thresh_pair_decode(uint32_t rank, uint16_t *gentle_x100, uint16_t *sharp_x100) {
    uint32_t g = 0U, sc;
    while (g < 58U) {
        const uint32_t cnt = 58U - g;
        if (rank < cnt) break;
        rank -= cnt;
        g++;
    }
    sc = g + 1U + rank;
    if (sc > 58U) sc = 58U;
    *gentle_x100 = (uint16_t)(TRACK_BAND_THRESH_MIN_X100 + g * TRACK_BAND_THRESH_STEP_X100);
    *sharp_x100 = (uint16_t)(TRACK_BAND_THRESH_MIN_X100 + sc * TRACK_BAND_THRESH_STEP_X100);
}

static int valid_nav(const TrackNavParams *n) {
    return n->stanley_enable <= 1U &&
           n->vision_lag_ms <= 80U &&
           n->gyro_kd_x100 <= TRACK_GYRO_KD_MAX_X100 &&
           n->k_y_x100 <= 1500U &&
           n->ff_gain_x100 <= 200U &&
           n->vis_alpha_x100 >= 5U && n->vis_alpha_x100 <= 100U &&
           n->v0_x100 >= 5U && n->v0_x100 <= 100U &&
           n->ay_max_x100 >= 250U && n->ay_max_x100 <= 2500U &&
           (n->ay_max_x100 % 50U) == 0U &&
           n->gentle_speed_x100 >= 20U && n->gentle_speed_x100 <= 300U &&
           n->sharp_speed_x100 >= 20U && n->sharp_speed_x100 <= 300U &&
           n->gentle_thresh_x100 >= TRACK_BAND_THRESH_MIN_X100 &&
           n->gentle_thresh_x100 <= TRACK_BAND_THRESH_MAX_X100 &&
           ((n->gentle_thresh_x100 - TRACK_BAND_THRESH_MIN_X100) % TRACK_BAND_THRESH_STEP_X100) == 0U &&
           n->sharp_thresh_x100 >= TRACK_BAND_THRESH_MIN_X100 &&
           n->sharp_thresh_x100 <= TRACK_BAND_THRESH_MAX_X100 &&
           ((n->sharp_thresh_x100 - TRACK_BAND_THRESH_MIN_X100) % TRACK_BAND_THRESH_STEP_X100) == 0U &&
           n->gentle_thresh_x100 < n->sharp_thresh_x100 &&
           n->curve_slow_enable <= 1U &&
           (n->err_slow_pct == 0U || n->err_slow_pct == 30U ||
            n->err_slow_pct == 60U || n->err_slow_pct == 100U) &&
           n->curve_min_outer_rpm >= 100U && n->curve_min_outer_rpm <= 800U &&
           n->curve_max_outer_rpm >= 100U && n->curve_max_outer_rpm <= 900U &&
           n->curve_min_outer_rpm <= n->curve_max_outer_rpm &&
           n->pure_stanley_enable <= 1U;
}

static int valid_lap(const TrackLapProfile *l) {
    return l->lap1_rpm >= TRACK_MIN_RPM && l->lap1_rpm <= TRACK_MAX_RPM &&
           l->lap1_lookahead_px >= TRACK_LOOKAHEAD_MIN_PX && l->lap1_lookahead_px <= TRACK_LOOKAHEAD_MAX_PX &&
           l->lap1_ring_rpm >= TRACK_MIN_RPM && l->lap1_ring_rpm <= TRACK_MAX_RPM &&
           l->lap1_ring_lookahead_px >= TRACK_LOOKAHEAD_MIN_PX && l->lap1_ring_lookahead_px <= TRACK_RING_LOOKAHEAD_MAX_PX &&
           l->lap2_rpm >= TRACK_MIN_RPM && l->lap2_rpm <= TRACK_MAX_RPM &&
           l->lap2_lookahead_px >= TRACK_LOOKAHEAD_MIN_PX && l->lap2_lookahead_px <= TRACK_LOOKAHEAD_MAX_PX &&
           l->lap2_ring_rpm >= TRACK_MIN_RPM && l->lap2_ring_rpm <= TRACK_MAX_RPM &&
           l->lap2_ring_lookahead_px >= TRACK_LOOKAHEAD_MIN_PX && l->lap2_ring_lookahead_px <= TRACK_RING_LOOKAHEAD_MAX_PX &&
           l->sudoku_rpm >= TRACK_MIN_RPM && l->sudoku_rpm <= TRACK_MAX_RPM &&
           l->sudoku_lookahead_px >= TRACK_LOOKAHEAD_MIN_PX && l->sudoku_lookahead_px <= TRACK_LOOKAHEAD_MAX_PX &&
           l->sudoku_entry_back_cm <= TRACK_SUDOKU_ENTRY_BACK_MAX_CM &&
           (l->sudoku_entry_back_cm % TRACK_SUDOKU_ENTRY_BACK_STEP_CM) == 0U &&
           l->yellow_rpm >= TRACK_MIN_RPM && l->yellow_rpm <= TRACK_MAX_RPM &&
           l->yellow_offset_cm >= TRACK_YELLOW_OFFSET_MIN_CM &&
           l->yellow_offset_cm <= TRACK_YELLOW_OFFSET_MAX_CM &&
           l->gap_out_accel_x100 >= TRACK_GAP_OUT_ACCEL_MIN_X100 &&
           l->gap_out_accel_x100 <= TRACK_GAP_OUT_ACCEL_MAX_X100 &&
           (l->gap_out_accel_x100 % TRACK_GAP_OUT_ACCEL_STEP_X100) == 0U &&
           l->ring_out_accel_x100 >= TRACK_RING_OUT_ACCEL_MIN_X100 &&
           l->ring_out_accel_x100 <= TRACK_RING_OUT_ACCEL_MAX_X100 &&
           (l->ring_out_accel_x100 % TRACK_RING_OUT_ACCEL_STEP_X100) == 0U &&
           (l->gap_rpm == 0U || (l->gap_rpm >= TRACK_MIN_RPM && l->gap_rpm <= TRACK_MAX_RPM)) &&
           l->diff_out_pct <= TRACK_DIFF_MAX_PCT && l->diff_in_pct <= TRACK_DIFF_MAX_PCT &&
           (l->diff_out_pct > 0U || l->diff_in_pct > 0U);
}

static uint8_t rpm_encode_step5(uint16_t rpm) {
    if (rpm < TRACK_MIN_RPM) rpm = TRACK_MIN_RPM;
    if (rpm > TRACK_MAX_RPM) rpm = TRACK_MAX_RPM;
    return (uint8_t)quantize_step((uint16_t)(rpm - TRACK_MIN_RPM), 5U);
}

static uint16_t rpm_decode_step5(uint32_t code) {
    return (uint16_t)(TRACK_MIN_RPM + (code & 0xFFU) * 5U);
}

static int valid_ring(const TrackRingParams *r) {
    return r->yaw_ki_x100 <= 50000U &&
           r->gyro_kd_x100 <= TRACK_GYRO_KD_MAX_X100 &&
           r->k_y_x100 <= 1500U;
}

static int valid_speed_triplet(const float g[3]) {
    if (!isfinite(g[0]) || g[0] < 0.0f) return 0;
    if (!isfinite(g[1]) || g[1] < 0.0f || g[1] > 655.35f) return 0;
    if (!isfinite(g[2]) || g[2] < 0.0f || g[2] > 655.35f) return 0;
    return 1;
}

static int valid(const CarParams *p) {
    unsigned w, s;
    for(w=0;w<2;w++) {
        if(!valid_speed_triplet(p->gain[w])) return 0;
    }
    for(s=0;s<TRACK_SLOT_COUNT;s++) {
        if(!valid_speed_triplet(p->speed_pid[s])) return 0;
        if(!valid_curve(&p->curve_slot[s])) return 0;
    }
    if(!isfinite(p->yaw_kp) || p->yaw_kp<0.0f) return 0;
    if(!isfinite(p->yaw_ki) || p->yaw_ki<0.0f || p->yaw_ki>500.0f) return 0;
    if(!isfinite(p->yaw_kp_lap2) || p->yaw_kp_lap2<0.0f) return 0;
    if(!isfinite(p->yaw_ki_lap2) || p->yaw_ki_lap2<0.0f || p->yaw_ki_lap2>500.0f) return 0;
    return p->curve_enable <= 1U && p->yaw_enable <= 1U && p->yaw_enable_lap2 <= 1U &&
           valid_curve(&p->curve) && valid_nav(&p->nav) && valid_nav(&p->nav_lap2) &&
           valid_lap(&p->lap) && valid_ring(&p->ring_lap[0]) && valid_ring(&p->ring_lap[1]);
}

void CarParams_InitDefaults(CarParams *p) {
    unsigned w, s;
    if (!p) return;
    memset(p, 0, sizeof *p);
    for (w = 0U; w < 2U; ++w) {
        p->gain[w][0] = PID_DEFAULT_KP;
        p->gain[w][1] = PID_DEFAULT_KI;
        p->gain[w][2] = PID_DEFAULT_KD;
    }
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
        p->speed_pid[s][0] = PID_DEFAULT_KP;
        p->speed_pid[s][1] = PID_DEFAULT_KI;
        p->speed_pid[s][2] = PID_DEFAULT_KD;
        Track_CurveDefaults(&p->curve_slot[s]);
    }
    Track_CurveDefaults(&p->curve);
    p->curve_enable = 1U;
    p->yaw_enable = 1U;
    p->yaw_kp = TRACK_YAW_KP;
    p->yaw_ki = TRACK_YAW_KI;
    p->yaw_enable_lap2 = 1U;
    p->yaw_kp_lap2 = TRACK_YAW_KP;
    p->yaw_ki_lap2 = TRACK_YAW_KI;
    Track_NavDefaults(&p->nav);
    Track_NavDefaults(&p->nav_lap2);
    Track_LapDefaults(&p->lap);
    Track_RingDefaults(&p->ring_lap[0]);
    Track_RingDefaults(&p->ring_lap[1]);
    p->ring_lap[0].rpm = p->lap.lap1_ring_rpm;
    p->ring_lap[0].rpm_lap2 = p->lap.lap2_ring_rpm;
    p->ring_lap[1].rpm = p->lap.lap2_ring_rpm;
    p->ring_lap[1].rpm_lap2 = p->lap.lap2_ring_rpm;
}

void CarParams_Capture(const Car_Core *c, CarParams *p) {
    unsigned w, s;
    CarParams_InitDefaults(p);
    for(w=0;w<2;w++) { p->gain[w][0]=c->pid_speed[w].kp; p->gain[w][1]=c->pid_speed[w].ki; p->gain[w][2]=c->pid_speed[w].kd; }
    for(s=0;s<TRACK_SLOT_COUNT;s++) {
        p->speed_pid[s][0]=c->pid_speed[0].kp;
        p->speed_pid[s][1]=c->pid_speed[0].ki;
        p->speed_pid[s][2]=c->pid_speed[0].kd;
    }
    /* 偏航率增益与开关在 Car_Core 里；从未写过命令 9/菜单时按编译默认值。 */
    p->yaw_enable = (!c->yaw_configured || c->yaw_enable) ? 1U : 0U;
    p->yaw_kp = c->yaw_configured ? c->yaw_kp : TRACK_YAW_KP;
    p->yaw_ki = c->yaw_configured ? c->yaw_ki : TRACK_YAW_KI;
    p->yaw_enable_lap2 = p->yaw_enable;
    p->yaw_kp_lap2 = p->yaw_kp;
    p->yaw_ki_lap2 = p->yaw_ki;
}

int CarParams_Apply(Car_Core *c,const CarParams *p) {
    Car_Core next;
    unsigned w;
    if(c->state!=CAR_STOP || !valid(p)) return 0;
    next=*c;
    for(w=0;w<2;w++) if(Car_SetPid(&next,w,p->gain[w][0],p->gain[w][1],p->gain[w][2])) return 0;
    if(Car_SetYaw(&next, p->yaw_enable ? 1U : 0U, p->yaw_kp, p->yaw_ki)) return 0;
    *c=next; return 1;
}

static int nav_equal(const TrackNavParams *a, const TrackNavParams *b) {
    return a->stanley_enable == b->stanley_enable &&
           a->vision_lag_ms == b->vision_lag_ms &&
           kd11_encode_x100(a->gyro_kd_x100) == kd11_encode_x100(b->gyro_kd_x100) &&
           gain11_encode_x100(a->k_psi_x100) == gain11_encode_x100(b->k_psi_x100) &&
           gain11_encode_x100(a->heading_kp_x100) == gain11_encode_x100(b->heading_kp_x100) &&
           quantize_step(a->k_y_x100, 10U) == quantize_step(b->k_y_x100, 10U) &&
           quantize_step(a->ff_gain_x100, 5U) == quantize_step(b->ff_gain_x100, 5U) &&
           quantize_step(a->vis_alpha_x100, 5U) == quantize_step(b->vis_alpha_x100, 5U) &&
           quantize_step(a->v0_x100, 5U) == quantize_step(b->v0_x100, 5U) &&
           quantize_step(a->ay_max_x100, 50U) == quantize_step(b->ay_max_x100, 50U) &&
           quantize_step(a->gentle_speed_x100, 10U) == quantize_step(b->gentle_speed_x100, 10U) &&
           quantize_step(a->sharp_speed_x100, 10U) == quantize_step(b->sharp_speed_x100, 10U) &&
           a->gentle_thresh_x100 == b->gentle_thresh_x100 &&
           a->sharp_thresh_x100 == b->sharp_thresh_x100 &&
           quantize_step((uint16_t)(a->curve_min_outer_rpm - 100U), 50U) ==
               quantize_step((uint16_t)(b->curve_min_outer_rpm - 100U), 50U) &&
           quantize_step((uint16_t)(a->curve_max_outer_rpm - 100U), 5U) ==
               quantize_step((uint16_t)(b->curve_max_outer_rpm - 100U), 5U) &&
           a->curve_slow_enable == b->curve_slow_enable &&
           err_slow_encode(a->err_slow_pct) == err_slow_encode(b->err_slow_pct) &&
           a->pure_stanley_enable == b->pure_stanley_enable;
}

static int ring_equal(const TrackRingParams *a, const TrackRingParams *b) {
    return gain16_encode_x100(a->yaw_kp_x100) == gain16_encode_x100(b->yaw_kp_x100) &&
           a->yaw_ki_x100 == b->yaw_ki_x100 &&
           gain16_encode_x100(a->gyro_kd_x100) == gain16_encode_x100(b->gyro_kd_x100) &&
           gain16_encode_x100(a->k_psi_x100) == gain16_encode_x100(b->k_psi_x100) &&
           a->k_y_x100 == b->k_y_x100;
}

static int speed_triplet_equal(const float a[3], const float b[3]) {
    return gain16_encode(a[0]) == gain16_encode(b[0]) &&
           u16_round100(a[1]) == u16_round100(b[1]) &&
           u16_round100(a[2]) == u16_round100(b[2]);
}

int CarParams_Equal(const CarParams *a,const CarParams *b) {
    unsigned w, s;
    for(w=0;w<2;w++) {
        if(!speed_triplet_equal(a->gain[w], b->gain[w])) return 0;
    }
    for(s=1;s<TRACK_SLOT_COUNT;s++) {
        if(!speed_triplet_equal(a->speed_pid[s], b->speed_pid[s])) return 0;
        if(quantize_step(a->curve_slot[s].curve_limit_milli, 100U) !=
               quantize_step(b->curve_slot[s].curve_limit_milli, 100U) ||
           quantize_step(a->curve_slot[s].omega_limit_milli, 100U) !=
               quantize_step(b->curve_slot[s].omega_limit_milli, 100U)) return 0;
    }
    return a->curve_enable==b->curve_enable && a->yaw_enable==b->yaw_enable &&
           a->yaw_enable_lap2==b->yaw_enable_lap2 &&
           gain16_encode(a->yaw_kp)==gain16_encode(b->yaw_kp) &&
           u16_round100(a->yaw_ki)==u16_round100(b->yaw_ki) &&
           gain16_encode(a->yaw_kp_lap2)==gain16_encode(b->yaw_kp_lap2) &&
           u16_round100(a->yaw_ki_lap2)==u16_round100(b->yaw_ki_lap2) &&
           memcmp(&a->curve,&b->curve,sizeof a->curve)==0 &&
           nav_equal(&a->nav, &b->nav) &&
           nav_equal(&a->nav_lap2, &b->nav_lap2) &&
           ring_equal(&a->ring_lap[0], &b->ring_lap[0]) &&
           ring_equal(&a->ring_lap[1], &b->ring_lap[1]) &&
           rpm_encode_step5(a->lap.lap1_rpm)==rpm_encode_step5(b->lap.lap1_rpm) &&
           a->lap.lap1_lookahead_px==b->lap.lap1_lookahead_px &&
           rpm_encode_step5(a->lap.lap1_ring_rpm)==rpm_encode_step5(b->lap.lap1_ring_rpm) &&
           a->lap.lap1_ring_lookahead_px==b->lap.lap1_ring_lookahead_px &&
           rpm_encode_step5(a->lap.lap2_rpm)==rpm_encode_step5(b->lap.lap2_rpm) &&
           a->lap.lap2_lookahead_px==b->lap.lap2_lookahead_px &&
           rpm_encode_step5(a->lap.lap2_ring_rpm)==rpm_encode_step5(b->lap.lap2_ring_rpm) &&
           a->lap.lap2_ring_lookahead_px==b->lap.lap2_ring_lookahead_px &&
           rpm_encode_step5(a->lap.sudoku_rpm)==rpm_encode_step5(b->lap.sudoku_rpm) &&
           a->lap.sudoku_lookahead_px==b->lap.sudoku_lookahead_px &&
           Track_ClampSudokuEntryBackCm(a->lap.sudoku_entry_back_cm) ==
               Track_ClampSudokuEntryBackCm(b->lap.sudoku_entry_back_cm) &&
           rpm_encode_step5(a->lap.yellow_rpm)==rpm_encode_step5(b->lap.yellow_rpm) &&
           a->lap.yellow_offset_cm == b->lap.yellow_offset_cm &&
           Track_ClampGapOutAccelX100(a->lap.gap_out_accel_x100) ==
               Track_ClampGapOutAccelX100(b->lap.gap_out_accel_x100) &&
           Track_ClampRingOutAccelX100(a->lap.ring_out_accel_x100) ==
               Track_ClampRingOutAccelX100(b->lap.ring_out_accel_x100) &&
           (a->lap.gap_rpm == 0U ? 0U : (unsigned)rpm_encode_step5(a->lap.gap_rpm) + 1U) ==
           (b->lap.gap_rpm == 0U ? 0U : (unsigned)rpm_encode_step5(b->lap.gap_rpm) + 1U) &&
           a->lap.diff_out_pct == b->lap.diff_out_pct &&
           a->lap.diff_in_pct == b->lap.diff_in_pct;
}

/*
 * 函数名称：crc_words
 * 函数功能：对前 count 个 32 位字计算 IEEE CRC32（v1..v6 为 14 字，v7 为 30 字）。
 */
static uint32_t crc_words(const uint32_t *words, unsigned count) {
    uint32_t c=0xffffffffU;
    unsigned i,b,bit;
    for(i=0;i<count;i++) for(b=0;b<4;b++) {
        c ^= (words[i]>>(b*8))&255U;
        for(bit=0;bit<8;bit++) c=(c>>1)^((c&1U)?0xedb88320U:0U);
    }
    return ~c;
}

static uint32_t crc(const uint32_t *words) {
    return crc_words(words, 14U);
}

/* v1..v6 旧记录升迁至 v7 完整结构：保留所有已调旧值，二圈与环岛未独立项平滑继承。 */
static void fill_legacy_v7_defaults(CarParams *p) {
    unsigned s;
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s) {
        p->speed_pid[s][0] = p->gain[0][0];
        p->speed_pid[s][1] = p->gain[0][1];
        p->speed_pid[s][2] = p->gain[0][2];
        p->curve_slot[s] = p->curve;
    }
    p->yaw_enable_lap2 = p->yaw_enable;
    p->yaw_kp_lap2 = p->yaw_kp;
    p->yaw_ki_lap2 = p->yaw_ki;
    p->nav_lap2 = p->nav;
    Track_RingDefaults(&p->ring_lap[0]);
    Track_RingDefaults(&p->ring_lap[1]);
    p->ring_lap[0].rpm = p->lap.lap1_ring_rpm;
    p->ring_lap[0].rpm_lap2 = p->lap.lap2_ring_rpm;
    p->ring_lap[1].rpm = p->lap.lap2_ring_rpm;
    p->ring_lap[1].rpm_lap2 = p->lap.lap2_ring_rpm;
}

static void decode_v6_core_words(const uint32_t *r, CarParams *p) {
    uint32_t yellow_code = (r[3] >> 8) & 0xFFU;
    Track_CurveDefaults(&p->curve);
    Track_NavDefaults(&p->nav);
    p->lap.yellow_rpm = (yellow_code == 0U)
                      ? (uint16_t)TRACK_YELLOW_DEFAULT_RPM
                      : rpm_decode_step5(yellow_code - 1U);
    p->gain[0][0]=gain16_decode((uint16_t)(r[4]&0xFFFFU));
    p->gain[0][1]=(float)(r[4]>>16)/100.0f;
    p->gain[0][2]=(float)(r[5]&0xFFFFU)/100.0f;
    p->gain[1][0]=gain16_decode((uint16_t)(r[5]>>16));
    p->gain[1][1]=(float)(r[6]&0xFFFFU)/100.0f;
    p->gain[1][2]=(float)(r[6]>>16)/100.0f;

    p->lap.lap1_rpm=rpm_decode_step5(r[7]);
    p->lap.lap1_lookahead_px=(uint16_t)((r[7]>>8)&0x1FFU);
    p->lap.lap1_ring_rpm=rpm_decode_step5(r[7]>>17);
    p->lap.lap1_ring_lookahead_px=(uint16_t)(((r[7]>>25)&0x7FU) | (((r[9]>>17)&3U)<<7));

    p->lap.lap2_rpm=rpm_decode_step5(r[8]);
    p->lap.lap2_lookahead_px=(uint16_t)((r[8]>>8)&0x1FFU);
    p->lap.lap2_ring_rpm=rpm_decode_step5(r[8]>>17);
    p->lap.lap2_ring_lookahead_px=(uint16_t)(((r[8]>>25)&0x7FU) | (((r[9]>>19)&3U)<<7));

    p->lap.sudoku_rpm=rpm_decode_step5(r[9]);
    p->lap.sudoku_lookahead_px=(uint16_t)((r[9]>>8)&0x1FFU);
    p->nav.vis_alpha_x100=(uint16_t)(((r[9]>>21)&0x1FU)*5U);
    p->nav.ff_gain_x100=(uint16_t)(((r[9]>>26)&0x3FU)*5U);

    p->yaw_kp=gain16_decode((uint16_t)(r[10]&0xFFFFU));
    p->yaw_ki=(float)(r[10]>>16)/100.0f;

    p->nav.k_psi_x100=gain11_decode_x100((uint16_t)(r[11]&0x7FFU));
    p->nav.heading_kp_x100=gain11_decode_x100((uint16_t)((r[11]>>11)&0x7FFU));
    p->nav.gyro_kd_x100=(uint16_t)(((r[11]>>22)&0x7FU)*100U);
    p->curve_enable=(uint8_t)((r[11]>>29)&1U);
    p->yaw_enable=(uint8_t)((r[11]>>30)&1U);
    p->nav.stanley_enable=(uint8_t)((r[11]>>31)&1U);

    p->nav.vision_lag_ms=(uint8_t)(r[12]&0x7FU);
    p->nav.v0_x100=(uint16_t)(((r[12]>>7)&0x1FU)*5U);
    /* v13 起该 6 位改存 a_lat_limit（步进 0.5 m/s²）；旧记录在 decode_v7 用默认 10 m/s²。 */
    p->nav.k_y_x100=(uint16_t)(((r[12]>>18)&0xFFU)*10U);
    p->nav.curve_slow_enable=((r[12]>>26)&1U) ? 0U : 1U;
    p->nav.curve_min_outer_rpm=(r[1]>=10U && r[1]<=17U)?(uint16_t)(100U+(((r[12]>>27)&0x0FU)*50U)):(uint16_t)TRACK_CORNER_MIN_OUTER_RPM;
    p->nav.pure_stanley_enable=(uint8_t)((r[12]>>31)&1U);

    p->curve.curve_limit_milli=(uint16_t)((r[13]&0xFFU)*100U);
    p->curve.omega_limit_milli=(uint16_t)(((r[13]>>8)&0xFFU)*100U);
    p->nav.gentle_speed_x100=(uint16_t)(((r[13]>>16)&0x7FU)*10U);
    p->nav.sharp_speed_x100=(uint16_t)(((r[13]>>23)&0x7FU)*10U);
    if (r[1] <= 10U) {
        /* v4..v10 这两个槽是已删除的入弯减速率/出弯加速率，不能当速度用。 */
        p->nav.gentle_speed_x100=(uint16_t)(TRACK_GENTLE_SPEED_DEFAULT_MPS*100.0f+0.5f);
        p->nav.sharp_speed_x100=(uint16_t)(TRACK_SHARP_SPEED_DEFAULT_MPS*100.0f+0.5f);
    }
    p->nav.err_slow_pct=err_slow_decode((r[13]>>30)&3U);
}

/*
 * 函数名称：decode
 * 函数功能：校验一条 16 字记录并解出 6 个增益。
 * 参数说明：r —— 16 字记录；p —— 解出的参数。
 * 返回参数：1 有效；0 无效（magic/版本/个数/commit/CRC 任一不符，或增益非法）。
 * 备注信息：检查顺序是“便宜的在前、贵的在后”：magic -> 版本 -> 个数 ->
 *           commit -> CRC -> 数值范围。commit 在 CRC 之前查，
 *           这样“写了一半”的记录不必算 CRC 就能快速丢弃。
 */
static int decode(const uint32_t *r,CarParams *p) {
    uint32_t w;
    if(r[0]!=PID_PARAM_MAGIC || r[15]!=PID_PARAM_COMMIT || r[14]!=crc(r)) return 0;
    Track_LapDefaults(&p->lap);
    if(r[1]<=4U) {
        memcpy(p->gain,r+4,sizeof p->gain);
    }
    if(r[1]==1U && r[3]==6U) {
        /* v1：只有 6 个增益，曲率/角速度/导航/分圈参数取默认。 */
        Track_CurveDefaults(&p->curve);
        p->curve_enable=1U; p->yaw_enable=1U;
        p->yaw_kp=TRACK_YAW_KP; p->yaw_ki=TRACK_YAW_KI;
        Track_NavDefaults(&p->nav);
    } else if(r[1]==2U && r[3]==9U && r[13]==0xffffffffU) {
        /* v2：w[10..12] 打包 6 个 uint16，w[13] 保留 0xFFFFFFFF。 */
        Track_CurveDefaults(&p->curve);
        p->curve.tau_straight_ms=(uint16_t)(r[10]&0xffffU);
        p->curve.tau_medium_ms=(uint16_t)(r[10]>>16);
        p->curve.tau_sharp_ms=(uint16_t)(r[11]&0xffffU);
        p->curve.kappa1_milli=(uint16_t)(r[11]>>16);
        p->curve.kappa2_milli=(uint16_t)(r[12]&0xffffU);
        p->curve.rate_milli=(uint16_t)(r[12]>>16);
        p->curve_enable=1U; p->yaw_enable=1U;
        p->yaw_kp=TRACK_YAW_KP; p->yaw_ki=TRACK_YAW_KI;
        Track_NavDefaults(&p->nav);
    } else if(r[1]==3U && r[3]==10U) {
        /* v3：w[13] 保存开关和两个限幅，角速度Kp/Ki与导航参数回退默认。 */
        Track_CurveDefaults(&p->curve);
        p->curve.tau_straight_ms=(uint16_t)(r[10]&0xffffU);
        p->curve.tau_medium_ms=(uint16_t)(r[10]>>16);
        p->curve.tau_sharp_ms=(uint16_t)(r[11]&0xffffU);
        p->curve.kappa1_milli=(uint16_t)(r[11]>>16);
        p->curve.kappa2_milli=(uint16_t)(r[12]&0xffffU);
        p->curve.rate_milli=(uint16_t)(r[12]>>16);
        w=r[13];
        if((w>>24)!=0U || (w&0xFCU)!=0U) return 0;
        p->curve_enable=(uint8_t)(w&1U);
        p->yaw_enable=(uint8_t)((w>>1)&1U);
        p->curve.curve_limit_milli=(uint16_t)(((w>>8)&0xFFU)*100U);
        p->curve.omega_limit_milli=(uint16_t)(((w>>16)&0xFFU)*100U);
        p->yaw_kp=TRACK_YAW_KP; p->yaw_ki=TRACK_YAW_KI;
        Track_NavDefaults(&p->nav);
    } else if((r[1]==4U || r[1]==5U) && r[3]==10U) {
        /* v4/v5：r[10..13] 紧凑打包角速度Kp/Ki/Kd、转向限幅、开关与全部 TrackNavParams；
         * v5 额外把 6 个速度环增益按 ×100 打包进 r[4..6]，并用 r[7..9] 掉电保存分圈与数独配置。 */
        if(r[1]==5U) {
            p->gain[0][0]=(float)(r[4]&0xFFFFU)/100.0f;
            p->gain[0][1]=(float)(r[4]>>16)/100.0f;
            p->gain[0][2]=(float)(r[5]&0xFFFFU)/100.0f;
            p->gain[1][0]=(float)(r[5]>>16)/100.0f;
            p->gain[1][1]=(float)(r[6]&0xFFFFU)/100.0f;
            p->gain[1][2]=(float)(r[6]>>16)/100.0f;
            p->lap.lap1_rpm=rpm_decode_step5(r[7]);
            p->lap.lap1_lookahead_px=(uint16_t)(((r[7]>>8)&0xFFU) | (((r[9]>>16)&3U)<<8));
            p->lap.lap1_ring_rpm=rpm_decode_step5(r[7]>>16);
            p->lap.lap1_ring_lookahead_px=(uint16_t)(((r[7]>>24)&0xFFU) | (((r[9]>>18)&3U)<<8));
            p->lap.lap2_rpm=rpm_decode_step5(r[8]);
            p->lap.lap2_lookahead_px=(uint16_t)(((r[8]>>8)&0xFFU) | (((r[9]>>20)&3U)<<8));
            p->lap.lap2_ring_rpm=rpm_decode_step5(r[8]>>16);
            p->lap.lap2_ring_lookahead_px=(uint16_t)(((r[8]>>24)&0xFFU) | (((r[9]>>22)&3U)<<8));
            p->lap.sudoku_rpm=rpm_decode_step5(r[9]);
            p->lap.sudoku_lookahead_px=(uint16_t)(((r[9]>>8)&0xFFU) | (((r[9]>>24)&3U)<<8));
            if((r[9]>>26)!=0U) return 0;
        }
        Track_CurveDefaults(&p->curve);
        Track_NavDefaults(&p->nav);
        p->yaw_kp=(float)(r[10]&0x7FFU)/100.0f;
        p->yaw_ki=(float)((r[10]>>11)&0xFFFFU)/100.0f;
        p->nav.vis_alpha_x100=(uint16_t)(((r[10]>>27)&0x1FU)*5U);

        p->nav.gyro_kd_x100=(uint16_t)((r[11]&0x7FU)*100U);
        p->nav.k_psi_x100=(uint16_t)(((r[11]>>7)&0xFFU)*10U);
        p->nav.k_y_x100=(uint16_t)(((r[11]>>15)&0xFFU)*10U);
        p->nav.ff_gain_x100=(uint16_t)(((r[11]>>23)&0x3FU)*5U);
        p->curve_enable=(uint8_t)((r[11]>>29)&1U);
        p->yaw_enable=(uint8_t)((r[11]>>30)&1U);
        p->nav.stanley_enable=(uint8_t)((r[11]>>31)&1U);

        p->nav.vision_lag_ms=(uint8_t)(r[12]&0x7FU);
        p->nav.v0_x100=(uint16_t)(((r[12]>>7)&0x1FU)*5U);
        p->nav.ay_max_x100=(uint16_t)(((r[12]>>12)&0x3FU)*10U);
        p->nav.heading_kp_x100=(uint16_t)(((r[12]>>18)&0xFFU)*10U);
        p->nav.curve_slow_enable=((r[12]>>26)&1U) ? 0U : 1U;
        p->nav.curve_min_outer_rpm=(r[1]>=10U && r[1]<=17U)?(uint16_t)(100U+(((r[12]>>27)&0x0FU)*50U)):(uint16_t)TRACK_CORNER_MIN_OUTER_RPM;
        p->nav.pure_stanley_enable=(uint8_t)((r[12]>>31)&1U);

        p->curve.curve_limit_milli=(uint16_t)((r[13]&0xFFU)*100U);
        p->curve.omega_limit_milli=(uint16_t)(((r[13]>>8)&0xFFU)*100U);
        p->nav.gentle_speed_x100=(uint16_t)(TRACK_GENTLE_SPEED_DEFAULT_MPS*100.0f+0.5f);
        p->nav.sharp_speed_x100=(uint16_t)(TRACK_SHARP_SPEED_DEFAULT_MPS*100.0f+0.5f);
        p->nav.err_slow_pct=err_slow_decode((r[13]>>30)&3U);
    } else if(r[1]==6U && (r[3]&0xFFU)==10U && (r[3]>>16)==0U) {
        /* v6：无上限速度环 Kp / 角速度环 Kp（16b 自适应编码）与 Kpsi / 航向锁 Kp（11b 自适应编码），
         * r[3][15:8] 保存 yellow_rpm（0=旧 v6 默认值，1..177=20..900 rpm 步进 5），满占 320+8 位无损往返。 */
        decode_v6_core_words(r, p);
    } else {
        return 0;
    }
    fill_legacy_v7_defaults(p);
    return valid(p);
}

/* 解码 128 字节（32 字）v7 记录：支持四态独立速度环/转向限幅、一二圈独立常态 PID/导航、一二圈独立环岛 PID。 */
static int decode_v7(const uint32_t r[32], CarParams *p) {
    unsigned s;
    if (r[0] != PID_PARAM_MAGIC ||
        r[1] < 7U || r[1] > 17U ||
        (r[3] & 0xFFU) != 32U ||
        (r[1] < 9U && (r[3] >> 16) != 0U) ||
        (r[1] >= 9U &&
         (((r[3] >> 16) & 0xFFU) > 160U || ((r[3] >> 24) & 0xFFU) > 160U)) ||
        (r[1] >= 10U &&
         (((r[12] >> 27) & 0x0FU) > 14U || ((r[21] >> 27) & 0x0FU) > 14U)) ||
        r[31] != PID_PARAM_COMMIT || r[30] != crc_words(r, 30U)) {
        return 0;
    }
    CarParams_InitDefaults(p);
    decode_v6_core_words(r, p);

    /* 槽 0 速度环与转向限幅与旧口径对齐。 */
    p->speed_pid[0][0] = p->gain[0][0];
    p->speed_pid[0][1] = p->gain[0][1];
    p->speed_pid[0][2] = p->gain[0][2];
    p->curve_slot[0] = p->curve;

    /* 槽 1（一圈环岛）/ 槽 2（二圈常态）/ 槽 3（二圈环岛）独立速度环。 */
    p->speed_pid[1][0] = gain16_decode((uint16_t)(r[14] & 0xFFFFU));
    p->speed_pid[1][1] = (float)(r[14] >> 16) / 100.0f;
    p->speed_pid[1][2] = (float)(r[15] & 0xFFFFU) / 100.0f;

    p->speed_pid[2][0] = gain16_decode((uint16_t)(r[16] & 0xFFFFU));
    p->speed_pid[2][1] = (float)(r[16] >> 16) / 100.0f;
    p->speed_pid[2][2] = (float)(r[15] >> 16) / 100.0f;

    p->speed_pid[3][0] = gain16_decode((uint16_t)(r[17] & 0xFFFFU));
    p->speed_pid[3][1] = (float)(r[17] >> 16) / 100.0f;
    p->speed_pid[3][2] = (float)(r[18] & 0xFFFFU) / 100.0f;

    /* 槽 1..3 独立转向限幅（保留其余兼容默认字段）。 */
    for (s = 1U; s < TRACK_SLOT_COUNT; ++s) Track_CurveDefaults(&p->curve_slot[s]);
    p->curve_slot[1].curve_limit_milli = (uint16_t)(((r[18] >> 16) & 0xFFU) * 100U);
    p->curve_slot[1].omega_limit_milli = (uint16_t)(((r[18] >> 24) & 0xFFU) * 100U);

    /* 二圈常态独立角速度环 + 航向与横向环全部 15 项 + 槽 2 转向限幅。 */
    p->yaw_kp_lap2 = gain16_decode((uint16_t)(r[19] & 0xFFFFU));
    p->yaw_ki_lap2 = (float)(r[19] >> 16) / 100.0f;

    Track_NavDefaults(&p->nav_lap2);
    p->nav_lap2.k_psi_x100      = gain11_decode_x100((uint16_t)(r[20] & 0x7FFU));
    p->nav_lap2.heading_kp_x100 = gain11_decode_x100((uint16_t)((r[20] >> 11) & 0x7FFU));
    p->nav_lap2.gyro_kd_x100    = (uint16_t)(((r[20] >> 22) & 0x7FU) * 100U);
    p->yaw_enable_lap2          = (uint8_t)((r[20] >> 30) & 1U);
    p->nav_lap2.stanley_enable  = (uint8_t)((r[20] >> 31) & 1U);

    p->nav_lap2.vision_lag_ms       = (uint8_t)(r[21] & 0x7FU);
    p->nav_lap2.v0_x100             = (uint16_t)(((r[21] >> 7) & 0x1FU) * 5U);
    p->nav_lap2.k_y_x100            = (uint16_t)(((r[21] >> 18) & 0xFFU) * 10U);
    p->nav_lap2.curve_slow_enable   = ((r[21] >> 26) & 1U) ? 0U : 1U;
    p->nav_lap2.curve_min_outer_rpm    = (r[1]>=10U && r[1]<=17U) ? (uint16_t)(100U + (((r[21] >> 27) & 0x0FU) * 50U)) : (uint16_t)TRACK_CORNER_MIN_OUTER_RPM;
    p->nav_lap2.pure_stanley_enable = (uint8_t)((r[21] >> 31) & 1U);

    p->curve_slot[2].curve_limit_milli = (uint16_t)((r[22] & 0xFFU) * 100U);
    p->curve_slot[2].omega_limit_milli = (uint16_t)(((r[22] >> 8) & 0xFFU) * 100U);
    p->nav_lap2.gentle_speed_x100      = (uint16_t)(((r[22] >> 16) & 0x7FU) * 10U);
    p->nav_lap2.sharp_speed_x100       = (uint16_t)(((r[22] >> 23) & 0x7FU) * 10U);
    if (r[1] <= 10U) {
        p->nav_lap2.gentle_speed_x100 = (uint16_t)(TRACK_GENTLE_SPEED_DEFAULT_MPS * 100.0f + 0.5f);
        p->nav_lap2.sharp_speed_x100  = (uint16_t)(TRACK_SHARP_SPEED_DEFAULT_MPS * 100.0f + 0.5f);
    }
    p->nav_lap2.err_slow_pct           = err_slow_decode((r[22] >> 30) & 3U);

    p->nav_lap2.vis_alpha_x100         = (uint16_t)((r[23] & 0x1FU) * 5U);
    p->nav_lap2.ff_gain_x100           = (uint16_t)(((r[23] >> 5) & 0x3FU) * 5U);
    p->curve_slot[3].curve_limit_milli = (uint16_t)(((r[23] >> 16) & 0xFFU) * 100U);
    p->curve_slot[3].omega_limit_milli = (uint16_t)(((r[23] >> 24) & 0xFFU) * 100U);

    /* 一圈环岛 [0] 与二圈环岛 [1] 独立闭环 PID。 */
    Track_RingDefaults(&p->ring_lap[0]);
    Track_RingDefaults(&p->ring_lap[1]);
    p->ring_lap[0].rpm         = p->lap.lap1_ring_rpm;
    p->ring_lap[0].rpm_lap2    = p->lap.lap2_ring_rpm;
    p->ring_lap[0].yaw_kp_x100 = gain16_decode_x100((uint16_t)(r[24] & 0xFFFFU));
    p->ring_lap[0].yaw_ki_x100 = (uint16_t)(r[24] >> 16);
    p->ring_lap[0].k_psi_x100  = gain16_decode_x100((uint16_t)(r[25] & 0xFFFFU));
    p->ring_lap[0].k_y_x100    = (uint16_t)((r[25] >> 16) & 0x7FFU);
    p->ring_lap[0].gyro_kd_x100 = gain16_decode_x100((uint16_t)(r[28] & 0xFFFFU));

    p->ring_lap[1].rpm         = p->lap.lap2_ring_rpm;
    p->ring_lap[1].rpm_lap2    = p->lap.lap2_ring_rpm;
    p->ring_lap[1].yaw_kp_x100 = gain16_decode_x100((uint16_t)(r[26] & 0xFFFFU));
    p->ring_lap[1].yaw_ki_x100 = (uint16_t)(r[26] >> 16);
    p->ring_lap[1].k_psi_x100  = gain16_decode_x100((uint16_t)(r[27] & 0xFFFFU));
    p->ring_lap[1].k_y_x100    = (uint16_t)((r[27] >> 16) & 0x7FFU);
    p->ring_lap[1].gyro_kd_x100 = gain16_decode_x100((uint16_t)(r[28] >> 16));

    /* r[29] 扩展打包（旧 v7 全 0 无缝兼容）：
     *   [7:0]   gap_rpm      (0=随圈速, 1..177=20..900 rpm 步进 5)
     *   [15:8]  diff_out_pct (0=默认 100%, 1..201=0..200%)
     *   [23:16] diff_in_pct  (0=默认 100%, 1..201=0..200%)
     *   [27:24] nav.gyro_kd 高 4 位（与 r[11][28:22] 拼成 11 位 0..10000.00）
     *   [31:28] nav_lap2.gyro_kd 高 4 位（与 r[20][28:22] 拼成 11 位 0..10000.00） */
    {
        uint32_t gap_code = r[29] & 0xFFU;
        uint32_t dout_code = (r[29] >> 8) & 0xFFU;
        uint32_t din_code = (r[29] >> 16) & 0xFFU;
        uint16_t kd1_code = (uint16_t)(((r[11] >> 22) & 0x7FU) | (((r[29] >> 24) & 0x0FU) << 7));
        uint16_t kd2_code = (uint16_t)(((r[20] >> 22) & 0x7FU) | (((r[29] >> 28) & 0x0FU) << 7));
        p->lap.gap_rpm      = (gap_code == 0U)  ? 0U : rpm_decode_step5(gap_code - 1U);
        p->lap.diff_out_pct = (dout_code == 0U) ? (uint16_t)TRACK_DIFF_DEFAULT_PCT : (uint16_t)(dout_code - 1U);
        p->lap.diff_in_pct  = (din_code == 0U)  ? (uint16_t)TRACK_DIFF_DEFAULT_PCT : (uint16_t)(din_code - 1U);
        p->nav.gyro_kd_x100      = kd11_decode_x100(kd1_code);
        p->nav_lap2.gyro_kd_x100 = kd11_decode_x100(kd2_code);
    }

    if (r[1] >= 10U && r[1] <= 16U) {
        p->nav.curve_max_outer_rpm = (uint16_t)(100U + ((r[3] >> 16) & 0xFFU) * 5U);
        p->nav_lap2.curve_max_outer_rpm = (uint16_t)(100U + ((r[3] >> 24) & 0xFFU) * 5U);
    }

    if (r[1] >= 13U) {
        /* v13/v14：侧向加速度上限 a_lat_limit（字段 ay_max_x100，250..2500，步进50）
         * 复用原 ay 的 6 位槽：code = a_lat_x100/50（5..50）。 */
        p->nav.ay_max_x100 = (uint16_t)(((r[12] >> 12) & 0x3FU) * 50U);
        p->nav_lap2.ay_max_x100 = (uint16_t)(((r[21] >> 12) & 0x3FU) * 50U);
    }
    /* 黄障右偏 / 出断加速 / 出环加速：默认值先填好，再按版本解码。 */
    p->lap.yellow_offset_cm = (uint16_t)TRACK_YELLOW_OFFSET_DEFAULT_CM;
    p->lap.gap_out_accel_x100 = (uint16_t)TRACK_GAP_OUT_ACCEL_DEFAULT_X100;
    p->lap.ring_out_accel_x100 = (uint16_t)TRACK_RING_OUT_ACCEL_DEFAULT_X100;
    p->lap.sudoku_entry_back_cm = (uint16_t)TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM;
    if (r[1] >= 17U) {
        /* v17：r[2] bits[16..28] 压缩打包 yoff(15..35)/gap_acc(2..20)/ring_acc(2..20) 混合进制；
         * r[2] bits[29..31] + r[20] bit29 + r[23] bit15 拼成 5 位 sudoku_entry_back_cm/5（0..20）。 */
        uint32_t comb = (r[2] >> 16) & 0x1FFFU;
        if (comb < 21U * 19U * 19U) {
            uint32_t ring_idx = comb % 19U; comb /= 19U;
            uint32_t gap_idx = comb % 19U; comb /= 19U;
            uint32_t yoff_idx = comb;
            if (yoff_idx <= 20U && gap_idx <= 18U) {
                p->lap.yellow_offset_cm = (uint16_t)(TRACK_YELLOW_OFFSET_MIN_CM + yoff_idx);
                p->lap.gap_out_accel_x100 = (uint16_t)((gap_idx + 2U) * TRACK_GAP_OUT_ACCEL_STEP_X100);
                p->lap.ring_out_accel_x100 = (uint16_t)((ring_idx + 2U) * TRACK_RING_OUT_ACCEL_STEP_X100);
            }
        }
        {
            uint32_t back_code = ((r[2] >> 29) & 0x07U) |
                                 (((r[20] >> 29) & 0x01U) << 3) |
                                 (((r[23] >> 15) & 0x01U) << 4);
            if (back_code <= (uint32_t)(TRACK_SUDOKU_ENTRY_BACK_MAX_CM / TRACK_SUDOKU_ENTRY_BACK_STEP_CM)) {
                p->lap.sudoku_entry_back_cm = (uint16_t)(back_code * TRACK_SUDOKU_ENTRY_BACK_STEP_CM);
            }
        }
    } else {
        /* v14+：r[2] bits[21:16] 存黄障右偏 cm（6 位足够 15..35；v15 之前高 2 位为 0，旧记录回退默认 23 cm）。 */
        if (r[1] >= 14U) {
            uint32_t off_cm = (r[2] >> 16) & 0x3FU;
            if (off_cm >= TRACK_YELLOW_OFFSET_MIN_CM && off_cm <= TRACK_YELLOW_OFFSET_MAX_CM) {
                p->lap.yellow_offset_cm = (uint16_t)off_cm;
            }
        }
        /* v15+：r[2] bits[28:24] 存出断加速上限（code=x100/10，2..20 -> 0.20..2.00 m/s²）；旧记录默认 0.60。 */
        if (r[1] >= 15U) {
            uint32_t acc_code = (r[2] >> 24) & 0x1FU;
            if (acc_code >= (TRACK_GAP_OUT_ACCEL_MIN_X100 / TRACK_GAP_OUT_ACCEL_STEP_X100) &&
                acc_code <= (TRACK_GAP_OUT_ACCEL_MAX_X100 / TRACK_GAP_OUT_ACCEL_STEP_X100)) {
                p->lap.gap_out_accel_x100 = (uint16_t)(acc_code * TRACK_GAP_OUT_ACCEL_STEP_X100);
            }
        }
        /* v16：出环加速上限 5 位 code 拆存 r[2] bits[23:22] + bits[31:29]（code=x100/10，2..20）；旧记录默认 0.60。 */
        if (r[1] >= 16U) {
            uint32_t ring_code = ((r[2] >> 22) & 0x03U) | (((r[2] >> 29) & 0x07U) << 2);
            if (ring_code >= (TRACK_RING_OUT_ACCEL_MIN_X100 / TRACK_RING_OUT_ACCEL_STEP_X100) &&
                ring_code <= (TRACK_RING_OUT_ACCEL_MAX_X100 / TRACK_RING_OUT_ACCEL_STEP_X100)) {
                p->lap.ring_out_accel_x100 = (uint16_t)(ring_code * TRACK_RING_OUT_ACCEL_STEP_X100);
            }
        }
    }
    if (r[1] >= 12U) {
        /* v12 及以后：每圈单独保存旧曲率阈值兼容字段（不参与控制）。 */
        (void)0;
        uint32_t pair1 = ((r[13] >> 26) & 0xFU) | (((r[25] >> 27) & 0x1FU) << 4) |
                         (((r[23] >> 11) & 3U) << 9);
        uint32_t pair2 = ((r[22] >> 26) & 0xFU) | (((r[27] >> 27) & 0x1FU) << 4) |
                         (((r[23] >> 13) & 3U) << 9);
        p->nav.gentle_speed_x100  = (uint16_t)(((r[13] >> 16) & 0x1FU) * 10U);
        p->nav.sharp_speed_x100   = (uint16_t)(((r[13] >> 21) & 0x1FU) * 10U);
        p->nav_lap2.gentle_speed_x100  = (uint16_t)(((r[22] >> 16) & 0x1FU) * 10U);
        p->nav_lap2.sharp_speed_x100   = (uint16_t)(((r[22] >> 21) & 0x1FU) * 10U);
        thresh_pair_decode(pair1, &p->nav.gentle_thresh_x100, &p->nav.sharp_thresh_x100);
        thresh_pair_decode(pair2, &p->nav_lap2.gentle_thresh_x100, &p->nav_lap2.sharp_thresh_x100);
    }

    return valid(p);
}

static int chunk_not_erased(const uint32_t r[16]) {
    unsigned i;
    for (i = 0U; i < 16U; ++i) {
        if (r[i] != 0xffffffffU) return 1;
    }
    return 0;
}

/*
 * 函数名称：scan
 * 函数功能：扫描两个扇区，兼容 64 字节旧记录（v1..v6）与 128 字节双块记录（v7/v8），
 *           统计每区已用长度，并挑出序号最新的一条有效记录。
 */
static int scan(const CarParamsIO *io,Scan *s) {
    unsigned bank;
    uint32_t off, r[32];
    CarParams p;
    memset(s,0,sizeof *s);
    if(!io || !io->read || io->sector_bytes<64 || io->sector_bytes%64) return 0;
    for(bank=0;bank<2;bank++) {
        for(off=0;off<io->sector_bytes;off+=64) {
            if(!io->read(io->ctx,bank,off,r)) return 0;
            if(chunk_not_erased(r)) s->used[bank]=off+64;
            if(r[0]==PID_PARAM_MAGIC && r[1]>=7U && r[1]<=17U && off+128<=io->sector_bytes) {
                if(!io->read(io->ctx,bank,off+64,r+16)) return 0;
                if(chunk_not_erased(r+16)) s->used[bank]=off+128;
                if(decode_v7(r,&p)) {
                    /* v14 起 r[2] 高 16 位存黄障偏移，低 16 位才是递增序号。 */
                    uint32_t seq = (r[1] >= 14U) ? (r[2] & 0xFFFFU) : r[2];
                    if(!s->found || (seq!=s->sequence && seq-s->sequence<0x80000000U)) {
                        s->found=1; s->sequence=seq; s->bank=bank; s->params=p;
                    }
                }
                off+=64;
            } else if(decode(r,&p) && (!s->found || (r[2]!=s->sequence && r[2]-s->sequence<0x80000000U))) {
                s->found=1; s->sequence=r[2]; s->bank=bank; s->params=p;
            }
        }
    }
    return 1;
}

/*
 * 函数名称：CarParams_Load
 * 函数功能：读取最新一条有效参数（上电调用）。
 * 参数说明：io —— Flash 访问接口；p —— 输出参数。
 * 返回参数：1 读到有效记录；0 没有有效记录；-1 I/O 错误。
 * 备注信息：三种返回值的含义不同，调用方据此决定菜单提示：
 *           1 -> “Loaded from Flash”，0 -> “Using defaults”，-1 -> “Save/read failed”。
 *           失败时不修改 p，避免把随机值当参数用。
 */
int CarParams_Load(const CarParamsIO *io,CarParams *p) {
    Scan s;
    if(!scan(io,&s)) return -1;
    if(s.found) *p=s.params;
    return s.found;
}

/*
 * 函数名称：CarParams_Save
 * 函数功能：把参数写成一条新记录（双扇区轮换 + 最后写 commit）。
 * 参数说明：io —— Flash 访问接口；p —— 待保存参数。
 * 返回参数：PARAMS_SAVED / PARAMS_UNCHANGED / PARAMS_INVALID / PARAMS_ERROR。
 * 备注信息：关键的几个判断：
 *           1) 与 Flash 里最新记录完全相同 -> PARAMS_UNCHANGED，不浪费擦写寿命；
 *           2) 当前扇区写满 -> 换另一个扇区并先擦除它（旧的完整记录在刚写满的
 *              那个扇区里，所以擦除不会丢参数）；
 *           3) 只写非 0xFF 的字，最后写 commit，写完回读比对；
 *           4) 整个过程不擦当前有效记录所在扇区，掉电最坏只损失“这次的新参数”。
 */
CarParamsStatus CarParams_Save(const CarParamsIO *io,const CarParams *p) {
    Scan s;
    uint32_t r[32],check[32],off;
    uint32_t th_pair1, th_pair2;
    uint32_t sudoku_back_code;
    unsigned bank,i;
    if(!valid(p)) return PARAMS_INVALID;
    if(!scan(io,&s) || !io->program || !io->erase || io->sector_bytes < 128U) return PARAMS_ERROR;
    if(s.found && CarParams_Equal(&s.params,p)) return PARAMS_UNCHANGED;
    bank=s.found?s.bank:0;
    off=s.used[bank];
    if(off + 128U > io->sector_bytes) {
        bank^=1U; off=0;
        if(s.used[bank] && !io->erase(io->ctx,bank)) return PARAMS_ERROR;
    }
    memset(r,0xff,sizeof r);
    th_pair1 = thresh_pair_encode(p->nav.gentle_thresh_x100, p->nav.sharp_thresh_x100);
    th_pair2 = thresh_pair_encode(p->nav_lap2.gentle_thresh_x100, p->nav_lap2.sharp_thresh_x100);
    /* v17 128 字节双块记录：r[2] 打包
     *   bits[15:0]  seq16（递增序号）
     *   bits[28:16] 混合进制组合码（13 位）：
     *               comb = (yoff_idx*19 + gap_idx)*19 + ring_idx
     *               yoff_idx=yellow_offset_cm-15(0..20), gap_idx=gap_code-2(0..18),
     *               ring_idx=ring_code-2(0..18)，gap/ring code=x100/10(2..20)
     *   bits[31:29] sudoku_entry_back_cm/5 低 3 位
     * 另有 2 位放在 r[20] bit29 与 r[23] bit15（旧解析均未使用该位），
     * 与 bits[31:29] 拼成 5 位 code(0..20 -> 0..100 cm)。
     */
    {
        uint32_t seq16 = ((s.found ? s.sequence : 0U) + 1U) & 0xFFFFU;
        uint32_t yoff = (uint32_t)Track_ClampYellowOffsetCm(p->lap.yellow_offset_cm);
        uint32_t gap_code = (uint32_t)(Track_ClampGapOutAccelX100(p->lap.gap_out_accel_x100) /
                                       TRACK_GAP_OUT_ACCEL_STEP_X100);
        uint32_t ring_code = (uint32_t)(Track_ClampRingOutAccelX100(p->lap.ring_out_accel_x100) /
                                        TRACK_RING_OUT_ACCEL_STEP_X100);
        uint32_t yoff_idx = (yoff >= TRACK_YELLOW_OFFSET_MIN_CM) ? (yoff - TRACK_YELLOW_OFFSET_MIN_CM) : 0U;
        uint32_t gap_idx = (gap_code >= 2U) ? (gap_code - 2U) : 0U;
        uint32_t ring_idx = (ring_code >= 2U) ? (ring_code - 2U) : 0U;
        uint32_t comb = ((yoff_idx * 19U) + gap_idx) * 19U + ring_idx;
        sudoku_back_code = (uint32_t)Track_ClampSudokuEntryBackCm(p->lap.sudoku_entry_back_cm) /
                           TRACK_SUDOKU_ENTRY_BACK_STEP_CM;
        if (seq16 == 0U) seq16 = 1U;
        r[0]=PID_PARAM_MAGIC; r[1]=17U;
        r[2]=seq16 | ((comb & 0x1FFFU) << 16) | ((sudoku_back_code & 0x07U) << 29);
    }
    r[3]=32U | (((uint32_t)rpm_encode_step5(p->lap.yellow_rpm) + 1U) << 8) |
         (((uint32_t)quantize_step((uint16_t)(p->nav.curve_max_outer_rpm - 100U), 5U) & 0xFFU) << 16) |
         (((uint32_t)quantize_step((uint16_t)(p->nav_lap2.curve_max_outer_rpm - 100U), 5U) & 0xFFU) << 24);
    r[4]=(uint32_t)gain16_encode(p->gain[0][0]) | ((uint32_t)u16_round100(p->gain[0][1]) << 16);
    r[5]=(uint32_t)u16_round100(p->gain[0][2]) | ((uint32_t)gain16_encode(p->gain[1][0]) << 16);
    r[6]=(uint32_t)u16_round100(p->gain[1][1]) | ((uint32_t)u16_round100(p->gain[1][2]) << 16);
    r[7]=(uint32_t)rpm_encode_step5(p->lap.lap1_rpm) |
         (((uint32_t)p->lap.lap1_lookahead_px & 0x1FFU) << 8) |
         ((uint32_t)rpm_encode_step5(p->lap.lap1_ring_rpm) << 17) |
         (((uint32_t)p->lap.lap1_ring_lookahead_px & 0x7FU) << 25);
    r[8]=(uint32_t)rpm_encode_step5(p->lap.lap2_rpm) |
         (((uint32_t)p->lap.lap2_lookahead_px & 0x1FFU) << 8) |
         ((uint32_t)rpm_encode_step5(p->lap.lap2_ring_rpm) << 17) |
         (((uint32_t)p->lap.lap2_ring_lookahead_px & 0x7FU) << 25);
    r[9]=(uint32_t)rpm_encode_step5(p->lap.sudoku_rpm) |
         (((uint32_t)p->lap.sudoku_lookahead_px & 0x1FFU) << 8) |
         ((((uint32_t)p->lap.lap1_ring_lookahead_px >> 7) & 3U) << 17) |
         ((((uint32_t)p->lap.lap2_ring_lookahead_px >> 7) & 3U) << 19) |
         (((uint32_t)quantize_step(p->nav.vis_alpha_x100, 5U) & 0x1FU) << 21) |
         (((uint32_t)quantize_step(p->nav.ff_gain_x100, 5U) & 0x3FU) << 26);
    r[10]=(uint32_t)gain16_encode(p->yaw_kp) |
          ((uint32_t)u16_round100(p->yaw_ki) << 16);
    r[11]=((uint32_t)gain11_encode_x100(p->nav.k_psi_x100) & 0x7FFU) |
          (((uint32_t)gain11_encode_x100(p->nav.heading_kp_x100) & 0x7FFU) << 11) |
          (((uint32_t)kd11_encode_x100(p->nav.gyro_kd_x100) & 0x7FU) << 22) |
          ((uint32_t)(p->curve_enable?1U:0U) << 29) |
          ((uint32_t)(p->yaw_enable?1U:0U) << 30) |
          ((uint32_t)(p->nav.stanley_enable?1U:0U) << 31);
    {
        r[12]=((uint32_t)p->nav.vision_lag_ms & 0x7FU) |
              (((uint32_t)quantize_step(p->nav.v0_x100, 5U) & 0x1FU) << 7) |
              ((((uint32_t)quantize_step(p->nav.ay_max_x100, 50U)) & 0x3FU) << 12) |
              (((uint32_t)quantize_step(p->nav.k_y_x100, 10U) & 0xFFU) << 18) |
              ((uint32_t)(p->nav.curve_slow_enable ? 0U : 1U) << 26) |
              (((uint32_t)quantize_step((uint16_t)(p->nav.curve_min_outer_rpm - 100U), 50U) & 0x0FU) << 27) |
              ((uint32_t)(p->nav.pure_stanley_enable ? 1U : 0U) << 31);
        r[13]=((uint32_t)quantize_step(p->curve.curve_limit_milli, 100U) & 0xFFU) |
              (((uint32_t)quantize_step(p->curve.omega_limit_milli, 100U) & 0xFFU) << 8) |
              (((uint32_t)quantize_step(p->nav.gentle_speed_x100, 10U) & 0x1FU) << 16) |
              (((uint32_t)quantize_step(p->nav.sharp_speed_x100, 10U) & 0x1FU) << 21) |
              ((th_pair1 & 0x0FU) << 26) |
              ((uint32_t)(err_slow_encode(p->nav.err_slow_pct) & 3U) << 30);
        /* 一圈阈值组合码中 5 位暂存到环岛 k_y 高 5 个保留位（k_y≤1500 只占 11 位）。 */
        r[25] = ((uint32_t)gain16_encode_x100(p->ring_lap[0].k_psi_x100) |
                 ((uint32_t)p->ring_lap[0].k_y_x100 << 16) |
                 (((th_pair1 >> 4) & 0x1FU) << 27));
    }

    /* 槽 1..3 独立速度环 + 槽 1 转向限幅 */
    r[14]=(uint32_t)gain16_encode(p->speed_pid[1][0]) | ((uint32_t)u16_round100(p->speed_pid[1][1]) << 16);
    r[15]=(uint32_t)u16_round100(p->speed_pid[1][2]) | ((uint32_t)u16_round100(p->speed_pid[2][2]) << 16);
    r[16]=(uint32_t)gain16_encode(p->speed_pid[2][0]) | ((uint32_t)u16_round100(p->speed_pid[2][1]) << 16);
    r[17]=(uint32_t)gain16_encode(p->speed_pid[3][0]) | ((uint32_t)u16_round100(p->speed_pid[3][1]) << 16);
    r[18]=(uint32_t)u16_round100(p->speed_pid[3][2]) |
          (((uint32_t)quantize_step(p->curve_slot[1].curve_limit_milli, 100U) & 0xFFU) << 16) |
          (((uint32_t)quantize_step(p->curve_slot[1].omega_limit_milli, 100U) & 0xFFU) << 24);

    /* 二圈常态独立角速度环 + 导航环 + 槽 2/3 转向限幅 */
    r[19]=(uint32_t)gain16_encode(p->yaw_kp_lap2) |
          ((uint32_t)u16_round100(p->yaw_ki_lap2) << 16);
    r[20]=((uint32_t)gain11_encode_x100(p->nav_lap2.k_psi_x100) & 0x7FFU) |
          (((uint32_t)gain11_encode_x100(p->nav_lap2.heading_kp_x100) & 0x7FFU) << 11) |
          (((uint32_t)kd11_encode_x100(p->nav_lap2.gyro_kd_x100) & 0x7FU) << 22) |
          (((sudoku_back_code >> 3) & 0x01U) << 29) |
          ((uint32_t)(p->yaw_enable_lap2?1U:0U) << 30) |
          ((uint32_t)(p->nav_lap2.stanley_enable?1U:0U) << 31);
    {
        r[21]=((uint32_t)p->nav_lap2.vision_lag_ms & 0x7FU) |
              (((uint32_t)quantize_step(p->nav_lap2.v0_x100, 5U) & 0x1FU) << 7) |
              ((((uint32_t)quantize_step(p->nav_lap2.ay_max_x100, 50U)) & 0x3FU) << 12) |
              (((uint32_t)quantize_step(p->nav_lap2.k_y_x100, 10U) & 0xFFU) << 18) |
              ((uint32_t)(p->nav_lap2.curve_slow_enable ? 0U : 1U) << 26) |
              (((uint32_t)quantize_step((uint16_t)(p->nav_lap2.curve_min_outer_rpm - 100U), 50U) & 0x0FU) << 27) |
              ((uint32_t)(p->nav_lap2.pure_stanley_enable ? 1U : 0U) << 31);
        r[22]=((uint32_t)quantize_step(p->curve_slot[2].curve_limit_milli, 100U) & 0xFFU) |
              (((uint32_t)quantize_step(p->curve_slot[2].omega_limit_milli, 100U) & 0xFFU) << 8) |
              (((uint32_t)quantize_step(p->nav_lap2.gentle_speed_x100, 10U) & 0x1FU) << 16) |
              (((uint32_t)quantize_step(p->nav_lap2.sharp_speed_x100, 10U) & 0x1FU) << 21) |
              ((th_pair2 & 0x0FU) << 26) |
              ((uint32_t)(err_slow_encode(p->nav_lap2.err_slow_pct) & 3U) << 30);
        r[23]=((uint32_t)quantize_step(p->nav_lap2.vis_alpha_x100, 5U) & 0x1FU) |
              (((uint32_t)quantize_step(p->nav_lap2.ff_gain_x100, 5U) & 0x3FU) << 5) |
              (((th_pair1 >> 9) & 3U) << 11) |
              (((th_pair2 >> 9) & 3U) << 13) |
              (((sudoku_back_code >> 4) & 0x01U) << 15) |
              (((uint32_t)quantize_step(p->curve_slot[3].curve_limit_milli, 100U) & 0xFFU) << 16) |
              (((uint32_t)quantize_step(p->curve_slot[3].omega_limit_milli, 100U) & 0xFFU) << 24);
    }

    /* 一圈环岛 [0] 与二圈环岛 [1] 独立闭环 PID */
    r[24]=(uint32_t)gain16_encode_x100(p->ring_lap[0].yaw_kp_x100) |
          ((uint32_t)p->ring_lap[0].yaw_ki_x100 << 16);
    r[26]=(uint32_t)gain16_encode_x100(p->ring_lap[1].yaw_kp_x100) |
          ((uint32_t)p->ring_lap[1].yaw_ki_x100 << 16);
    r[27]=(uint32_t)gain16_encode_x100(p->ring_lap[1].k_psi_x100) |
          ((uint32_t)p->ring_lap[1].k_y_x100 << 16);
    r[27] |= (((th_pair2 >> 4) & 0x1FU) << 27);
    r[28]=(uint32_t)gain16_encode_x100(p->ring_lap[0].gyro_kd_x100) |
          ((uint32_t)gain16_encode_x100(p->ring_lap[1].gyro_kd_x100) << 16);
    {
        uint32_t gap_c = (p->lap.gap_rpm >= TRACK_MIN_RPM)
                       ? ((uint32_t)rpm_encode_step5(p->lap.gap_rpm) + 1U) : 0U;
        uint32_t dout_c = (uint32_t)p->lap.diff_out_pct + 1U;
        uint32_t din_c  = (uint32_t)p->lap.diff_in_pct + 1U;
        uint32_t kd1_hi = ((uint32_t)kd11_encode_x100(p->nav.gyro_kd_x100) >> 7) & 0x0FU;
        uint32_t kd2_hi = ((uint32_t)kd11_encode_x100(p->nav_lap2.gyro_kd_x100) >> 7) & 0x0FU;
        r[29] = gap_c | (dout_c << 8) | (din_c << 16) | (kd1_hi << 24) | (kd2_hi << 28);
    }

    r[30]=crc_words(r, 30U);
    r[31]=PID_PARAM_COMMIT;
    /* 提交字最后写：先写 31 个字再写 commit，半途掉电时整条 128 字节记录作废。 */
    for(i=0;i<32;i++) if(r[i]!=0xffffffffU && !io->program(io->ctx,bank,off+i*4,r[i])) return PARAMS_ERROR;
    if(!io->read(io->ctx,bank,off,check) ||
       !io->read(io->ctx,bank,off+64,check+16) ||
       memcmp(r,check,sizeof r)) return PARAMS_ERROR;
    return PARAMS_SAVED;
}

#if PID_STORAGE_WITH_FLASH
/* ========================================================================== */
/*                        片内 Flash 读写实现（S6/S7）                         */
/* ========================================================================== */

/*
 * 函数名称：flash_read
 * 函数功能：从参数区读一个 16 字记录到内存。
 * 参数说明：ctx  —— 未使用；bank —— 0=S6、1=S7；off —— 扇区内字节偏移；
 *           words—— 输出缓冲。
 * 返回参数：1 成功；0 参数越界。
 * 备注信息：直接按 volatile 指针读，避免编译器把重复读优化掉；
 *           越界检查保证不会读到别的扇区。
 */
static int flash_read(void *ctx,unsigned bank,uint32_t off,uint32_t words[16]) {
    const volatile uint32_t *src;
    unsigned i;
    (void)ctx;
    if(bank>1 || off%64 || off>PID_FLASH_SECTOR_BYTES-64) return 0;
    src=(const volatile uint32_t *)(PID_FLASH_BASE+bank*PID_FLASH_SECTOR_BYTES+off);
    for(i=0;i<16;i++) words[i]=src[i];
    return 1;
}

/*
 * 函数名称：flash_erase
 * 函数功能：擦除一个参数扇区（bank 0 -> S6，bank 1 -> S7）。
 * 参数说明：ctx —— 未使用；bank —— 扇区号。
 * 返回参数：1 成功；0 参数非法或 HAL 报错。
 * 备注信息：VoltageRange 固定 3.3 V（板级供电），改硬件供电必须同步改这一项。
 */
static int flash_erase(void *ctx,unsigned bank) {
    FLASH_EraseInitTypeDef request={0};
    uint32_t failed;
    (void)ctx;
    if(bank>1) return 0;
    request.TypeErase=FLASH_TYPEERASE_SECTORS;
    request.Sector=bank?FLASH_SECTOR_7:FLASH_SECTOR_6;
    request.NbSectors=1;
    request.VoltageRange=FLASH_VOLTAGE_RANGE_3;
    return HAL_FLASHEx_Erase(&request,&failed)==HAL_OK;
}

/*
 * 函数名称：flash_program
 * 函数功能：向参数区写一个 32 位字。
 * 参数说明：ctx —— 未使用；bank —— 扇区号；off —— 扇区内字节偏移；word —— 待写数据。
 * 返回参数：1 成功；0 参数非法或 HAL 报错。
 * 备注信息：要求 4 字节对齐；地址计算与 flash_read 完全一致，
 *           避免“读写的不是同一个位置”这种低级错误。
 */
static int flash_program(void *ctx,unsigned bank,uint32_t off,uint32_t word) {
    (void)ctx;
    if(bank>1 || off%4 || off>=PID_FLASH_SECTOR_BYTES) return 0;
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
        PID_FLASH_BASE+bank*PID_FLASH_SECTOR_BYTES+off,word)==HAL_OK;
}

/* 片内 Flash 版读写接口：交给上层逻辑使用，接口与 PC 单测的内存实现一致。 */
const CarParamsIO CarParams_FlashIO={0,PID_FLASH_SECTOR_BYTES,flash_read,flash_erase,flash_program};

/*
 * 函数名称：CarParams_FlashSave
 * 函数功能：解锁 Flash、关数据 Cache、保存参数、恢复现场并加锁。
 * 参数说明：params —— 待保存参数。
 * 返回参数：保存状态；解锁/加锁失败返回 PARAMS_ERROR。
 * 备注信息：必须关数据 Cache 再读参数区，否则可能读到 Cache 里的旧内容；
 *           保存完重置 Cache 并按原状态决定是否重新使能，避免影响其他外设性能。
 *           调用方必须保证此时已停车、且 PIT 不会重入（平台层已做）。
 */
CarParamsStatus CarParams_FlashSave(const CarParams *params) {
    CarParamsStatus result;
    uint32_t cache=FLASH->ACR & FLASH_ACR_DCEN;
    if(HAL_FLASH_Unlock()!=HAL_OK) return PARAMS_ERROR;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP|FLASH_FLAG_OPERR|FLASH_FLAG_WRPERR|
                          FLASH_FLAG_PGAERR|FLASH_FLAG_PGPERR|FLASH_FLAG_PGSERR);
    /* 上电扫描时参数区可能已经进了数据 Cache，写前必须关掉并复位。 */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    result=CarParams_Save(&CarParams_FlashIO,params);
    __HAL_FLASH_DATA_CACHE_RESET();
    if(cache) __HAL_FLASH_DATA_CACHE_ENABLE();
    if(HAL_FLASH_Lock()!=HAL_OK) return PARAMS_ERROR;
    return result;
}

#endif /* PID_STORAGE_WITH_FLASH */

/* ========================================================================== */
/*          蓝牙参数索引 (CMD 11/12): 逐项读写 CarParams 全部 92 个字段         */
/* ========================================================================== */

/* 辅助：float 读取为放大 100 倍的 int32（四舍五入）。 */
static int32_t float_to_i100(float v)
{
    return (int32_t)(v * 100.0f + (v >= 0.0f ? 0.5f : -0.5f));
}

/* TrackLapProfile 字段按偏移量组织的读取/写入辅助。
 * 字段全部是 uint16_t，索引 0-10 一一对应。 */
static uint16_t *lap_field(TrackLapProfile *lp, unsigned idx)
{
    uint16_t *base = &lp->lap1_rpm;
    return base + idx;
}

static const uint16_t *lap_field_c(const TrackLapProfile *lp, unsigned idx)
{
    const uint16_t *base = &lp->lap1_rpm;
    return base + idx;
}

/* 导航参数按子索引 0-14 读写，映射到 TrackNavParams 各字段。 */
static int32_t nav_read(const TrackNavParams *n, unsigned sub)
{
    switch (sub)
    {
        case 0:  return (int32_t)n->stanley_enable;
        case 1:  return (int32_t)n->k_psi_x100;
        case 2:  return (int32_t)n->k_y_x100;
        case 3:  return (int32_t)n->ff_gain_x100;
        case 4:  return (int32_t)n->vis_alpha_x100;
        case 5:  return (int32_t)n->vision_lag_ms;
        case 6:  return (int32_t)n->v0_x100;
        case 7:  return (int32_t)n->ay_max_x100;
        case 8:  return (int32_t)n->heading_kp_x100;
        case 9:  return (int32_t)n->gentle_speed_x100;
        case 10: return (int32_t)n->sharp_speed_x100;
        case 11: return (int32_t)n->curve_slow_enable;
        case 12: return (int32_t)n->curve_min_outer_rpm;
        case 13: return (int32_t)n->err_slow_pct;
        case 14: return (int32_t)n->pure_stanley_enable;
        default: return 0;
    }
}

static int nav_write(TrackNavParams *n, unsigned sub, int32_t v)
{
    switch (sub)
    {
        case 0:  if (v > 1 || v < 0) return 0; n->stanley_enable = (uint8_t)v; break;
        case 1:  if (v < 0) return 0; n->k_psi_x100 = (uint32_t)v; break;
        case 2:  if (v < 0 || v > 1500) return 0; n->k_y_x100 = (uint16_t)v; break;
        case 3:  if (v < 0 || v > 200) return 0; n->ff_gain_x100 = (uint16_t)v; break;
        case 4:  if (v < 5 || v > 100) return 0; n->vis_alpha_x100 = (uint16_t)v; break;
        case 5:  if (v < 0 || v > 80) return 0; n->vision_lag_ms = (uint8_t)v; break;
        case 6:  if (v < 5 || v > 100) return 0; n->v0_x100 = (uint16_t)v; break;
        case 7:  if (v < 250 || v > 2500 || (v % 50) != 0) return 0; n->ay_max_x100 = (uint16_t)v; break;
        case 8:  if (v < 0) return 0; n->heading_kp_x100 = (uint32_t)v; break;
        case 9:  if (v < 20 || v > 300) return 0; n->gentle_speed_x100 = (uint16_t)v; break;
        case 10: if (v < 20 || v > 300) return 0; n->sharp_speed_x100 = (uint16_t)v; break;
        case 11: if (v > 1 || v < 0) return 0; n->curve_slow_enable = (uint8_t)v; break;
        case 12: if (v < 100 || v > 800) return 0; n->curve_min_outer_rpm = (uint16_t)v; break;
        case 13: if (v != 0 && v != 30 && v != 60 && v != 100) return 0; n->err_slow_pct = (uint8_t)v; break;
        case 14: if (v > 1 || v < 0) return 0; n->pure_stanley_enable = (uint8_t)v; break;
        default: return 0;
    }
    return 1;
}

/* 环岛 PID 按子索引 0-4 读写，映射到 TrackRingParams 各字段。 */
static int32_t ring_read(const TrackRingParams *r, unsigned sub)
{
    switch (sub)
    {
        case 0:  return (int32_t)r->yaw_kp_x100;
        case 1:  return (int32_t)r->yaw_ki_x100;
        case 2:  return (int32_t)r->gyro_kd_x100;
        case 3:  return (int32_t)r->k_psi_x100;
        case 4:  return (int32_t)r->k_y_x100;
        default: return 0;
    }
}

static int ring_write(TrackRingParams *r, unsigned sub, int32_t v)
{
    switch (sub)
    {
        case 0:  if (v < 0) return 0; r->yaw_kp_x100 = (uint32_t)v; break;
        case 1:  if (v < 0 || v > 50000) return 0; r->yaw_ki_x100 = (uint16_t)v; break;
        case 2:  if (v < 0 || v > (int32_t)TRACK_GYRO_KD_MAX_X100) return 0;
                 r->gyro_kd_x100 = (uint32_t)v; break;
        case 3:  if (v < 0) return 0; r->k_psi_x100 = (uint32_t)v; break;
        case 4:  if (v < 0 || v > 1500) return 0; r->k_y_x100 = (uint16_t)v; break;
        default: return 0;
    }
    return 1;
}

/*
 * 函数名称：CarParams_ReadIndex
 * 函数功能：按蓝牙参数索引读取 CarParams 中的一项。
 * 参数说明：p     —— 参数结构；
 *           index —— 参数索引 (0..CAR_PARAM_COUNT-1)。
 * 返回参数：参数值（int32_t）；float 类型以 ×100 整数返回；索引越界返回 0。
 */
int32_t CarParams_ReadIndex(const CarParams *p, uint8_t index)
{
    /* 0-10: TrackLapProfile 前 11 项（原始 uint16 整数）。 */
    if (index <= 10U)
    {
        return (int32_t)*lap_field_c(&p->lap, index);
    }

    /* 79-81: TrackLapProfile 扩展项 gap_rpm / diff_out_pct / diff_in_pct。 */
    if (index >= 79U && index <= 81U)
    {
        return (int32_t)*lap_field_c(&p->lap, (unsigned)(index - 79U + 11U));
    }

    /* 82/83: 一圈/二圈弯道最高速。 */
    if (index == 82U) return (int32_t)p->nav.curve_max_outer_rpm;
    if (index == 83U) return (int32_t)p->nav_lap2.curve_max_outer_rpm;

    /* 84-87: 一圈/二圈缓弯、急弯曲率阈值（1/m ×100，步进 5）。 */
    if (index == 84U) return (int32_t)p->nav.gentle_thresh_x100;
    if (index == 85U) return (int32_t)p->nav.sharp_thresh_x100;
    if (index == 86U) return (int32_t)p->nav_lap2.gentle_thresh_x100;
    if (index == 87U) return (int32_t)p->nav_lap2.sharp_thresh_x100;

    /* 88: 黄障右绕横向偏移（cm，15..35）。 */
    if (index == 88U) return (int32_t)p->lap.yellow_offset_cm;

    /* 89: 断路出口后恢复目标车速加速上限（m/s² ×100，20..200，步进10）。 */
    if (index == 89U) return (int32_t)p->lap.gap_out_accel_x100;

    /* 90: 环岛出环后恢复目标车速加速上限（m/s² ×100，20..200，步进10）。 */
    if (index == 90U) return (int32_t)p->lap.ring_out_accel_x100;

    /* 91: 数独首次进入区域初始后退距离（cm，0..100，步进5）。 */
    if (index == 91U) return (int32_t)p->lap.sudoku_entry_back_cm;

    /* 11-22: 四槽速度 PID（float ×100）。 */
    if (index <= 22U)
    {
        unsigned off = index - 11U;
        unsigned slot = off / 3U;
        unsigned gain = off % 3U;
        return float_to_i100(p->speed_pid[slot][gain]);
    }

    /* 23-26: 一圈偏航率。 */
    if (index <= 26U)
    {
        switch (index)
        {
            case 23: return (int32_t)p->yaw_enable;
            case 24: return float_to_i100(p->yaw_kp);
            case 25: return float_to_i100(p->yaw_ki);
            case 26: return (int32_t)p->nav.gyro_kd_x100;
        }
    }

    /* 27-30: 二圈偏航率。 */
    if (index <= 30U)
    {
        switch (index)
        {
            case 27: return (int32_t)p->yaw_enable_lap2;
            case 28: return float_to_i100(p->yaw_kp_lap2);
            case 29: return float_to_i100(p->yaw_ki_lap2);
            case 30: return (int32_t)p->nav_lap2.gyro_kd_x100;
        }
    }

    /* 31-45: 一圈导航参数。 */
    if (index <= 45U)
    {
        return nav_read(&p->nav, index - 31U);
    }

    /* 46-60: 二圈导航参数。 */
    if (index <= 60U)
    {
        return nav_read(&p->nav_lap2, index - 46U);
    }

    /* 61-68: 四槽转向限幅。 */
    if (index <= 68U)
    {
        unsigned off = index - 61U;
        unsigned slot = off / 2U;
        const TrackCurveParams *cp = (slot == 0U) ? &p->curve : &p->curve_slot[slot];
        if (off & 1U)
            return (int32_t)cp->omega_limit_milli;
        else
            return (int32_t)cp->curve_limit_milli;
    }

    /* 69-73: 一圈环岛 PID。 */
    if (index <= 73U)
    {
        return ring_read(&p->ring_lap[0], index - 69U);
    }

    /* 74-78: 二圈环岛 PID。 */
    if (index <= 78U)
    {
        return ring_read(&p->ring_lap[1], index - 74U);
    }

    return 0;
}

/*
 * 函数名称：CarParams_WriteIndex
 * 函数功能：按蓝牙参数索引写入 CarParams 中的一项（带范围校验）。
 * 参数说明：p     —— 参数结构（读-改-写）；
 *           index —— 参数索引 (0..CAR_PARAM_COUNT-1)；
 *           value —— 新值（int32_t）；float 类型以 ×100 整数传入。
 * 返回参数：1 写入成功；0 索引越界或值超出范围。
 */
int CarParams_WriteIndex(CarParams *p, uint8_t index, int32_t value)
{
    /* 0-10: TrackLapProfile（原始 uint16，rpm 20..900 或 px 1..500）。 */
    if (index <= 10U)
    {
        int32_t lo, hi;
        if (index == 1 || index == 3 || index == 5 || index == 7 || index == 9)
        {
            lo = 1; hi = 500;   /* 预瞄距离 */
        }
        else
        {
            lo = 20; hi = 900;  /* RPM */
        }
        if (value < lo || value > hi) return 0;
        *lap_field(&p->lap, index) = (uint16_t)value;
        return 1;
    }

    /* 79-81: TrackLapProfile 扩展项（原始 uint16 整数）。 */
    if (index >= 79U && index <= 81U)
    {
        unsigned off = (unsigned)(index - 79U + 11U);
        if (index == 79U)
        {
            /* gap_rpm：0=随圈速，否则 20..900 rpm。 */
            if (value != 0 && (value < 20 || value > 900)) return 0;
        }
        else
        {
            /* 差速系数 0..200；两侧不能同时为 0（valid_lap 要求至少一侧 >0）。 */
            if (value < 0 || value > (int32_t)TRACK_DIFF_MAX_PCT) return 0;
            if (value == 0)
            {
                uint16_t other = (index == 80U) ? p->lap.diff_in_pct : p->lap.diff_out_pct;
                if (other == 0U) return 0;
            }
        }
        *lap_field(&p->lap, off) = (uint16_t)value;
        return 1;
    }

    /* 82/83: 一圈/二圈弯道最高速。 */
    if (index == 82U || index == 83U)
    {
        if (value < 100 || value > 900) return 0;
        if (index == 82U) p->nav.curve_max_outer_rpm = (uint16_t)value;
        else p->nav_lap2.curve_max_outer_rpm = (uint16_t)value;
        return 1;
    }

    /* 84-87: 一圈/二圈缓弯、急弯曲率阈值（1/m ×100，步进 5，且缓弯 < 急弯）。 */
    if (index >= 84U && index <= 87U)
    {
        TrackNavParams *nav = (index <= 85U) ? &p->nav : &p->nav_lap2;
        uint16_t *dst = ((index == 84U || index == 86U) ? &nav->gentle_thresh_x100
                                                        : &nav->sharp_thresh_x100);
        if (value < (int32_t)TRACK_BAND_THRESH_MIN_X100 ||
            value > (int32_t)TRACK_BAND_THRESH_MAX_X100 ||
            ((value - (int32_t)TRACK_BAND_THRESH_MIN_X100) % (int32_t)TRACK_BAND_THRESH_STEP_X100) != 0)
            return 0;
        if (dst == &nav->gentle_thresh_x100 && value >= (int32_t)nav->sharp_thresh_x100) return 0;
        if (dst == &nav->sharp_thresh_x100 && value <= (int32_t)nav->gentle_thresh_x100) return 0;
        *dst = (uint16_t)value;
        return 1;
    }

    /* 88: 黄障右绕横向偏移（cm，15..35，步进 1）。 */
    if (index == 88U)
    {
        if (value < (int32_t)TRACK_YELLOW_OFFSET_MIN_CM ||
            value > (int32_t)TRACK_YELLOW_OFFSET_MAX_CM) return 0;
        p->lap.yellow_offset_cm = (uint16_t)value;
        return 1;
    }

    /* 89: 断路出口后恢复目标车速加速上限（m/s² ×100，20..200，步进 10）。 */
    if (index == 89U)
    {
        if (value < (int32_t)TRACK_GAP_OUT_ACCEL_MIN_X100 ||
            value > (int32_t)TRACK_GAP_OUT_ACCEL_MAX_X100 ||
            (value % (int32_t)TRACK_GAP_OUT_ACCEL_STEP_X100) != 0)
            return 0;
        p->lap.gap_out_accel_x100 = (uint16_t)value;
        return 1;
    }

    /* 90: 环岛出环后恢复目标车速加速上限（m/s² ×100，20..200，步进 10）。 */
    if (index == 90U)
    {
        if (value < (int32_t)TRACK_RING_OUT_ACCEL_MIN_X100 ||
            value > (int32_t)TRACK_RING_OUT_ACCEL_MAX_X100 ||
            (value % (int32_t)TRACK_RING_OUT_ACCEL_STEP_X100) != 0)
            return 0;
        p->lap.ring_out_accel_x100 = (uint16_t)value;
        return 1;
    }

    /* 91: 数独首次进入区域初始后退距离（cm，0..100，步进 5）。 */
    if (index == 91U)
    {
        if (value < (int32_t)TRACK_SUDOKU_ENTRY_BACK_MIN_CM ||
            value > (int32_t)TRACK_SUDOKU_ENTRY_BACK_MAX_CM ||
            (value % (int32_t)TRACK_SUDOKU_ENTRY_BACK_STEP_CM) != 0)
            return 0;
        p->lap.sudoku_entry_back_cm = (uint16_t)value;
        return 1;
    }

    /* 11-22: 四槽速度 PID（float ×100）。 */
    if (index <= 22U)
    {
        unsigned off = index - 11U;
        unsigned slot = off / 3U;
        unsigned gain = off % 3U;
        if (value < 0) return 0;
        if (gain != 0 && value > 65535) return 0;  /* Ki/Kd 上限 655.35 */
        float fval = (float)value / 100.0f;
        p->speed_pid[slot][gain] = fval;
        /* 槽 0 同步写入 legacy gain[][] 字段。 */
        if (slot == 0U)
        {
            p->gain[0][gain] = fval;
            p->gain[1][gain] = fval;
        }
        return 1;
    }

    /* 23-26: 一圈偏航率。 */
    if (index <= 26U)
    {
        switch (index)
        {
            case 23:
                if (value > 1 || value < 0) return 0;
                p->yaw_enable = (uint8_t)value;
                return 1;
            case 24:
                if (value < 0) return 0;
                p->yaw_kp = (float)value / 100.0f;
                return 1;
            case 25:
                if (value < 0 || value > 50000) return 0;
                p->yaw_ki = (float)value / 100.0f;
                return 1;
            case 26:
                if (value < 0 || value > (int32_t)TRACK_GYRO_KD_MAX_X100) return 0;
                p->nav.gyro_kd_x100 = (uint32_t)value;
                return 1;
        }
    }

    /* 27-30: 二圈偏航率。 */
    if (index <= 30U)
    {
        switch (index)
        {
            case 27:
                if (value > 1 || value < 0) return 0;
                p->yaw_enable_lap2 = (uint8_t)value;
                return 1;
            case 28:
                if (value < 0) return 0;
                p->yaw_kp_lap2 = (float)value / 100.0f;
                return 1;
            case 29:
                if (value < 0 || value > 50000) return 0;
                p->yaw_ki_lap2 = (float)value / 100.0f;
                return 1;
            case 30:
                if (value < 0 || value > (int32_t)TRACK_GYRO_KD_MAX_X100) return 0;
                p->nav_lap2.gyro_kd_x100 = (uint32_t)value;
                return 1;
        }
    }

    /* 31-45: 一圈导航参数。 */
    if (index <= 45U)
    {
        return nav_write(&p->nav, index - 31U, value);
    }

    /* 46-60: 二圈导航参数。 */
    if (index <= 60U)
    {
        return nav_write(&p->nav_lap2, index - 46U, value);
    }

    /* 61-68: 四槽转向限幅。 */
    if (index <= 68U)
    {
        unsigned off = index - 61U;
        unsigned slot = off / 2U;
        if (value < 1000 || value > 25000) return 0;
        TrackCurveParams *cp = (slot == 0U) ? &p->curve : &p->curve_slot[slot];
        if (off & 1U)
            cp->omega_limit_milli = (uint16_t)value;
        else
            cp->curve_limit_milli = (uint16_t)value;
        /* 槽 0: 同步 legacy curve 和 curve_slot[0]。 */
        if (slot == 0U)
        {
            if (off & 1U)
                p->curve_slot[0].omega_limit_milli = (uint16_t)value;
            else
                p->curve_slot[0].curve_limit_milli = (uint16_t)value;
        }
        return 1;
    }

    /* 69-73: 一圈环岛 PID。 */
    if (index <= 73U)
    {
        return ring_write(&p->ring_lap[0], index - 69U, value);
    }

    /* 74-78: 二圈环岛 PID。 */
    if (index <= 78U)
    {
        return ring_write(&p->ring_lap[1], index - 74U, value);
    }

    return 0;
}
