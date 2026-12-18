#ifndef PID_STORAGE_H
#define PID_STORAGE_H

/*
 * ============================================================================
 * 文件名称：Pid_Storage.h
 * ============================================================================
 * 模块功能：内环 PID 增益的掉电保存：记录编码、双扇区轮换写入、上电恢复。
 *
 *   存储介质：片内 Flash 的 S6/S7 两个扇区（不占用外部 SPI Flash 引脚）。
 *   记录内容：左右轮各 3 个增益、曲率/角速度限幅、角速度闭环开关/Kp/Ki/Kd，
 *             以及航向与横向环全部 11 项参数（v4 64 字节兼容 v1/v2/v3）。
 *   运行视角：菜单 “保存参数到Flash” -> 平台层确认停车静止 -> 写入；
 *             上电 Car_Main() 读取，读不到就用编译默认值。
 * ============================================================================
 */

#include <stdint.h>

#include "Task_Fsm.h"
#include "Track_Fsm.h"

/* ---------------------------------------------------------------------------
 * 记录格式
 * 功能：一条记录 64 字节（magic + 版本 + 6 个增益 + CRC，按 16 字对齐填充）。
 * 取值：64。改布局必须同时改 PID_PARAM_MAGIC。
 * ------------------------------------------------------------------------- */
#define PID_PARAM_RECORD_BYTES   64U      /* 单条记录的字节数 */

/* ---------------------------------------------------------------------------
 * 外设：片内 Flash 扇区
 * 功能：两个 S6/S7 扇区轮换写入，保证写坏一个还有上一个有效记录。
 * 取值：基址 0x08040000；扇区大小 0x20000（128 KB）。
 * 注意：与 Keil 链接脚本预留的 IROM 区间一致，改地址必须同步改 .sct。
 * ------------------------------------------------------------------------- */
#define PID_FLASH_BASE           0x08040000U  /* 参数区起始地址 */
#define PID_FLASH_SECTOR_BYTES   0x20000U     /* 单扇区大小，字节 */

/* 掉电参数：4 态独立速度环/转向限幅 + 一/二圈常态角速度环与导航环 + 一/二圈环岛独立闭环 PID + 分圈/数独/黄障/出断加速/数独初退配置（v17 128 字节，含黄障右偏、出断加速、出环加速与数独初退距离）。 */
typedef struct {
    float gain[2][3];                              /* 槽 0（一圈常态）左右轮速度环，兼容旧口径 */
    TrackCurveParams curve;                        /* 槽 0（一圈常态）转向限幅 */
    uint8_t curve_enable;                          /* 1=曲率滤波启用，0=直通 */
    uint8_t yaw_enable;                            /* 一圈常态角速度环开关 */
    float yaw_kp;                                  /* 一圈常态角速度环比例增益 (不限上限，>=0) */
    float yaw_ki;                                  /* 一圈常态角速度环积分增益 (0..500.00) */
    TrackNavParams nav;                            /* 一圈常态：陀螺微分阻尼 Kd + 航向与横向环全部 15 项 */
    TrackLapProfile lap;                           /* 第一圈 / 第二圈 / 环岛 / 数独 / 黄障转速与预瞄 */
    float speed_pid[TRACK_SLOT_COUNT][3];          /* 四态独立速度环 [slot][Kp,Ki,Kd] */
    TrackCurveParams curve_slot[TRACK_SLOT_COUNT]; /* 四态独立转向限幅 */
    uint8_t yaw_enable_lap2;                       /* 二圈常态角速度环开关 */
    float yaw_kp_lap2;                             /* 二圈常态角速度环比例增益 (不限上限，>=0) */
    float yaw_ki_lap2;                             /* 二圈常态角速度环积分增益 (0..500.00) */
    TrackNavParams nav_lap2;                       /* 二圈常态：独立陀螺阻尼 Kd + 航向与横向环全部 15 项 */
    TrackRingParams ring_lap[2];                   /* 一圈环岛 [0] / 二圈环岛 [1] 独立闭环 PID */
} CarParams;

/* 把 CarParams 所有字段（含 v7 分圈/环岛字段）填充为合法编译默认值。 */
void CarParams_InitDefaults(CarParams *out);

/* 读写回调：把 Flash 访问与算法解耦，便于在 PC 上跑单元测试。 */
typedef struct {
    void *ctx;
    uint32_t sector_bytes;
    int (*read)(void *, unsigned, uint32_t, uint32_t words[16]);
    int (*erase)(void *, unsigned);
    int (*program)(void *, unsigned, uint32_t, uint32_t);
} CarParamsIO;

/* 保存结果，顺序参与菜单显示。 */
typedef enum {
    PARAMS_DEFAULTS, PARAMS_LOADED, PARAMS_SAVED, PARAMS_UNCHANGED,
    PARAMS_ERROR, PARAMS_INVALID, PARAMS_BUSY, PARAMS_STOP_FIRST
} CarParamsStatus;

/* 片内 Flash 的读写实现与“保存当前参数”封装。 */
extern const CarParamsIO CarParams_FlashIO;
CarParamsStatus CarParams_FlashSave(const CarParams *params);

/*
 * 函数名称：CarParams_Capture
 * 函数功能：从控制对象抓取左右轮内环增益。
 * 参数说明：car —— 控制对象；out —— 抓取结果。
 * 返回参数：无。
 */
void CarParams_Capture(const Car_Core *car, CarParams *out);

/*
 * 函数名称：CarParams_Apply
 * 函数功能：把参数写回控制对象（内部会做数值校验）。
 * 参数说明：car —— 控制对象；params —— 待应用参数。
 * 返回参数：1 成功；0 参数不合法（保持原值）。
 */
int CarParams_Apply(Car_Core *car, const CarParams *params);

/*
 * 函数名称：CarParams_Equal
 * 函数功能：比较两组参数是否完全相同。
 * 参数说明：a/b —— 待比较参数。
 * 返回参数：1 相同；0 不同。
 */
int CarParams_Equal(const CarParams *a, const CarParams *b);

/*
 * 函数名称：CarParams_Load
 * 函数功能：从 Flash 读取最近一条有效记录。
 * 参数说明：io —— 读写接口；out —— 读取结果。
 * 返回参数：1 有效；0 无有效记录；-1 I/O 错误（失败时不改 out）。
 */
int CarParams_Load(const CarParamsIO *io, CarParams *out);

/*
 * 函数名称：CarParams_Save
 * 函数功能：擦除另一扇区并写入新记录（双扇区轮换）。
 * 参数说明：io —— 读写接口；params —— 待保存参数。
 * 返回参数：保存状态枚举。
 */
CarParamsStatus CarParams_Save(const CarParamsIO *io, const CarParams *params);

/* ---------------------------------------------------------------------------
 * 蓝牙参数索引 (CMD 11/12)
 * 功能：覆盖 Track_Fsm 全部 92 项参数/兼容字段，支持逐项读取/写入。
 * 索引布局：
 *   0-10  圈速/预瞄（TrackLapProfile 前 11 项）
 *   11-22 四槽速度 PID（Kp/Ki/Kd × 4 槽）
 *   23-26 一圈偏航率（enable/Kp/Ki/Kd）
 *   27-30 二圈偏航率（enable/Kp/Ki/Kd）
 *   31-45 一圈导航参数（15 项；38 = 侧向加速度上限 a_lat_limit，5.00..25.00 m/s² ×100，步进50）
 *   46-60 二圈导航参数（15 项；53 = 侧向加速度上限 a_lat_limit，同上）
 *   61-68 四槽转向限幅（kappa/omega × 4 槽）
 *   69-73 一圈环岛 PID（5 项）
 *   74-78 二圈环岛 PID（5 项）
 *   79    断路目标转速 gap_rpm（0=随圈速）
 *   80    外轮差速系数 diff_out_pct（0..200）
 *   81    内轮差速系数 diff_in_pct（0..200）
 *   82    兼容保留：一圈弯道最高外轮转速（外轮限制已删除，不参与控制）
 *   83    兼容保留：二圈弯道最高外轮转速（外轮限制已删除，不参与控制）
 *   84-87 兼容保留：旧缓弯/急弯曲率阈值（不再参与限速；连续曲率限速改用侧向加速度上限）
 *   88    黄障右绕横向偏移 yellow_offset_cm（15..35 cm，默认 23）
 *   89    断路出口后恢复目标车速加速上限 gap_out_accel_x100（20..200=0.20..2.00 m/s²，步进10，默认60）
 *   90    环岛出环后恢复目标车速加速上限 ring_out_accel_x100（20..200=0.20..2.00 m/s²，步进10，默认60）
 *   91    数独首次进入区域初始后退距离 sudoku_entry_back_cm（0..100 cm，步进5，默认30）
 * ------------------------------------------------------------------------- */
#define CAR_PARAM_COUNT 92U

int32_t CarParams_ReadIndex(const CarParams *p, uint8_t index);
int CarParams_WriteIndex(CarParams *p, uint8_t index, int32_t value);

#endif
