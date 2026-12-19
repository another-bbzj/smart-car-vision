#ifndef PROTO_VISION_STATUS_H
#define PROTO_VISION_STATUS_H

/*
 * ============================================================================
 * 文件名称：Proto_VisionStatus.h
 * ============================================================================
 * 模块功能：F407 -> 香橙派 STATUS 帧编码。当前版本 3，冻结字段布局。
 *
 *   帧格式（大端）：
 *     5A A5 | ver=3 | type=0x01 | len=34 | seq:u16
 *           | state:u8 | fault:u8 | flags:u8 | reject:u8
 *           | bound_session:u32 | accepted:u32 | rejected:u32 | bad:u32
 *           | obs_age_ms:u16 | uptime_ms:u32 | speed_mmps:i16
 *           | lap:u8 | tile_mask:u8 | odom_mm:i32
 *           | CRC16-CCITT-FALSE
 *
 *   总长 44 字节；CRC 覆盖 ver 到 odom_mm（偏移 2..41）。
 *   v2（38 B）与 v1（36 B）布局保留在图像端解码器里，供台架对照。
 *   任何字段、长度、枚举、时序改动必须同步图像端文档与实现。
 * ============================================================================
 */

#include <stdint.h>

#include "Proto_Vision.h"

/* STATUS v4（50 B）与 STATUS v5（62 B，默认发送）：
 *   v4 载荷 40 B（偏移 8..47），CRC 在 48..49，整帧 50 B；
 *   v5 在 v4 之后追加实测运动字段（偏移 48..59，12 B）：
 *     48..51 i32 yaw_mrad         (track.yaw * 1000，连续累计，不对 2pi 取模)
 *     52..53 i16 gyro_mrad_s      (Gyro_RateRad() * 1000，独立校验 Gyro_Fresh())
 *     54     u8  motion_flags     (bit0 航向有效, bit1 陀螺新鲜, bit2 里程有效, bit3 转向 PWM 饱和)
 *     55     u8  motion_epoch     (每次里程或航向基准重置递增，独立于清零的 TrackState)
 *     56..57 i16 omega_ref_mrad_s (track.omega_ref * 1000，诊断用)
 *     58..59 i16 speed_cmd_mmps   (track.speed_cmd * 1000，诊断用)
 *     60..61 u16 CRC16-CCITT-FALSE，覆盖偏移 2..59。
 * 保留编译开关 VISION_STATUS_USE_V5=0 一键回退 v4；旧 Pi 不认识 v5，需先升级 Pi 解析器。 */
#ifndef VISION_STATUS_USE_V5
#define VISION_STATUS_USE_V5            1U    /* 1=发送 STATUS v5 (62 B)；0=回退 STATUS v4 (50 B) */
#endif
#define VISION_STATUS_FRAME_SIZE        50U   /* STATUS v4 整帧长度，字节 */
#define VISION_STATUS_PAYLOAD_SIZE      40U   /* STATUS v4 负载长度，字节 */
#define VISION_STATUS_V5_FRAME_SIZE     62U   /* STATUS v5 整帧长度，字节 */
#define VISION_STATUS_V5_PAYLOAD_SIZE   52U   /* STATUS v5 负载长度，字节 */
#define VISION_STATUS_MAX_FRAME_SIZE    62U   /* STATUS 最大整帧长度，供发送缓冲复用 */
#define VISION_STATUS_V3_FRAME_SIZE     44U   /* STATUS v3 整帧长度，字节 */
#define VISION_STATUS_V3_PAYLOAD_SIZE   34U   /* STATUS v3 负载长度，字节 */
#define VISION_STATUS_V2_FRAME_SIZE     38U   /* STATUS v2 整帧长度，字节 */
#define VISION_STATUS_V2_PAYLOAD_SIZE   28U   /* STATUS v2 负载长度，字节 */
#define VISION_STATUS_PERIOD_MS         100U  /* 非比赛周期发送间隔，毫秒 */
#define VISION_STATUS_RACE_PERIOD_MS    20U   /* 比赛期间 STATUS v5 发送周期，毫秒（50 Hz） */
#define VISION_STATUS_MIN_GAP_MS        20U   /* 变化立即发送的最小间隔，毫秒 */

/* v5 motion_flags 高半字节：0普通，4正式找桩，5空场调试，8..11停稳读指定块。 */
#define VISION_STATUS_FIND_POST 0x40U
#define VISION_STATUS_ORBIT_TEST 0x50U
#define VISION_STATUS_READ_TILE 0x80U
#define VISION_STATUS_MOTION_YAW_VALID  (1U << 0) /* 累计航向有效（陀螺融合或轮差降级） */
#define VISION_STATUS_MOTION_GYRO_FRESH (1U << 1) /* 陀螺仪本拍新鲜有效（否则 gyro_mrad_s=0 且视为降级） */
#define VISION_STATUS_MOTION_ODOM_VALID (1U << 2) /* 编码器累计里程有效 */
#define VISION_STATUS_MOTION_PWM_SAT    (1U << 3) /* 转向差速 PWM 触发限幅饱和 */

/* v4 active_flags 位定义（偏移 47），与图像端逐位一致。 */
#define VISION_STATUS_ACTIVE_SUDOKU       (1U << 0) /* F407 处于第二圈数独区限速状态 */
#define VISION_STATUS_ACTIVE_RING         (1U << 1) /* F407 处于环岛状态 */
#define VISION_STATUS_ACTIVE_SUDOKU_PAUSE (1U << 7) /* F407 正在无解清空并倒回物理第 1 块起扫点，暂不收新块 */

/* flags 位定义，与图像端逐位一致。 */
#define VISION_STATUS_FLAG_ALLOW_HELLO      (1U << 0)
#define VISION_STATUS_FLAG_SESSION_VALID    (1U << 1)
#define VISION_STATUS_FLAG_FINISH_PENDING   (1U << 2)
#define VISION_STATUS_FLAG_UART_FAULT       (1U << 3)
#define VISION_STATUS_FLAG_OBS_FRESH        (1U << 4)
#define VISION_STATUS_FLAG_AUTONOMOUS       (1U << 5)
#define VISION_STATUS_FLAG_LINK_ALIVE       (1U << 6)
#define VISION_STATUS_FLAG_VISION_REQUEST   (1U << 7) /* 1=F407 请求 Pi 打开相机/视觉处理（发车控制页或比赛中） */

/* STATUS 帧负载内容。字段顺序与协议文档 3.2 节一致。 */
typedef struct
{
    uint8_t state;            /* 0=STOP，1=RUN，2=FAULT */
    uint8_t fault;            /* CAR_*_FAULT */
    uint8_t flags;            /* VISION_STATUS_FLAG_* */
    uint8_t reject;           /* VISION_REJECT_* */
    uint32_t bound_session;   /* 0 表示未绑定 */
    uint32_t accepted;        /* accepted_frames */
    uint32_t rejected;        /* rejected_frames */
    uint32_t bad;             /* bad_frames */
    uint16_t obs_age_ms;      /* 0xFFFF 表示无观测 */
    uint32_t uptime_ms;       /* F407 上电毫秒 */
    int16_t speed_mmps;       /* 车体实测线速度，mm/s，前进为正 */
    /* v3 追加字段：圈数、已收到的数独块、编码器累计前进里程。 */
    uint8_t lap;              /* 当前圈数：1/2；0 表示尚未起步 */
    uint8_t tile_mask;        /* bit0..3：左上/右上/左下/右下数独块已收到 */
    int32_t odom_mm;          /* 编码器累计前进里程，mm，前进为正 */
    /* v4 追加字段：第一/二圈普通预瞄、环岛预瞄、数独预瞄（鸟瞰 px，9 位 0..511，高位存于 active_flags bit2..6）与活跃区位图。 */
    uint16_t lap1_lookahead_px;      /* 第一圈普通赛道预瞄点，px (0=使用上位机默认) */
    uint16_t lap1_ring_lookahead_px; /* 第一圈环岛预瞄点，px */
    uint16_t lap2_lookahead_px;      /* 第二圈普通赛道预瞄点，px */
    uint16_t lap2_ring_lookahead_px; /* 第二圈环岛预瞄点，px */
    uint16_t sudoku_lookahead_px;    /* 数独区预瞄点，px */
    uint8_t active_flags;            /* VISION_STATUS_ACTIVE_* (bit0..1)；bit2..6 打包 5 个预瞄的 bit8 */
    /* v5 追加字段：底盘真实累计航向、实测角速度、运动有效位、重置纪元与诊断指令。 */
    int32_t yaw_mrad;                /* 连续累计航向，mrad（左正，不对 2pi 取模） */
    int16_t gyro_mrad_s;             /* 实测陀螺角速度，mrad/s（左正，无新鲜陀螺时置 0 且清 bit1） */
    uint8_t motion_flags;            /* bit0..3 运动量，高半字节为任务指令 */
    uint8_t motion_epoch;            /* 里程/航向基准重置纪元（独立于 TrackState，每次重置递增） */
    int16_t omega_ref_mrad_s;        /* 目标角速度 omega_ref，mrad/s（诊断用） */
    int16_t speed_cmd_mmps;          /* 当前下发目标线速度 speed_cmd，mm/s（诊断用） */
    uint16_t seq;             /* 每帧递增，允许回绕 */
} VisionStatus;

/*
 * 函数名称：VisionStatus_Encode
 * 函数功能：把状态结构编码成 50 字节 STATUS v4 帧（保持向后兼容）。
 * 参数说明：s   —— 待编码状态，不能为空；
 *           out —— 至少 50 字节的输出缓冲。
 * 返回参数：写入的字节数（固定 50）；参数无效返回 0。
 * 备注信息：纯函数，不访问硬件；CRC 复用 CarVision_Crc16。
 */
uint16_t VisionStatus_Encode(const VisionStatus *s, uint8_t out[VISION_STATUS_FRAME_SIZE]);

/*
 * 函数名称：VisionStatus_EncodeV5
 * 函数功能：把状态结构编码成 62 字节 STATUS v5 帧（偏移 6..47 与 v4 完全一致）。
 * 参数说明：s   —— 待编码状态，不能为空；
 *           out —— 至少 62 字节的输出缓冲。
 * 返回参数：写入的字节数（固定 62）；参数无效返回 0。
 * 备注信息：纯函数，不访问硬件；CRC16-CCITT-FALSE 覆盖偏移 2..59。
 */
uint16_t VisionStatus_EncodeV5(const VisionStatus *s, uint8_t out[VISION_STATUS_V5_FRAME_SIZE]);

#endif
