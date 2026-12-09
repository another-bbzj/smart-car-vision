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

/* STATUS v4（当前发送）：在 v3 之后追加分圈/环岛/数独预瞄点与活跃状态标志。
 * 载荷从偏移 8 开始，v4 载荷 40 B（8..47），CRC 在 48..49，整帧 50 B。
 * v2/v3 常量保留，供旧黄金向量和台架对照。 */
#define VISION_STATUS_FRAME_SIZE        50U   /* STATUS v4 整帧长度，字节 */
#define VISION_STATUS_PAYLOAD_SIZE      40U   /* STATUS v4 负载长度，字节 */
#define VISION_STATUS_V3_FRAME_SIZE     44U   /* STATUS v3 整帧长度，字节 */
#define VISION_STATUS_V3_PAYLOAD_SIZE   34U   /* STATUS v3 负载长度，字节 */
#define VISION_STATUS_V2_FRAME_SIZE     38U   /* STATUS v2 整帧长度，字节 */
#define VISION_STATUS_V2_PAYLOAD_SIZE   28U   /* STATUS v2 负载长度，字节 */
#define VISION_STATUS_PERIOD_MS         100U  /* 周期发送间隔，毫秒 */
#define VISION_STATUS_MIN_GAP_MS        20U   /* 变化立即发送的最小间隔，毫秒 */

/* v4 active_flags 位定义（偏移 47），与图像端逐位一致。 */
#define VISION_STATUS_ACTIVE_SUDOKU     (1U << 0) /* F407 处于第二圈数独区限速状态 */
#define VISION_STATUS_ACTIVE_RING       (1U << 1) /* F407 处于环岛状态 */

/* flags 位定义，与图像端逐位一致。 */
#define VISION_STATUS_FLAG_ALLOW_HELLO      (1U << 0)
#define VISION_STATUS_FLAG_SESSION_VALID    (1U << 1)
#define VISION_STATUS_FLAG_FINISH_PENDING   (1U << 2)
#define VISION_STATUS_FLAG_UART_FAULT       (1U << 3)
#define VISION_STATUS_FLAG_OBS_FRESH        (1U << 4)
#define VISION_STATUS_FLAG_AUTONOMOUS       (1U << 5)
#define VISION_STATUS_FLAG_LINK_ALIVE       (1U << 6)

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
    uint16_t seq;             /* 每帧递增，允许回绕 */
} VisionStatus;

/*
 * 函数名称：VisionStatus_Encode
 * 函数功能：把状态结构编码成 44 字节 STATUS v3 帧。
 * 参数说明：s   —— 待编码状态，不能为空；
 *           out —— 至少 44 字节的输出缓冲。
 * 返回参数：写入的字节数（固定 44）；参数无效返回 0。
 * 备注信息：纯函数，不访问硬件；CRC 复用 CarVision_Crc16。
 */
uint16_t VisionStatus_Encode(const VisionStatus *s, uint8_t out[VISION_STATUS_FRAME_SIZE]);

#endif
