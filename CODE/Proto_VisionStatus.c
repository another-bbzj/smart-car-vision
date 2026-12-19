/*
 * ============================================================================
 * 文件名称：Proto_VisionStatus.c
 * ============================================================================
 * 模块功能：F407 -> 香橙派 STATUS 帧编码实现。字段布局与 CRC 参数冻结，
 *           黄金向量见控制端/图像端提示词的 2.6 节。
 *
 * 注意：本文件是纯编码器，不访问硬件、不发送。发送由 Drv_Uart 负责。
 * ============================================================================
 */
#include "Proto_VisionStatus.h"

#include <stddef.h>

/*
 * 函数名称：put_u16
 * 函数功能：按大端写入 16 位整数。
 * 参数说明：p     —— 目标缓冲；
 *           value —— 待写入值。
 * 返回参数：无。
 */
static void put_u16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)value;
}

/*
 * 函数名称：put_u32
 * 函数功能：按大端写入 32 位整数。
 * 参数说明：p     —— 目标缓冲；
 *           value —— 待写入值。
 * 返回参数：无。
 */
static void put_u32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value >> 24);
    p[1] = (uint8_t)(value >> 16);
    p[2] = (uint8_t)(value >> 8);
    p[3] = (uint8_t)value;
}

/*
 * 函数名称：put_i16
 * 函数功能：按大端写入 16 位有符号整数。
 * 参数说明：p     —— 目标缓冲；
 *           value —— 待写入值。
 * 返回参数：无。
 */
static void put_i16(uint8_t *p, int16_t value)
{
    put_u16(p, (uint16_t)value);
}

/*
 * 函数名称：encode_common_v4_body
 * 函数功能：写入 STATUS v4/v5 公共字段（偏移 6..47）。
 * 参数说明：s   —— 待编码状态；
 *           out —— 目标帧缓冲（至少 48 字节）。
 * 返回参数：无。
 */
static void encode_common_v4_body(const VisionStatus *s, uint8_t *out)
{
    put_u16(out + 6, s->seq);

    out[8] = s->state;
    out[9] = s->fault;
    out[10] = s->flags;
    out[11] = s->reject;

    put_u32(out + 12, s->bound_session);
    put_u32(out + 16, s->accepted);
    put_u32(out + 20, s->rejected);
    put_u32(out + 24, s->bad);
    put_u16(out + 28, s->obs_age_ms);
    put_u32(out + 30, s->uptime_ms);
    put_i16(out + 34, s->speed_mmps);   /* 车体实测速度，mm/s，前进为正 */

    out[36] = s->lap;                   /* v3：当前圈数 */
    out[37] = s->tile_mask;             /* v3：已收到数独块位图 */
    put_u32(out + 38, (uint32_t)s->odom_mm); /* v3：累计前进里程，mm */

    out[42] = (uint8_t)(s->lap1_lookahead_px & 0xFFU);      /* v4：一圈普通预瞄低 8 位，px */
    out[43] = (uint8_t)(s->lap1_ring_lookahead_px & 0xFFU); /* v4：一圈环岛预瞄低 8 位，px */
    out[44] = (uint8_t)(s->lap2_lookahead_px & 0xFFU);      /* v4：二圈普通预瞄低 8 位，px */
    out[45] = (uint8_t)(s->lap2_ring_lookahead_px & 0xFFU); /* v4：二圈环岛预瞄低 8 位，px */
    out[46] = (uint8_t)(s->sudoku_lookahead_px & 0xFFU);    /* v4：数独区预瞄低 8 位，px */
    out[47] = (uint8_t)((s->active_flags & 0x83U) |
                        (((s->lap1_lookahead_px >> 8) & 1U) << 2) |
                        (((s->lap1_ring_lookahead_px >> 8) & 1U) << 3) |
                        (((s->lap2_lookahead_px >> 8) & 1U) << 4) |
                        (((s->lap2_ring_lookahead_px >> 8) & 1U) << 5) |
                        (((s->sudoku_lookahead_px >> 8) & 1U) << 6)); /* v4：bit0..1/bit7 活跃区与数独暂停，bit2..6 预瞄 bit8 (支持 0..511px) */
}

/*
 * 函数名称：VisionStatus_Encode
 * 函数功能：把状态结构编码成 50 字节 STATUS v4 帧。
 * 参数说明：s   —— 待编码状态，不能为空；
 *           out —— 至少 50 字节的输出缓冲。
 * 返回参数：写入的字节数（固定 50）；参数无效返回 0。
 * 备注信息：CRC 覆盖 version 到 active_flags（偏移 2..47），高字节在前。
 */
uint16_t VisionStatus_Encode(const VisionStatus *s, uint8_t out[VISION_STATUS_FRAME_SIZE])
{
    uint16_t crc;                 /* CRC 累计值 */
    unsigned i;                   /* CRC 循环下标 */

    if (s == NULL || out == NULL)
    {
        return 0U;
    }

    out[0] = 0x5AU;               /* 方向帧头：F407 -> Pi */
    out[1] = 0xA5U;
    out[2] = 4U;                  /* version = 4 */
    out[3] = 0x01U;               /* type = STATUS */
    put_u16(out + 4, VISION_STATUS_PAYLOAD_SIZE);
    encode_common_v4_body(s, out);

    crc = 0xFFFFU;
    for (i = 2U; i < (VISION_STATUS_FRAME_SIZE - 2U); i++)
    {
        crc = CarVision_Crc16(crc, out[i]);
    }
    put_u16(out + (VISION_STATUS_FRAME_SIZE - 2U), crc);

    return VISION_STATUS_FRAME_SIZE;
}

/*
 * 函数名称：VisionStatus_EncodeV5
 * 函数功能：把状态结构编码成 62 字节 STATUS v5 帧。
 * 参数说明：s   —— 待编码状态，不能为空；
 *           out —— 至少 62 字节的输出缓冲。
 * 返回参数：写入的字节数（固定 62）；参数无效返回 0。
 * 备注信息：偏移 6..47 与 v4 完全一致；偏移 48..59 写入实测航向、陀螺、
 *           运动标志位、重置纪元及诊断角速度/目标线速度；CRC 覆盖 2..59。
 */
uint16_t VisionStatus_EncodeV5(const VisionStatus *s, uint8_t out[VISION_STATUS_V5_FRAME_SIZE])
{
    uint16_t crc;
    unsigned i;
    uint8_t mflags;

    if (s == NULL || out == NULL)
    {
        return 0U;
    }

    out[0] = 0x5AU;
    out[1] = 0xA5U;
    out[2] = 5U;                  /* version = 5 */
    out[3] = 0x01U;               /* type = STATUS */
    put_u16(out + 4, VISION_STATUS_V5_PAYLOAD_SIZE);
    encode_common_v4_body(s, out);

    mflags = (uint8_t)(s->motion_flags & 0x0FU);
    if ((s->motion_flags & 0xF0U) == VISION_STATUS_FIND_POST ||
        (s->motion_flags & 0xF0U) == VISION_STATUS_ORBIT_TEST ||
        (s->motion_flags & 0xC0U) == VISION_STATUS_READ_TILE)
        mflags = s->motion_flags;
    put_u32(out + 48, (uint32_t)s->yaw_mrad);
    put_i16(out + 52, s->gyro_mrad_s);
    out[54] = mflags;
    out[55] = s->motion_epoch;
    put_i16(out + 56, s->omega_ref_mrad_s);
    put_i16(out + 58, s->speed_cmd_mmps);

    crc = 0xFFFFU;
    for (i = 2U; i < (VISION_STATUS_V5_FRAME_SIZE - 2U); i++)
    {
        crc = CarVision_Crc16(crc, out[i]);
    }
    put_u16(out + (VISION_STATUS_V5_FRAME_SIZE - 2U), crc);

    return VISION_STATUS_V5_FRAME_SIZE;
}
