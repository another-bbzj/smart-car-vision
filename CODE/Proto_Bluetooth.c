/*
 * ============================================================================
 * 文件名称：Proto_Bluetooth.c
 * ============================================================================
 * 模块功能
 * ----------------------------------------------------------------------------
 * 蓝牙命令下行协议（帧格式与命令语义不可改）：
 *   帧格式 C3 3C CMD LEN DATA CRC8；CRC-8 多项式 0x07、初值 0、覆盖 CMD..DATA；
 *   命令 1 ARM / 2 STOP / 3 WHEELS(4B) / 4 PID(7B) / 5 HEARTBEAT /
 *   6 OPENLOOP(3B) / 9 YAW(7B) / 10 AUTOLAUNCH(1B) /
 *   11 PARAM_WRITE(5B) / 12 PARAM_READ(1B) / 13 PARAM_SAVE(0B)；
 *   7/8 已随位置外环删除。
 *
 *   1. Car_Crc8()      ：逐字节累计 CRC-8；
 *   2. u16 / signed_rpm：大端还原无符号/有符号 16 位；
 *   3. execute()       ：按命令号执行（含 CMD 11/12/13 参数读写保存），
 *                         写 result（0 成功 1 状态不允许 2 参数无效）；
 *   4. Car_FeedByte()  ：6 状态解析机，凑满一帧并校验后才执行。
 *
 * 运行视角
 *   接收中断只入 FIFO；控制中断每拍最多解析 32 字节，逐字节送 Car_FeedByte()。
 *   自动行驶（motion == CAR_MOTION_RACE）期间只放行命令 9（偏航率整定），
 *   其余命令回 result=1；手动与自动共用同一条执行通路，区别只在“谁写 target”。
 *
 * 函数列表
 *   uint8_t Car_Crc8(uint8_t crc, uint8_t byte)
 *   static uint16_t u16(const uint8_t *p)
 *   static float signed_rpm(const uint8_t *p)
 *   static void execute(Car_Core *c)
 *   void Car_FeedByte(Car_Core *c, uint8_t byte)
 * ============================================================================
 */
#include "Proto_Bluetooth.h"
#include "Pid_Storage.h"
#include "Task_Fsm.h"
#include <string.h>

/*
 * 函数名称：clamp
 * 函数功能：把浮点数限制到 [-bound, +bound]。
 * 参数说明：x —— 待限幅值；bound —— 正的上限。
 * 返回参数：限幅后的值。
 * 备注信息：协议层只用于转速与 PWM 输入校验，与任务层的同名工具等价。
 */
static float clamp(float x, float bound)
{
    if (x > bound)
    {
        return bound;
    }
    if (x < -bound)
    {
        return -bound;
    }
    return x;
}

/*
 * 函数名称：Car_Crc8
 * 函数功能：对一个字节更新 CRC-8 校验值。
 * 参数说明：crc  —— 当前累计 CRC；首字节传 0，后续传上次返回值；
 *           byte —— 本次参与计算的字节。
 * 返回参数：更新后的 CRC-8 值。
 * 使用示例：
 *     c->crc = Car_Crc8(0, c->cmd);       // 命令字节
 *     c->crc = Car_Crc8(c->crc, length);  // 长度字节
 * 备注信息：多项式 0x07，不反射，初值 0；调用方依次送入命令、长度和负载。
 */
uint8_t Car_Crc8(uint8_t crc, uint8_t byte)
{
    unsigned i;                           /* 位循环下标，每个字节处理 8 位 */

    crc ^= byte;                          /* 当前字节并入 CRC */

    for (i = 0; i < 8; i++)
    {
        if (crc & 0x80U)                  /* 最高位为 1 时异或多项式 */
        {
            crc = (uint8_t)((crc << 1) ^ 0x07U);
        }
        else
        {
            crc = (uint8_t)(crc << 1);    /* 否则仅左移 */
        }
    }

    return crc;
}

/*
 * 函数名称：u16
 * 函数功能：从两个字节按大端顺序还原无符号 16 位整数。
 * 参数说明：p —— 指向帧中第一个字节的指针，要求 p[0]、p[1] 可读。
 * 返回参数：高字节在前组成的 uint16_t 数值。
 * 使用示例：
 *     uint16_t kp_raw = u16(c->data + 1);
 * 备注信息：蓝牙协议约定多字节字段均为大端序。
 */
static uint16_t u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] * 256U + p[1]);
}

/*
 * 函数名称：signed_rpm
 * 函数功能：从两个字节按大端顺序还原有符号 16 位转速。
 * 参数说明：p —— 指向帧中第一个字节的指针，要求 p[0]、p[1] 可读。
 * 返回参数：有符号转速值，单位 rpm，负值表示反转。
 * 使用示例：
 *     c->target[0] = signed_rpm(c->data);
 * 备注信息：协议把转速存成补码大端序；最高位为 1 时减去 65536 还原负值。
 */
static float signed_rpm(const uint8_t *p)
{
    uint16_t n = u16(p);    /* 原始无符号 16 位值 */

    if (n & 0x8000U)        /* 最高位为 1 表示负数 */
    {
        return (float)((int32_t)n - 65536);
    }

    return (float)((int32_t)n);
}

/*
 * 函数名称：execute
 * 函数功能：执行一条已经通过长度和 CRC 校验的蓝牙命令。
 * 参数说明：c —— 控制对象，命令号保存在 c->cmd，负载保存在 c->data。
 * 返回参数：无；结果写入 c->result：0 成功，1 状态不允许，
 *           2 参数无效，3 命令无效。
 * 使用示例：
 *     // 仅在 CRC 校验通过后由 Car_FeedByte 调用
 *     if (byte == c->crc)
 *     {
 *         execute(c);
 *     }
 * 备注信息：frames 计数包含被状态或参数校验拒绝的命令，
 *           便于上位机区分“收到了帧”和“命令生效”。
 */
static void execute_text_stop(Car_Core *c)
{
    Car_LocalStop(c);
    c->bt_stop_req = 1U;
    c->bt_start_req = 0U;
    c->frames++;
    c->result = 0U;
    if (c->bt_telem_mode == BT_TELEM_BINARY)
    {
        c->bt_telem_mode = BT_TELEM_TEXT;
    }
    c->bt_text_event |= (uint8_t)(BT_EVT_STOP | BT_EVT_STATUS);
}

static void execute_text_start(Car_Core *c)
{
    c->bt_start_req = 1U;
    c->text_len = 0U;
    c->text_us = 0U;
    c->frames++;
    c->result = 0U;
    if (c->bt_telem_mode == BT_TELEM_BINARY)
    {
        c->bt_telem_mode = BT_TELEM_TEXT;
    }
}

static void execute_text_cmd(Car_Core *c)
{
    c->text_buf[c->text_len] = '\0';

    if (strcmp(c->text_buf, "STOP") == 0 ||
        strcmp(c->text_buf, "S") == 0 ||
        strcmp(c->text_buf, "0") == 0)
    {
        execute_text_stop(c);
    }
    else if (strcmp(c->text_buf, "START") == 0 ||
             strcmp(c->text_buf, "GO") == 0 ||
             strcmp(c->text_buf, "RUN") == 0 ||
             strcmp(c->text_buf, "1") == 0)
    {
        execute_text_start(c);
    }
    else if (strcmp(c->text_buf, "STAT") == 0 ||
             strcmp(c->text_buf, "STATUS") == 0 ||
             strcmp(c->text_buf, "?") == 0)
    {
        c->frames++;
        c->result = 0U;
        if (c->bt_telem_mode == BT_TELEM_BINARY)
        {
            c->bt_telem_mode = BT_TELEM_TEXT;
        }
        c->bt_text_event |= BT_EVT_STATUS;
    }
    else if (strcmp(c->text_buf, "TEXT") == 0 ||
             strcmp(c->text_buf, "T") == 0 ||
             strcmp(c->text_buf, "ON") == 0 ||
             strcmp(c->text_buf, "MON") == 0)
    {
        c->frames++;
        c->result = 0U;
        c->bt_telem_mode = BT_TELEM_TEXT;
        c->bt_text_event |= (uint8_t)(BT_EVT_TEXT_ON | BT_EVT_STATUS);
    }
    else if (strcmp(c->text_buf, "OFF") == 0 ||
             strcmp(c->text_buf, "QUIET") == 0 ||
             strcmp(c->text_buf, "MUTE") == 0)
    {
        c->frames++;
        c->result = 0U;
        c->bt_telem_mode = BT_TELEM_TEXT_MUTE;
        c->bt_text_event |= BT_EVT_TEXT_OFF;
    }
    else if (strcmp(c->text_buf, "BIN") == 0 ||
             strcmp(c->text_buf, "PC") == 0)
    {
        c->frames++;
        c->result = 0U;
        c->bt_telem_mode = BT_TELEM_BINARY;
        c->bt_text_event = 0U;
    }
    else if (strcmp(c->text_buf, "HELP") == 0 ||
             strcmp(c->text_buf, "H") == 0)
    {
        c->frames++;
        c->result = 0U;
        if (c->bt_telem_mode == BT_TELEM_BINARY)
        {
            c->bt_telem_mode = BT_TELEM_TEXT;
        }
        c->bt_text_event |= BT_EVT_HELP;
    }
}

static void feed_text_byte(Car_Core *c, uint8_t byte)
{
    char ch;

    if (byte == (uint8_t)'\r' || byte == (uint8_t)'\n')
    {
        if (c->text_len > 0U)
        {
            execute_text_cmd(c);
        }
        c->text_len = 0U;
        c->text_us = 0U;
        return;
    }

    if (byte == (uint8_t)' ' || byte == (uint8_t)'\t')
    {
        return;
    }

    if (byte >= (uint8_t)'a' && byte <= (uint8_t)'z')
    {
        ch = (char)(byte - ('a' - 'A'));
    }
    else if ((byte >= (uint8_t)'A' && byte <= (uint8_t)'Z') ||
             (byte >= (uint8_t)'0' && byte <= (uint8_t)'9') ||
             byte == (uint8_t)'?' || byte == (uint8_t)'_')
    {
        ch = (char)byte;
    }
    else
    {
        c->text_len = 0U;
        c->text_us = 0U;
        return;
    }

    c->text_us = 0U;
    if (c->text_len >= (uint8_t)(sizeof(c->text_buf) - 1U))
    {
        memmove(c->text_buf, c->text_buf + 1U, sizeof(c->text_buf) - 2U);
        c->text_len = (uint8_t)(sizeof(c->text_buf) - 2U);
    }
    c->text_buf[c->text_len++] = ch;

    if (c->text_len >= 4U)
    {
        uint8_t n = c->text_len;
        if (c->text_buf[n - 4U] == 'S' &&
            c->text_buf[n - 3U] == 'T' &&
            c->text_buf[n - 2U] == 'O' &&
            c->text_buf[n - 1U] == 'P')
        {
            execute_text_stop(c);
            return;
        }
    }
    if (c->text_len >= 5U)
    {
        uint8_t n = c->text_len;
        if (c->text_buf[n - 5U] == 'S' &&
            c->text_buf[n - 4U] == 'T' &&
            c->text_buf[n - 3U] == 'A' &&
            c->text_buf[n - 2U] == 'R' &&
            c->text_buf[n - 1U] == 'T')
        {
            execute_text_start(c);
            return;
        }
    }
}

static void execute(Car_Core *c)
{
    /* 收到合法二进制指令，自动切换回 PC 网页二进制遥测。 */
    c->bt_telem_mode = BT_TELEM_BINARY;
    c->bt_text_event = 0U;

    /* 比赛期间允许命令 2/9/11/12（急停/偏航率整定/参数读写）；其余拒绝。 */
    if (c->motion == CAR_MOTION_RACE &&
        c->cmd != BT_CMD_YAW &&
        c->cmd != BT_CMD_STOP &&
        c->cmd != BT_CMD_PARAM_WRITE &&
        c->cmd != BT_CMD_PARAM_READ)
    {
        c->result = 1;
        return;
    }
    c->frames++;                          /* 统计进入执行阶段的帧数 */
    c->result = 0;                        /* 默认结果：成功 */

    switch (c->cmd)
    {
        case 1:
            /* ARM：只有停止状态能启动；故障后必须先发送 STOP 清除故障。 */
            if (c->state != CAR_STOP)
            {
                c->result = 1;            /* 状态不允许 */
                break;
            }

            Car_ClearMotion(c);              /* 清空旧目标和历史 */
            c->web_auto_launch = 0U;      /* 手动 ARM 优先，取消网页预备 */
            c->link_us = 0;               /* 重置通信看门狗 */
            c->state = CAR_RUN;           /* 进入运行状态 */
            break;

        case 2:
            /* STOP：清除故障并立即归零，不等待速度规划曲线自然结束。 */
            Car_LocalStop(c);
            c->bt_stop_req = 1U;
            break;

        case 3:
            /* WHEELS：左、右目标转速；双轮都为零时立即复位运动状态。
             * 合法的轮速命令同时退出开环测试，恢复内环闭环控制。 */
            if (c->state != CAR_RUN)
            {
                c->result = 1;            /* 非运行状态拒绝转速命令 */
                break;
            }

            Car_OpenLoopClear(c);
            c->direct_mix = 0U;          /* 蓝牙手动双轮调速退出解耦模式 */
            c->bench_enable = 0U;        /* 正常轮速命令优先，退出台架 */
            c->bench_lease_ms = 0U;
            c->web_auto_launch = 0U;     /* 手动轮速命令取消自动发车预备 */
            c->target[0] = clamp(signed_rpm(c->data), BOARD_RPM_LIMIT);
            c->target[1] = clamp(signed_rpm(c->data + 2), BOARD_RPM_LIMIT);
            c->motion = CAR_MOTION_BT;   /* 蓝牙手动调速：只换目标来源，执行通路不变 */

            if (c->target[0] == 0.0f && c->target[1] == 0.0f)
            {
                Car_ClearMotion(c);          /* 双轮零目标立即停车 */
            }

            c->link_us = 0;               /* 合法转速命令喂通信看门狗 */
            break;

        case 4:
        {
            c->result = Car_SetPid(c, c->data[0], u16(c->data + 1) / 100.0f,
                                   u16(c->data + 3) / 100.0f, u16(c->data + 5) / 100.0f);
            break;
        }

        case 5:
            /* HEARTBEAT：运行时刷新通信看门狗，不改变目标转速。 */
            if (c->state == CAR_RUN)
            {
                c->link_us = 0;           /* 运行中喂看门狗 */
            }
            break;

        case 6:
            /* OPENLOOP：自动调参用的开环 PWM 测试，轮号 + 大端 int16。 */
            c->result = Car_SetOpenLoop(c, c->data[0],
                                        signed_rpm(c->data + 1));
            break;

        case 9:
            /* YAW：子命令 + 使能/开关 + Kp/Ki（×100）+ 保留。
             * 子命令 0 写偏航率增益，子命令 1 开关 A8 数据流。
             * 合法帧同时刷新通信看门狗：数据流开启后网页用 1 Hz 续租
             * 取代 HEARTBEAT，手动 RUN 下不能因此被判通信超时。 */
            c->link_us = 0U;
            if (c->data[0] == BT_YAW_GAINS)
            {
                c->result = Car_SetYaw(c, c->data[1],
                                       u16(c->data + 2) / 100.0f,
                                       u16(c->data + 4) / 100.0f);
            }
            else if (c->data[0] == BT_YAW_STREAM)
            {
                Car_SetYawStream(c, c->data[1] ? 1U : 0U);
            }
            else if (c->data[0] == BT_YAW_BENCH)
            {
                /* 台架：使能 + 速度 rpm（u16）+ 曲率（int16，0.001/m）。 */
                c->result = Car_SetBench(c, c->data[1],
                                         u16(c->data + 2),
                                         (int16_t)signed_rpm(c->data + 4));
            }
            else
            {
                c->result = 3;
            }
            break;

        case 10:
            /* AUTOLAUNCH：网页预备自动发车。只置标志，真正的判定/发车在
             * Platform_Main 里复用菜单同一套 Menu_StartCondition。 */
            if (c->data[0] > 1U)
            {
                c->result = 2;
            }
            else if (c->data[0] && c->state != CAR_STOP)
            {
                c->result = 1;
            }
            else
            {
                c->web_auto_launch = c->data[0];
                c->link_us = 0U;
            }
            break;

        case BT_CMD_PARAM_WRITE:
            /* 参数写入：index + int32(BE)。暂存到队列，Platform_Main 拍内处理。 */
            if (c->data[0] >= CAR_PARAM_COUNT)
            {
                c->result = 2U;
                break;
            }
            c->param_write_index = c->data[0];
            /* 先按无符号拼装再转有符号，避免 0xFF << 24 的有符号移位未定义行为。 */
            c->param_write_value = (int32_t)(((uint32_t)c->data[1] << 24) |
                                             ((uint32_t)c->data[2] << 16) |
                                             ((uint32_t)c->data[3] << 8)  |
                                             ((uint32_t)c->data[4]));
            c->param_write_pending = 1U;
            c->link_us = 0U;
            break;

        case BT_CMD_PARAM_READ:
            /* 参数读取：0xFF=逐个回送全部；否则回送单个。 */
            if (c->data[0] == 0xFFU)
            {
                c->param_read_next = 0U;
                c->param_read_end = CAR_PARAM_COUNT;
            }
            else if (c->data[0] < CAR_PARAM_COUNT)
            {
                c->param_read_next = c->data[0];
                c->param_read_end = c->data[0] + 1U;
            }
            else
            {
                c->result = 2U;
                break;
            }
            c->link_us = 0U;
            break;

        case BT_CMD_PARAM_SAVE:
            /* Flash 保存：仅 STOP 状态可执行。 */
            if (c->state != CAR_STOP)
            {
                c->result = 1U;
                break;
            }
            c->param_save_pending = 1U;
            c->link_us = 0U;
            break;

        default:
            c->result = 3;                /* 未知命令 */
            break;
    }
}

/*
 * 函数名称：Car_FeedByte
 * 函数功能：逐字节解析蓝牙帧。
 * 参数说明：c    —— 控制对象；
 *           byte —— 本次收到的原始字节，来源：蓝牙串口接收 FIFO。
 * 返回参数：无。
 * 使用示例：
 *     // 控制周期内从 FIFO 取出字节后逐个送入
 *     while (NEUQ_FIFO_read_byte(&rx_fifo, &byte) == NEUQ_FIFO_OK)
 *     {
 *         Car_FeedByte(&car, byte);
 *     }
 * 备注信息：帧格式为 C3 3C CMD LEN DATA CRC8。
 *           解析状态 0/1 用于寻找帧头，2/3 读取命令和长度，4 接收负载，
 *           5 校验。异常字节如果本身是 0xC3，则保留为下一帧的首字节，
 *           避免漏掉紧邻的新帧。
 */
void Car_FeedByte(Car_Core *c, uint8_t byte)
{
    /*
     * 命令 1~13 对应的负载长度。
     * 下标 0 占位，保证可以直接用命令号索引；先核验长度，
     * 才能保证后续写入 c->data[7] 不会越界。
     */
    static const uint8_t lengths[14] =
    {
        255,                                         /* 下标 0：无效命令占位 */
        0,                                           /* 命令 1：ARM，无负载 */
        0,                                           /* 命令 2：STOP，无负载 */
        4,                                           /* 命令 3：WHEELS，左右各 2 字节 */
        7,                                           /* 命令 4：PID，轮号 + 3 个 uint16 */
        0,                                           /* 命令 5：HEARTBEAT，无负载 */
        3,                                           /* 命令 6：OPENLOOP，轮号 + int16 */
        5,                                           /* 命令 7：原 OUTER，已删除；保留长度以吃掉整帧 */
        7,                                           /* 命令 8：原 OUTERPID，已删除；保留长度以吃掉整帧 */
        7,                                           /* 命令 9：YAW，子命令 + 使能 + Kp/Ki */
        1,                                           /* 命令 10：AUTOLAUNCH，1 字节开关 */
        5,                                           /* 命令 11：PARAM_WRITE，index + int32 */
        1,                                           /* 命令 12：PARAM_READ，index */
        0                                            /* 命令 13：PARAM_SAVE，无负载 */
    };

    /*
     * 此处只刷新“帧字节间隔”；运行通信看门狗要等合法 ARM/WHEELS/
     * HEARTBEAT 执行时才刷新（STOP 也会清零），因此噪声或错误帧
     * 不能维持运行状态。
     */
    c->frame_us = 0;

    switch (c->parse_state)
    {
        case 0:
            /* 状态 0：寻找第一个帧头字节 0xC3；非帧头则送入手机文本命令解析。 */
            if (byte == BT_HEAD0)
            {
                c->text_len = 0U;
                c->text_us = 0U;
                c->parse_state = 1;
            }
            else
            {
                feed_text_byte(c, byte);
            }
            break;

        case 1:
            /* 状态 1：确认第二个帧头字节 0x3C；若又收到 0xC3 则保持状态 1。 */
            if (byte == 0x3C)
            {
                c->parse_state = 2;
            }
            else if (byte == 0xC3)
            {
                c->parse_state = 1;
            }
            else
            {
                c->parse_state = 0;
            }
            break;

        case 2:
            /* 状态 2：接收命令号，并开始累计 CRC。 */
            if (byte < 1 || byte > 13)
            {
                c->result = 3;
                c->parse_state = (byte == 0xC3) ? 1 : 0;
                break;
            }
            c->cmd = byte;                           /* 保存命令号 */
            c->crc = Car_Crc8(0, byte);              /* CRC 从命令字节开始 */
            c->parse_state = 3;
            break;

        case 3:
            /* 状态 3：接收长度；命令号或长度非法时丢弃当前帧。 */
            if (byte != lengths[c->cmd])
            {
                c->parse_state = (byte == 0xC3) ? 1 : 0;
                c->result = 3;                       /* 帧格式错误 */
                break;
            }

            c->length = byte;                        /* 期望负载长度 */
            c->index = 0;                            /* 已收负载字节数 */
            c->crc = Car_Crc8(c->crc, byte);         /* 长度字节并入 CRC */
            c->parse_state = (byte != 0) ? 4 : 5;    /* 无负载直接校验 */
            break;

        case 4:
            /* 状态 4：逐字节接收负载，收满后进入校验状态。 */
            c->data[c->index++] = byte;              /* 保存负载字节 */
            c->crc = Car_Crc8(c->crc, byte);         /* 负载字节并入 CRC */

            if (c->index == c->length)
            {
                c->parse_state = 5;
            }
            break;

        default:
            /* 状态 5：最后一个字节应为 CRC；匹配后才会执行命令。 */
            c->parse_state = 0;

            if (byte == c->crc)
            {
                execute(c);                          /* CRC 正确，执行命令 */
            }
            else
            {
                c->result = 3;                       /* CRC 错误 */

                if (byte == 0xC3)                    /* 当前字节可能是下一帧帧头 */
                {
                    c->parse_state = 1;
                }
            }
            break;
    }
}

/* ========================================================================== */
/*                              周期控制与保护                                 */
/* ========================================================================== */

