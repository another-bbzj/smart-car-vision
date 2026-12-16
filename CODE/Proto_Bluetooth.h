#ifndef PROTO_BLUETOOTH_H
#define PROTO_BLUETOOTH_H

/*
 * ============================================================================
 * 文件名称：Proto_Bluetooth.h
 * ============================================================================
 * 模块功能：蓝牙（JDY-31，USART1）命令下行协议：帧格式、CRC、命令号、超时。
 *
 *   外设资源：USART1，9600 8N1，PA9 TX / PA10 RX。
 *
 *   线上帧格式（冻结）：
 *     C3 3C | CMD | LEN | DATA[0..LEN-1] | CRC8
 *     CRC8：多项式 0x07，初值 0，覆盖 CMD、LEN、DATA。
 *
 *   命令与负载（1..6、9、10 已冻结；7/8 已随位置外环删除，保留命令号）：
 *     1 ARM      无负载    启动（STOP -> RUN）
 *     2 STOP     无负载    停车 / 清故障
 *     3 WHEELS   4 字节    左右轮目标转速，两个大端 int16，单位 rpm
 *     4 PID      7 字节    轮号 0/1 + Kp/Ki/Kd（大端 uint16，放大 100 倍）
 *     5 HEARTBEAT 无负载   心跳，刷新通信看门狗
 *     6 OPENLOOP 3 字节    轮号 0/1 + 大端 int16 PWM（架空调参用）
 *     7 OUTER    已删除    原位置外环开关（命令号保留，返回 result=3）
 *     8 OUTERPID 已删除    原位置环增益（命令号保留，返回 result=3）
 *     9 YAW      7 字节    偏航率外环：子命令 + 使能 + Kp/Ki / 台架速度+曲率
 *                          子命令 0=增益，1=A8 数据流，2=台架（速度+曲率）
 *    10 AUTOLAUNCH 1 字节  1=网页预备自动发车，0=取消（复用菜单发车判定）
 *    11 PARAM_WRITE 5 字节 index(u8) + value(大端 int32)，写入 LCD 菜单参数
 *    12 PARAM_READ  1 字节 index(u8)，0xFF=逐个回送全部参数
 *    13 PARAM_SAVE  无负载 触发 Flash 保存（仅 STOP 状态）
 *   result：0 成功；1 状态不允许；2 参数无效；3 帧或命令无效。
 *
 *   运行视角
 *     运行中超过 BT_LINK_TIMEOUT_MS 没有有效命令即判 CAR_LINK_FAULT；
 *     自动行驶（CAR_MOTION_RACE）期间允许命令 9（偏航率在线整定）和命令 2（STOP 急停），
 *     其余二进制命令回 result=1，不改变车轮。
 *
 *   手机文本指令（ASCII，不区分大小写；收到 C3 3C 合法二进制帧自动切回 PC 二进制遥测）：
 *     START / GO / RUN / 1  启动发车（收到连续 "START" 不等回车立即触发；自动执行 1 s 陀螺校零并按屏幕当前参数发车）
 *     STOP / S / 0   急停（收到连续 "STOP" 不等回车立即停车），自动行驶期间亦有效
 *     STAT / STATUS / ?  立即输出一条当前识别元素与曲率状态
 *     TEXT / T / ON  恢复实时文本状态推送（~4 Hz + 元素/状态变化立即推送）
 *     OFF / QUIET    暂停周期文本推送（仍响应 STOP / STAT / HELP）
 *     BIN / PC       切回 PC 网页二进制遥测（A5/A6/A7/A8/A9）
 *     HELP / H       打印手机可用指令摘要
 * ============================================================================
 */

#include <stdint.h>

#include "Task_Fsm.h"

/* ---------------------------------------------------------------------------
 * 外设：蓝牙帧结构与 CRC
 * 功能：帧头、最大负载与 CRC 多项式。负载最长 7 字节（命令 4）。
 * 取值：0xC3/0x3C；0x07。改这里等于改协议，禁止。
 * ------------------------------------------------------------------------- */
#define BT_HEAD0                 0xC3U    /* 帧头第 1 字节 */
#define BT_HEAD1                 0x3CU    /* 帧头第 2 字节 */
#define BT_MAX_PAYLOAD           7U       /* 单帧最大负载字节数（命令 4） */
#define BT_CRC8_POLY             0x07U    /* CRC-8 多项式，不反射、初值 0 */

/* 命令号（不可改，与上位机/网页调试台一一对应）。 */
#define BT_CMD_ARM               1U       /* 启动：STOP -> RUN */
#define BT_CMD_STOP              2U       /* 停车 / 清故障 */
#define BT_CMD_WHEELS            3U       /* 双轮目标转速，两个大端 int16 */
#define BT_CMD_PID               4U       /* 内环 PID 增益，轮号 + 三个大端 uint16 */
#define BT_CMD_HEARTBEAT         5U       /* 心跳，刷新通信看门狗 */
#define BT_CMD_OPENLOOP          6U       /* 开环 PWM 测试，轮号 + 大端 int16 */
#define BT_CMD_YAW               9U       /* 偏航率外环：子命令 + 使能 + Kp/Ki */
#define BT_CMD_AUTOLAUNCH        10U      /* 网页预备自动发车：1=预备，0=取消 */
#define BT_CMD_PARAM_WRITE       11U      /* 参数索引写入：index(u8) + value(i32 BE) */
#define BT_CMD_PARAM_READ        12U      /* 参数索引读取：index(u8)，0xFF=全部 */
#define BT_CMD_PARAM_SAVE        13U      /* 触发 Flash 保存当前参数，无负载 */

/* 命令 9 子命令。 */
#define BT_YAW_GAINS             0U       /* 写 Kp/Ki 与使能位 */
#define BT_YAW_STREAM            1U       /* 开/关 A8 偏航率数据流（3 s 租约） */
#define BT_YAW_BENCH             2U       /* 台架：使能 + 速度 rpm + 曲率 0.001/m */

/* 蓝牙遥测模式与手机文本应答事件位。 */
#define BT_TELEM_BINARY          0U       /* PC 网页/VOFA 二进制遥测（A5/A6/A7/A8/A9） */
#define BT_TELEM_TEXT            1U       /* 手机串口助手可读文本状态（周期输出元素与曲率） */
#define BT_TELEM_TEXT_MUTE       2U       /* 手机文本模式但暂停周期输出（仅响应指令） */

#define BT_EVT_STOP              1U       /* 回复：已执行蓝牙停车 */
#define BT_EVT_STATUS            2U       /* 立即输出一条当前元素与曲率状态 */
#define BT_EVT_HELP              4U       /* 输出手机指令帮助 */
#define BT_EVT_TEXT_ON           8U       /* 回复：已恢复实时文本状态 */
#define BT_EVT_TEXT_OFF          16U      /* 回复：已暂停周期文本状态 */
#define BT_EVT_START_CAL         32U      /* 回复：已受理蓝牙发车（校零中/预备等待视觉） */
#define BT_EVT_START_GO          64U      /* 回复：蓝牙发车校零完成，已启动跑车 */
#define BT_EVT_START_FAIL        128U     /* 回复：蓝牙发车被拒绝（附具体原因） */

#define BT_TEXT_TIMEOUT_MS       1000U    /* 手机 ASCII 命令输入超时，毫秒 */

/* ---------------------------------------------------------------------------
 * 外设：协议超时（单位毫秒）
 * 功能：运行通信看门狗、帧字节间隔。
 * 取值：通信 500 ms（上位机 10 Hz 遥测 + 心跳足够）；帧间隔 100 ms
 *       （半帧超过它说明链路丢字节，丢弃重同步）。
 * ------------------------------------------------------------------------- */
#define BT_LINK_TIMEOUT_MS       500U     /* 运行中无有效命令的允许时长，毫秒 */
#define BT_FRAME_TIMEOUT_MS      100U     /* 帧内字节间隔上限，毫秒 */

/* ---------------------------------------------------------------------------
 * 外设：开环 PWM 测试（命令 6）
 * 功能：自动调参用的安全阶跃：绝对值上限取满量程的 30%，且必须周期刷新。
 * 取值：上限 3000（30% 占空比）；超时 500 ms（≥ 2 个控制周期）。
 * 注意：只在 RUN 接受，首次进入要求双轮目标为零且实测低于 10 rpm。
 * ------------------------------------------------------------------------- */
#define BT_OPENLOOP_PWM_LIMIT    3000.0f  /* 开环 PWM 绝对值上限 */
#define BT_OPENLOOP_TIMEOUT_MS   500U     /* 开环命令刷新超时，毫秒 */
#if BT_OPENLOOP_TIMEOUT_MS < (BOARD_PERIOD_MS * 2U)
#error BT_OPENLOOP_TIMEOUT_MS must allow at least two control periods
#endif

/*
 * 函数名称：Car_Crc8
 * 函数功能：对一个字节更新 CRC-8。
 * 参数说明：crc  —— 首字节传 0，之后传上次返回值；
 *           byte —— 本次参与计算的字节。
 * 返回参数：更新后的 CRC-8。
 * 备注信息：多项式 0x07、不反射；调用方依次送入 CMD、LEN、DATA。
 */
uint8_t Car_Crc8(uint8_t crc, uint8_t byte);

/*
 * 函数名称：Car_FeedByte
 * 函数功能：输入一个蓝牙字节；只有完整合法帧才执行命令。
 * 参数说明：c    —— 控制对象；
 *           byte —— 刚收到的原始字节。
 * 返回参数：无。
 * 备注信息：结果通过 c->result / state / frames 观察；异常字节如果本身是
 *           0xC3 会保留为下一帧首字节，避免漏掉紧邻的新帧。
 */
void Car_FeedByte(Car_Core *c, uint8_t byte);

#endif
