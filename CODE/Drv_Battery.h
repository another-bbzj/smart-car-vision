#ifndef DRV_BATTERY_H
#define DRV_BATTERY_H

/*
 * ============================================================================
 * 文件名称：Drv_Battery.h
 * ============================================================================
 * 模块功能：3S 锂电池电压 ADC 采集、均值滤波 + 低通平滑、电量估算与低电滞回报警。
 *
 *   外设资源：STM32F407 ADC1（校赛主板自带电池电压采集电路：PA3 = ADC1_CH3_PA3，
 *             见 Docs/22届校赛主板原理图参考 (1) (1).pdf 左下角 adc 电压采集模块）。
 *
 *   主板自带硬件分压电路（已焊在主板上，接上电池开电源开关即可直接测压，无需外接电阻）：
 *     VCC12V ---[ R13 = 200 kΩ ]---+---[ R14 = 20 kΩ ]--- GND
 *                                  |
 *                                  +---[ C16 = 100 nF ]--- GND
 *                                  |
 *                                  +---> PA3（分压比 11:1；满电 12.60 V -> 1.145 V）
 *
 *   运行视角：
 *     1. 上电在主循环前调 Battery_Init() 初始化 12-bit ADC 并完成首帧采样；
 *     2. 在主循环 while(1) 中周期调用 Battery_Poll(HAL_GetTick())（每 200 ms 采一次，
 *        绝不进入 5 ms PIT 控制中断）；
 *     3. 屏幕主页面第 4 行读取快照：满电 12.60 V = 100%，低于等于 11.30 V 触发
 *        滞回低电高亮提示“请充电!”（回升至 11.45 V 解除防闪烁），仅提醒不强制停车。
 * ============================================================================
 */

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 硬件引脚与分压校准参数（接好分压电阻后，按万用表实测微调 BATTERY_CAL_SCALE）
 *   默认空闲 ADC1 引脚候选：
 *     ADC1_CH10_PC0 / ADC1_CH11_PC1 / ADC1_CH12_PC2 / ADC1_CH13_PC3 /
 *     ADC1_CH14_PC4 / ADC1_CH15_PC5 / ADC1_CH3_PA3  / ADC1_CH4_PA4  / ADC1_CH9_PB1
 *   切勿使用 PA5/PA6/PA7/PB0（W25Q Flash / 右轮方向）或 PA2（右轮 PWM）。
 * ------------------------------------------------------------------------- */
#ifndef BATTERY_ADC_ENABLE
#define BATTERY_ADC_ENABLE        1U             /* 1=启用硬件 ADC 采集；0=关闭采样 */
#endif
#ifndef BATTERY_ADC_CHANNEL
#define BATTERY_ADC_CHANNEL       ADC1_CH3_PA3   /* 主板自带电池电压采样引脚：PA3 (ADC1_CH3) */
#endif
#define BATTERY_ADC_VREF_V        3.30f          /* 标称 VDDA/VREF+ 参考电压（VREFINT 不可用时兜底），单位 V */
#define BATTERY_USE_VREFINT_CAL   1U             /* 1=读取 STM32F407 出厂 VREFINT_CAL 实时反推真实 VREF+，消除 3.3V 稳压偏差 */
#define BATTERY_VREFINT_CAL_ADDR  0x1FFF7A2AU    /* STM32F407 数据手册出厂校准值地址（VDDA=3.30V, 30℃ 测得 12-bit 码值） */
#define BATTERY_VREFINT_CAL_VREF_V 3.30f         /* VREFINT_CAL 对应的出厂标定电压，单位 V */
#define BATTERY_VREFINT_CAL_MIN   1200U          /* 出厂校准字合法下限（典型 ~1500，过滤全 0/0xFFFF） */
#define BATTERY_VREFINT_CAL_MAX   1800U          /* 出厂校准字合法上限 */
#define BATTERY_VREFINT_RAW_MIN   900U           /* 运行期 VREFINT ADC 码值合法下限 */
#define BATTERY_VREFINT_RAW_MAX   2200U          /* 运行期 VREFINT ADC 码值合法上限 */
#define BATTERY_VREF_VALID_MIN_V  2.80f          /* 反推真实 VREF+ 合法下限，单位 V */
#define BATTERY_VREF_VALID_MAX_V  3.65f          /* 反推真实 VREF+ 合法上限，单位 V */
#define BATTERY_ADC_FULL_SCALE    4095.0f        /* 12-bit ADC 满量程 */
#define BATTERY_DIV_R_TOP_OHM     200000.0f      /* 主板上分压电阻 R13 = 200 kΩ（接 VCC12V） */
#define BATTERY_DIV_R_BOT_OHM     20000.0f       /* 主板下分压电阻 R14 = 20 kΩ（接 GND）-> 分压比 11:1 */
#define BATTERY_DIV_RATIO         ((BATTERY_DIV_R_TOP_OHM + BATTERY_DIV_R_BOT_OHM) / BATTERY_DIV_R_BOT_OHM)
#define BATTERY_CAL_SCALE         1.0073f        /* 实车万用表校准系数（12.44 V / 12.35 V = 1.0073） */
#define BATTERY_CAL_OFFSET_V      0.000f         /* 实测零偏微调，单位 V */

/* ---------------------------------------------------------------------------
 * 3S 锂电池电压门限与滤波参数（满电 12.60 V，低电请充电 11.30 V）
 * ------------------------------------------------------------------------- */
#define BATTERY_FULL_V            12.60f         /* 3S 满电电压（4.20 V/节），对应 100% */
#define BATTERY_LOW_V             11.30f         /* 低电报警门限（<=11.30 V 高亮“请充电!”） */
#define BATTERY_LOW_CLEAR_V       11.45f         /* 低电报警回差解除门限（防临界点反复闪烁） */
#define BATTERY_PRESENT_MIN_V     6.00f          /* 低于 6.0 V 判为未接分压采样（防未接线误报报警） */
#define BATTERY_PRESENT_MAX_V     18.00f         /* 高于 18.0 V 判为超量程无效 */
#define BATTERY_POLL_PERIOD_MS    100U           /* 主循环轮询周期，毫秒（10 Hz，配合 1.5 s 滑动去极值窗口） */
#define BATTERY_MEAN_SAMPLES      16U            /* 单次轮询硬件采样点数（排序去高低各 4 点取中间 8 点均值） */
#define BATTERY_WIN_SIZE          15U            /* 跨时间去极值滑动窗口长度（15 × 100 ms = 1.5 s，滤掉香橙派突发拉载） */
#define BATTERY_LPF_ALPHA         0.20f          /* 窗口均值后一阶平滑系数 */
#define BATTERY_VREF_LPF_ALPHA    0.10f          /* VREFINT 基准缓慢平滑系数（消除基准通道 ±1 LSB 跳动） */
#define BATTERY_DISP_DEADBAND_V   0.025f         /* 屏幕显示死区（变化 < 0.025 V 不刷新末位，彻底消除跳字） */
#define BATTERY_DISP_UPDATE_MS    500U           /* 屏幕显示最小更新间隔，毫秒（小幅变化最多 2 Hz 更新） */

/* 初始化电池采样 ADC 并复位滤波状态（仅在主循环前调用一次）。 */
void Battery_Init(void);

/* 主循环周期调用：满 BATTERY_POLL_PERIOD_MS 执行一次均值采样与平滑更新。 */
void Battery_Poll(uint32_t now_ms);

/* 纯数学转换与单次样本推进（供驱动内部与主机单元测试共用）。 */
float   Battery_CalcVrefV(uint16_t vrefint_cal, uint16_t vrefint_raw);
float   Battery_RawToVoltsWithVref(uint16_t raw_adc, float vref_v);
float   Battery_RawToVolts(uint16_t raw_adc);
uint8_t Battery_VoltageToPct(float volts);
void    Battery_ProcessRawWithVref(uint16_t raw_adc, float vref_v, uint32_t now_ms);
void    Battery_ProcessRaw(uint16_t raw_adc, uint32_t now_ms);
void    Battery_ResetState(void);

/* 只读快照查询接口（菜单刷新/遥测直接调用，无阻塞）。 */
float    Battery_VoltageV(void);
float    Battery_VrefV(void);
uint8_t  Battery_Percent(void);
uint8_t  Battery_Valid(void);
uint8_t  Battery_IsLow(void);
uint16_t Battery_RawAdc(void);

#endif
