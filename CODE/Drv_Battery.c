/*
 * ============================================================================
 * 文件名称：Drv_Battery.c
 * ============================================================================
 * 模块功能：3S 锂电池电压 ADC 采集、分段电量换算、平滑滤波与滞回低电提醒。
 *
 *   设计要点：
 *     1. 所有 ADC 轮询仅在主循环 while(1) 中按 200 ms 节拍执行，绝不进入
 *        5 ms PIT 中断；
 *     2. 电量百分比采用 3S 锂电池实际放电平台分段线性查表（12.60 V = 100%，
 *        11.30 V = 0% 即提醒充电），比简单线性换算更贴合实车剩余续航；
 *     3. 低电报警采用施密特滞回（<=11.30 V 置位，>=11.45 V 解除），避免电机
 *        瞬态拉载在 11.3 V 附近造成红/绿交替闪烁；
 *     4. 未接分压电阻导致电压低于 6.0 V 时标记 battery_valid = 0，首页友好提示
 *        “未接分压(PC0)”，不会误报 0.0V 欠压警报。
 * ============================================================================
 */
#include "Drv_Battery.h"

#include <math.h>

#if !defined(BATTERY_HOST_TEST) && BATTERY_ADC_ENABLE
#include "NEUQ_ADC.h"
#include "stm32f4xx_hal.h"

static ADC_HandleTypeDef s_bat_adc;
static uint32_t s_bat_ch_macro = ADC_CHANNEL_3;
static uint16_t s_vrefint_cal = 0U;

static uint32_t battery_hal_channel(uint8_t ch)
{
    switch (ch)
    {
        case 0U:  return ADC_CHANNEL_0;
        case 1U:  return ADC_CHANNEL_1;
        case 2U:  return ADC_CHANNEL_2;
        case 3U:  return ADC_CHANNEL_3;
        case 4U:  return ADC_CHANNEL_4;
        case 5U:  return ADC_CHANNEL_5;
        case 6U:  return ADC_CHANNEL_6;
        case 7U:  return ADC_CHANNEL_7;
        case 8U:  return ADC_CHANNEL_8;
        case 9U:  return ADC_CHANNEL_9;
        case 10U: return ADC_CHANNEL_10;
        case 11U: return ADC_CHANNEL_11;
        case 12U: return ADC_CHANNEL_12;
        case 13U: return ADC_CHANNEL_13;
        case 14U: return ADC_CHANNEL_14;
        case 15U: return ADC_CHANNEL_15;
        default:  return ADC_CHANNEL_3;
    }
}

static void battery_hw_init(void)
{
    ADC_ChannelConfTypeDef sConfig;
    uint8_t ch = (uint8_t)((unsigned)BATTERY_ADC_CHANNEL % 16U);

    /* 复用 NEUQ_ADC 完成对应 GPIO 模拟模式初始化，随后按 480 周期长采样时间
     * 重配 ADC1，确保 200 kΩ / 20 kΩ 高阻分压在任意电容配置下都能采准。 */
    adc_init(BATTERY_ADC_CHANNEL, ADC_12BIT);
    __HAL_RCC_ADC1_CLK_ENABLE();
    s_bat_ch_macro = battery_hal_channel(ch);

    s_bat_adc.Instance                   = ADC1;
    s_bat_adc.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    s_bat_adc.Init.Resolution            = ADC_RESOLUTION_12B;
    s_bat_adc.Init.ScanConvMode          = DISABLE;
    s_bat_adc.Init.ContinuousConvMode    = DISABLE;
    s_bat_adc.Init.DiscontinuousConvMode = DISABLE;
    s_bat_adc.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    s_bat_adc.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    s_bat_adc.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    s_bat_adc.Init.NbrOfConversion       = 1U;
    s_bat_adc.Init.DMAContinuousRequests = DISABLE;
    s_bat_adc.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    (void)HAL_ADC_Init(&s_bat_adc);

    sConfig.Channel      = s_bat_ch_macro;
    sConfig.Rank         = 1U;
    sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    sConfig.Offset       = 0U;
    (void)HAL_ADC_ConfigChannel(&s_bat_adc, &sConfig);

#if BATTERY_USE_VREFINT_CAL
    /* 读取 STM32F407 出厂激光修调的 VREFINT_CAL（3.30 V, 30℃ 下的 12-bit 码值）
     * 并提前开启内部 TSVREFE 参考缓冲；同时常开 ADC1（ADON=1）并等待 2 ms 彻底建立，
     * 避免 HAL_ADC_Stop 反复开关 ADON 或 VREFINT 未建立完导致开机读数缓慢下飘。 */
    s_vrefint_cal = *(const volatile uint16_t *)(uintptr_t)BATTERY_VREFINT_CAL_ADDR;
    sConfig.Channel = ADC_CHANNEL_VREFINT;
    (void)HAL_ADC_ConfigChannel(&s_bat_adc, &sConfig);
#else
    s_vrefint_cal = 0U;
#endif
    __HAL_ADC_ENABLE(&s_bat_adc);
    HAL_Delay(2U);
}

static uint16_t battery_hw_read_ch_mean(uint32_t ch_macro, uint8_t count, uint8_t discard)
{
    ADC_ChannelConfTypeDef sConfig;
    uint16_t buf[BATTERY_MEAN_SAMPLES];
    uint8_t n = 0U;
    uint8_t total;
    uint8_t i;
    uint8_t j;
    uint8_t trim;
    uint32_t sum = 0U;

    if (count == 0U)
    {
        count = 1U;
    }
    if (count > BATTERY_MEAN_SAMPLES)
    {
        count = BATTERY_MEAN_SAMPLES;
    }
    sConfig.Channel      = ch_macro;
    sConfig.Rank         = 1U;
    sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    sConfig.Offset       = 0U;
    if (HAL_ADC_ConfigChannel(&s_bat_adc, &sConfig) != HAL_OK)
    {
        return 0U;
    }
    if ((ADC1->CR2 & ADC_CR2_ADON) == 0U)
    {
        __HAL_ADC_ENABLE(&s_bat_adc);
        HAL_Delay(1U);
    }

    /* 保持 ADON 常开，仅触发单次 SWSTART，丢弃切通道后的前 discard 次热身采样，
     * 再采集 count 次并做去极值（中段均值）滤除 DC-DC / SPI 瞬态尖峰。 */
    total = (uint8_t)(count + discard);
    for (i = 0U; i < total; ++i)
    {
        uint32_t t0 = HAL_GetTick();
        ADC1->SR &= ~(ADC_SR_EOC | ADC_SR_OVR | ADC_SR_STRT);
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while ((ADC1->SR & ADC_SR_EOC) == 0U)
        {
            if ((uint32_t)(HAL_GetTick() - t0) > 10U)
            {
                break;
            }
        }
        if ((ADC1->SR & ADC_SR_EOC) != 0U)
        {
            uint16_t val = (uint16_t)(ADC1->DR & 0x0FFFU);
            if (i >= discard && n < count)
            {
                buf[n++] = val;
            }
        }
    }
    if (n == 0U)
    {
        return 0U;
    }
    /* 插入排序后去掉最高/最低各 25% 的毛刺点，取中段均值。 */
    for (i = 1U; i < n; ++i)
    {
        uint16_t key = buf[i];
        j = i;
        while (j > 0U && buf[j - 1U] > key)
        {
            buf[j] = buf[j - 1U];
            j--;
        }
        buf[j] = key;
    }
    trim = (uint8_t)(n / 4U);
    for (i = trim; i < (uint8_t)(n - trim); ++i)
    {
        sum += buf[i];
    }
    return (uint16_t)(sum / (uint32_t)(n - (uint8_t)(2U * trim)));
}

static float battery_hw_measure_vref(void)
{
#if BATTERY_USE_VREFINT_CAL
    uint16_t vref_raw = battery_hw_read_ch_mean(ADC_CHANNEL_VREFINT, BATTERY_MEAN_SAMPLES, 2U);
    return Battery_CalcVrefV(s_vrefint_cal, vref_raw);
#else
    return BATTERY_ADC_VREF_V;
#endif
}
#endif

static volatile float    s_bat_volts = 0.0f;
static volatile float    s_bat_vref_v = BATTERY_ADC_VREF_V;
static volatile uint8_t  s_bat_pct = 0U;
static volatile uint8_t  s_bat_valid = 0U;
static volatile uint8_t  s_bat_low = 0U;
static volatile uint16_t s_bat_raw = 0U;

static uint8_t  s_inited = 0U;
static uint8_t  s_lpf_ready = 0U;
static uint8_t  s_vref_lpf_ready = 0U;
static uint8_t  s_disp_ready = 0U;
static uint8_t  s_poll_started = 0U;
static uint32_t s_last_poll_ms = 0U;
static uint32_t s_last_disp_ms = 0U;
static float    s_lpf_volts = 0.0f;
static float    s_disp_volts = 0.0f;
static float    s_lpf_vref_v = BATTERY_ADC_VREF_V;
static float    s_win_volts[BATTERY_WIN_SIZE];
static uint8_t  s_win_count = 0U;
static uint8_t  s_win_head = 0U;
static uint8_t  s_low_latched = 0U;

static float battery_win_trimmed_mean(float v_new)
{
    float tmp[BATTERY_WIN_SIZE];
    uint8_t i;
    uint8_t j;
    uint8_t trim;
    float sum = 0.0f;

    s_win_volts[s_win_head] = v_new;
    s_win_head = (uint8_t)((s_win_head + 1U) % BATTERY_WIN_SIZE);
    if (s_win_count < BATTERY_WIN_SIZE)
    {
        s_win_count++;
    }
    for (i = 0U; i < s_win_count; ++i)
    {
        tmp[i] = s_win_volts[i];
    }
    for (i = 1U; i < s_win_count; ++i)
    {
        float key = tmp[i];
        j = i;
        while (j > 0U && tmp[j - 1U] > key)
        {
            tmp[j] = tmp[j - 1U];
            j--;
        }
        tmp[j] = key;
    }
    trim = (uint8_t)(s_win_count / 5U);
    for (i = trim; i < (uint8_t)(s_win_count - trim); ++i)
    {
        sum += tmp[i];
    }
    return sum / (float)(s_win_count - (uint8_t)(2U * trim));
}

/* 3S 锂电池电压 -> 可用剩余电量百分比（12.60 V 满电，11.30 V 充电线）。 */
typedef struct {
    float   volts;
    uint8_t pct;
} BatteryCurvePoint;

static const BatteryCurvePoint s_3s_curve[] = {
    { 11.30f,   0U },
    { 11.45f,  10U },
    { 11.65f,  25U },
    { 11.95f,  55U },
    { 12.30f,  85U },
    { 12.60f, 100U }
};

float Battery_CalcVrefV(uint16_t vrefint_cal, uint16_t vrefint_raw)
{
    float vref;
    if (vrefint_cal < BATTERY_VREFINT_CAL_MIN || vrefint_cal > BATTERY_VREFINT_CAL_MAX ||
        vrefint_raw < BATTERY_VREFINT_RAW_MIN || vrefint_raw > BATTERY_VREFINT_RAW_MAX)
    {
        return BATTERY_ADC_VREF_V;
    }
    vref = BATTERY_VREFINT_CAL_VREF_V * ((float)vrefint_cal / (float)vrefint_raw);
    if (!isfinite(vref) || vref < BATTERY_VREF_VALID_MIN_V || vref > BATTERY_VREF_VALID_MAX_V)
    {
        return BATTERY_ADC_VREF_V;
    }
    return vref;
}

float Battery_RawToVoltsWithVref(uint16_t raw_adc, float vref_v)
{
    float use_vref = (isfinite(vref_v) && vref_v >= BATTERY_VREF_VALID_MIN_V && vref_v <= BATTERY_VREF_VALID_MAX_V)
                     ? vref_v
                     : BATTERY_ADC_VREF_V;
    float v_pin = ((float)raw_adc / BATTERY_ADC_FULL_SCALE) * use_vref;
    float v_bat = v_pin * BATTERY_DIV_RATIO * BATTERY_CAL_SCALE + BATTERY_CAL_OFFSET_V;
    if (!isfinite(v_bat) || v_bat < 0.0f)
    {
        return 0.0f;
    }
    return v_bat;
}

float Battery_RawToVolts(uint16_t raw_adc)
{
    return Battery_RawToVoltsWithVref(raw_adc, BATTERY_ADC_VREF_V);
}

uint8_t Battery_VoltageToPct(float volts)
{
    unsigned i;
    const unsigned count = (unsigned)(sizeof(s_3s_curve) / sizeof(s_3s_curve[0]));

    if (!isfinite(volts) || volts <= s_3s_curve[0].volts)
    {
        return 0U;
    }
    if (volts >= s_3s_curve[count - 1U].volts)
    {
        return 100U;
    }
    for (i = 0U; i + 1U < count; ++i)
    {
        if (volts <= s_3s_curve[i + 1U].volts)
        {
            float dv = s_3s_curve[i + 1U].volts - s_3s_curve[i].volts;
            float frac = (dv > 1e-4f) ? ((volts - s_3s_curve[i].volts) / dv) : 0.0f;
            float pct = (float)s_3s_curve[i].pct
                      + frac * (float)(s_3s_curve[i + 1U].pct - s_3s_curve[i].pct);
            int rounded = (int)(pct + 0.5f);
            if (rounded < 0) rounded = 0;
            if (rounded > 100) rounded = 100;
            return (uint8_t)rounded;
        }
    }
    return 100U;
}

void Battery_ResetState(void)
{
    s_bat_volts = 0.0f;
    s_bat_vref_v = BATTERY_ADC_VREF_V;
    s_bat_pct = 0U;
    s_bat_valid = 0U;
    s_bat_low = 0U;
    s_bat_raw = 0U;
    s_lpf_ready = 0U;
    s_vref_lpf_ready = 0U;
    s_disp_ready = 0U;
    s_poll_started = 0U;
    s_last_poll_ms = 0U;
    s_last_disp_ms = 0U;
    s_lpf_volts = 0.0f;
    s_disp_volts = 0.0f;
    s_lpf_vref_v = BATTERY_ADC_VREF_V;
    s_win_count = 0U;
    s_win_head = 0U;
    s_low_latched = 0U;
}

void Battery_ProcessRawWithVref(uint16_t raw_adc, float vref_v, uint32_t now_ms)
{
    float raw_vref = (isfinite(vref_v) && vref_v >= BATTERY_VREF_VALID_MIN_V && vref_v <= BATTERY_VREF_VALID_MAX_V)
                     ? vref_v
                     : BATTERY_ADC_VREF_V;
    float use_vref;
    float v_inst;
    uint8_t valid;
    float v_out = 0.0f;
    uint8_t pct_out = 0U;
    uint8_t low_out = 0U;

    if (!s_vref_lpf_ready)
    {
        s_lpf_vref_v = raw_vref;
        s_vref_lpf_ready = 1U;
    }
    else
    {
        s_lpf_vref_v += BATTERY_VREF_LPF_ALPHA * (raw_vref - s_lpf_vref_v);
    }
    use_vref = s_lpf_vref_v;
    v_inst = Battery_RawToVoltsWithVref(raw_adc, use_vref);
    valid = (v_inst >= BATTERY_PRESENT_MIN_V && v_inst <= BATTERY_PRESENT_MAX_V) ? 1U : 0U;

    if (valid)
    {
        float v_win = battery_win_trimmed_mean(v_inst);
        if (!s_lpf_ready)
        {
            s_lpf_volts = v_win;
            s_lpf_ready = 1U;
        }
        else
        {
            s_lpf_volts += BATTERY_LPF_ALPHA * (v_win - s_lpf_volts);
        }

        /* 屏幕显示死区 + 最小更新间隔：抑制 0.01 V 末位高频跳动，但大压降立刻跟上。 */
        if (!s_disp_ready)
        {
            s_disp_volts = s_lpf_volts;
            s_disp_ready = 1U;
            s_last_disp_ms = now_ms;
        }
        else
        {
            float diff = fabsf(s_lpf_volts - s_disp_volts);
            if (diff >= 0.10f ||
                (diff >= BATTERY_DISP_DEADBAND_V && (uint32_t)(now_ms - s_last_disp_ms) >= BATTERY_DISP_UPDATE_MS))
            {
                s_disp_volts = s_lpf_volts;
                s_last_disp_ms = now_ms;
            }
        }

        v_out = s_disp_volts;
        pct_out = Battery_VoltageToPct(s_disp_volts);

        if (s_lpf_volts <= BATTERY_LOW_V)
        {
            s_low_latched = 1U;
        }
        else if (s_lpf_volts >= BATTERY_LOW_CLEAR_V)
        {
            s_low_latched = 0U;
        }
        low_out = s_low_latched;
    }
    else
    {
        s_lpf_ready = 0U;
        s_disp_ready = 0U;
        s_lpf_volts = 0.0f;
        s_disp_volts = 0.0f;
        s_win_count = 0U;
        s_win_head = 0U;
        s_low_latched = 0U;
        v_out = v_inst;
        pct_out = 0U;
        low_out = 0U;
    }

    s_poll_started = 1U;
    s_last_poll_ms = now_ms;

#if !defined(BATTERY_HOST_TEST) && BATTERY_ADC_ENABLE
    {
        uint32_t saved = __get_PRIMASK();
        __disable_irq();
        s_bat_raw = raw_adc;
        s_bat_vref_v = use_vref;
        s_bat_volts = v_out;
        s_bat_pct = pct_out;
        s_bat_valid = valid;
        s_bat_low = low_out;
        __set_PRIMASK(saved);
    }
#else
    s_bat_raw = raw_adc;
    s_bat_vref_v = use_vref;
    s_bat_volts = v_out;
    s_bat_pct = pct_out;
    s_bat_valid = valid;
    s_bat_low = low_out;
#endif
}

void Battery_ProcessRaw(uint16_t raw_adc, uint32_t now_ms)
{
    Battery_ProcessRawWithVref(raw_adc, BATTERY_ADC_VREF_V, now_ms);
}

void Battery_Init(void)
{
    Battery_ResetState();
#if !defined(BATTERY_HOST_TEST) && BATTERY_ADC_ENABLE
    battery_hw_init();
    s_inited = 1U;
    {
        float vref_v = battery_hw_measure_vref();
        uint16_t raw_adc = battery_hw_read_ch_mean(s_bat_ch_macro, BATTERY_MEAN_SAMPLES, 2U);
        Battery_ProcessRawWithVref(raw_adc, vref_v, HAL_GetTick());
    }
#else
    s_inited = 1U;
#endif
}

void Battery_Poll(uint32_t now_ms)
{
#if !defined(BATTERY_HOST_TEST) && BATTERY_ADC_ENABLE
    float vref_v;
    uint16_t raw_adc;
    if (!s_inited)
    {
        return;
    }
    if (s_poll_started && (uint32_t)(now_ms - s_last_poll_ms) < BATTERY_POLL_PERIOD_MS)
    {
        return;
    }
    vref_v = battery_hw_measure_vref();
    raw_adc = battery_hw_read_ch_mean(s_bat_ch_macro, BATTERY_MEAN_SAMPLES, 2U);
    Battery_ProcessRawWithVref(raw_adc, vref_v, now_ms);
#else
    (void)now_ms;
    (void)s_inited;
#endif
}

float Battery_VoltageV(void)
{
    return s_bat_volts;
}

float Battery_VrefV(void)
{
    return s_bat_vref_v;
}

uint8_t Battery_Percent(void)
{
    return s_bat_pct;
}

uint8_t Battery_Valid(void)
{
    return s_bat_valid;
}

uint8_t Battery_IsLow(void)
{
    return s_bat_low;
}

uint16_t Battery_RawAdc(void)
{
    return s_bat_raw;
}
