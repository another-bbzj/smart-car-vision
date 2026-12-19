/*
 * ============================================================================
 * 文件名称：Platform_Main.c
 * ============================================================================
 * 模块功能
 * ----------------------------------------------------------------------------
 * 整车装配与调度，本文件是唯一“知道所有模块”的地方：
 *
 *   共享对象：Car_Core（任务层）、TrackState（巡线）、CarVision（视觉缓存）、
 *             MenuState（菜单）、CarParams（掉电参数）、数独结果与收尾状态。
 *
 *   控制中断 Car_PIT_Handler()（5 ms，实测周期）
 *     1. Clock_PeriodUs()        取实际周期
 *     2. Encoder_Delta()         取左右轮计数增量
 *     3. 写参数期间：强制停车、输出 0，丢弃本拍
 *     4. 蓝牙故障 -> 停车并清队列；否则每拍最多解析 32 字节命令
 *     5. track_tick()            按键/发车 + Track_Step 写目标
 *     6. Car_TickDt() + Motor_Apply()  闭环并输出 PWM
 *     7. 视觉：故障则作废缓存，否则每拍最多解析 64 字节
 *     8. finish_tick() + 每 20 拍发一帧 16 通道遥测
 *
 *   主循环
 *     poll_params() 写 Flash（阻塞，必须停车后做）
 *     Vofa_Poll()   缓慢发送遥测
 *     Gyro_Poll()   每 10 ms 读一次陀螺
 *     poll_menu()   每 120 ms 画一行菜单
 *
 *   为什么这样分：
 *     中断里只做“必须准时”的事；刷屏、写 Flash、读陀螺都放主循环，
 *     避免把 5 ms 的控制节拍拖长。视觉解析也放在输出之后，保证电机
 *     输出不受解析耗时影响。
 *
 * 函数列表
 *   static uint8_t copy_tiles(uint8_t tiles[4][9], uint32_t now)
 *   static void    finish_tick(uint32_t now)
 *   static void    poll_menu(void)
 *   static void    track_tick(int32_t l, int32_t r, uint32_t dt_us)
 *   static void    poll_params(void)
 *   void           Car_PIT_Handler(void)
 *   void           Car_Main(void)
 *   void           Car_HoldMotorsOff(void)
 *   uint8_t        Car_GetVisionObservation(CarVisionObservation *out)
 *   uint8_t        Car_GetVisionTile(uint8_t index, CarVisionTile *out)
 * ============================================================================
 */
#include "NEUQ_lib_include.h"
#include "Platform_Main.h"
#include "Drv_Battery.h"
#include "Proto_VisionStatus.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 整车控制对象：目标、实测、PID 和保护计时。 */
static Car_Core car;

/* 巡线状态：里程、航向、赛段。 */
static TrackState track;

/* 偏航率台架与自主比赛状态沿：用于退出比赛后自动恢复槽 0（一圈常态）速度环。 */
static uint8_t bench_was_on;
static uint8_t race_was_on;

/* 视觉协议解析器：只维护观测与数独缓存，不直接控制电机。 */
static CarVision vision;

/* 菜单状态与最近一次发车条件。 */
static MenuState menu;
static StartCondition menu_start;

/* 发车连续帧确认：必须连续 3 个有效赛道帧才 READY。 */
static MenuRoadConfirm launch_road;

/* 蓝牙上位机链路：最近一次解析出完整命令帧的时间；仅用于设备状态显示。
 * 与 Proto_Bluetooth 的运行看门狗（BT_LINK_TIMEOUT_MS=500 ms）相互独立：
 * 这里只回答“上位机还连着吗”，不参与停车保护。 */
static uint32_t bt_last_ms;
#define BT_STATUS_TIMEOUT_MS 2500U

/* 掉电参数：最近一次保存成功的内容，用于判断“RAM 与 Flash 是否一致”。 */
static CarParams saved_params;
static uint8_t params_saved;

/* 数独显示缓冲与求解状态（含行进间实时子块缓存）。 */
static uint8_t result_board[36];
static uint8_t result_status;
static uint8_t live_tile_mask;
static uint8_t live_tiles_cache[4][9];
static volatile uint8_t live_reset_pending;
static volatile uint8_t sudoku_solve_failed_req;

/* 完赛收尾：等车停稳、给最后一帧数独最多 1 s，然后求解。 */
static uint8_t finish_tiles[4][9];
static volatile uint8_t finish_pending, finish_ready;
static uint32_t finish_started_ms, finish_still_ms, display_session;
static uint32_t race_session;    /* 本场比赛绑定的视觉会话；0 表示没有进行中的轮次 */
static uint8_t finish_timing, finish_tile_mask;

/* 整车是否静止（停车且双轮转速近似为零），陀螺零偏标定用。 */
static volatile uint8_t chassis_still;

/* 视觉开关请求：仅“发车控制”页或比赛中请求香橙派开相机；
 * 离开页面自动关；在发车控制页按停车也关，直到重新进入页面、再次发车/OK 或蓝牙/网页发车请求。
 * 香橙派通过 STATUS flags bit7（VISION_REQUEST）读取该请求，不依赖硬件电源控制线。 */
static uint8_t vision_request;
static uint8_t vision_stop_latch;
static uint8_t vision_page_prev;
static uint8_t vision_stop_event;
static uint8_t vision_start_event;

static void vision_gate_tick(void)
{
    uint8_t in_launch_page = (menu.group == MENU_LAUNCH_CTRL) ? 1U : 0U;

    if (!in_launch_page || !vision_page_prev)
    {
        vision_stop_latch = 0U;      /* 离开发车控制页或首次进入：清停车锁存 */
    }
    if (vision_start_event || car.web_auto_launch)
    {
        vision_stop_latch = 0U;
    }
    if (vision_stop_event)
    {
        vision_stop_latch = 1U;
    }
    vision_start_event = 0U;
    vision_stop_event = 0U;
    vision_request = (uint8_t)(((in_launch_page && !vision_stop_latch) ||
                                car.state == CAR_RUN || car.web_auto_launch) ? 1U : 0U);
    vision_page_prev = in_launch_page;
}

#if BOARD_VISION_ENABLE
/* F407 -> Pi STATUS 帧调度状态：周期发送 + 状态变化立即发送；
 * s_motion_epoch 独立于清零的 TrackState，每次里程/航向基准重置递增。 */
static uint16_t status_seq;
static uint32_t status_last_ms;
static uint8_t status_valid;
static uint8_t status_prev_state;
static uint8_t status_prev_flags;
static uint32_t status_prev_session;
static uint8_t status_prev_lap;
static uint8_t status_prev_active;
static uint8_t status_prev_sudoku_epoch;
static uint16_t status_prev_la[5];
static uint8_t s_motion_epoch;
static uint8_t s_sudoku_epoch;
static uint32_t status_busy_drops;
static uint32_t pit_dt_us_max;

typedef struct
{
    uint32_t now_ms;
    float gyro_rate;
    uint8_t gyro_fresh;
    uint8_t valid;
} PitMotionSnapshot;

static PitMotionSnapshot s_pit_motion;
static uint32_t sudoku_last_motion_ms;
#endif

/* 平台层请求标志：写参数、时基重挂、菜单整屏重画。 */
static volatile uint8_t params_pending, params_rebase, menu_refresh;

/* 发车前陀螺仪硬件重初始化与静止校零状态机：每次发车必重校，防撞击后 I²C 锁死或零偏漂移。 */
typedef enum {
    LAUNCH_CALIB_IDLE = 0U,
    LAUNCH_CALIB_REQ  = 1U, /* PIT 已收到发车请求，等待主循环执行 MPU6050 硬件复位并开启校零 */
    LAUNCH_CALIB_WAIT = 2U  /* 主循环已完成硬件重初始化，1 kHz 静止校零中，完成后自动发车 */
} LaunchCalibState;
static volatile uint8_t launch_calib;
static uint8_t launch_orbit_test; /* 发车请求经过异步校零后仍保持原来的类型 */
static uint32_t launch_calib_start_ms;
static uint32_t launch_calib_session;

/* ---------------------------------------------------------------------------
 * 独立看门狗
 * 功能：主循环约 4 s 不喂狗就复位，把“卡在某个忙等/死循环”变成可恢复的重启。
 * 取值：LSI 约 32 kHz，PR=4（/64）得 500 Hz，RLR=2000 -> 4 s。
 * 注意：4 s 大于内部 Flash 擦除时间（约 1~2 s），保存参数不会误复位；
 *       调试 halt 时通过 DBGMCU 冻结计数，不会被看门狗打断。
 *       只允许在主循环末尾喂狗：卡在主循环调用的任何函数里就不会喂。
 * ------------------------------------------------------------------------- */
#define IWDG_RELOAD_COUNT   2000U

static void iwdg_start(void)
{
    __HAL_DBGMCU_FREEZE_IWDG();
    IWDG->KR = 0x5555U;             /* 解锁 PR/RLR */
    IWDG->PR = 4U;                  /* LSI/64 -> 500 Hz */
    IWDG->RLR = IWDG_RELOAD_COUNT;  /* 2000 / 500 = 4 s */
    IWDG->KR = 0xCCCCU;             /* 启动；启动后不能关闭 */
}

static inline void iwdg_feed(void)
{
    IWDG->KR = 0xAAAAU;
}

/* ---------------------------------------------------------------------------
 * 状态灯
 * 功能：心跳灯每 500 ms 翻转；按键灯在每次按下时闪 1~4 下。
 * 取值：UP/DOWN/OK/BACK 分别对应 1/2/3/4 下，每下约 150 ms。
 * 注意：只在 PIT 中断里调用，不和主循环抢 GPIO。
 * ------------------------------------------------------------------------- */
static unsigned key_led_elapsed_ms;
static unsigned key_led_toggles;

static void status_led_key(uint8_t id)
{
    if (id >= KEY_NUM) {
        return;
    }
    key_led_elapsed_ms = 0U;
    key_led_toggles = 2U * ((unsigned)id + 1U) - 1U;   /* 1/3/5/7 次翻转 = 1~4 个脉冲 */
    NEUQ_GPIO_write(BOARD_KEY_LED_PIN, GPIO_High);
}

static void status_led_tick(void)
{
    static unsigned heartbeat_elapsed_ms;

    heartbeat_elapsed_ms += BOARD_PERIOD_MS;
    if (heartbeat_elapsed_ms >= 500U) {
        heartbeat_elapsed_ms -= 500U;
        NEUQ_GPIO_toggle(BOARD_HEARTBEAT_LED_PIN);
    }

    if (key_led_toggles) {
        key_led_elapsed_ms += BOARD_PERIOD_MS;
        if (key_led_elapsed_ms >= 150U) {
            key_led_elapsed_ms -= 150U;
            NEUQ_GPIO_toggle(BOARD_KEY_LED_PIN);
            --key_led_toggles;
        }
    }
}

/*
 * 函数名称：copy_tiles
 * 函数功能：把四个数独子块复制成 4×9 数组，返回已收到子块的位图。
 * 参数说明：tiles —— 目标数组，可为 NULL（只取位图）；
 *           now   —— 当前毫秒时间。
 * 返回参数：位图，bit0..bit3 分别对应左上/右上/左下/右下。
 * 备注信息：必须在 PIT 中或关中断后调用，保证四个块来自同一会话。
 */
static uint8_t copy_tiles(uint8_t tiles[4][9], uint32_t now)
{
    unsigned i;
    uint8_t mask = 0;

    if (track.orbit.test) return 0U;
    for (i = 0; i < 4; ++i)
    {
        CarVisionTile tile;

        if (CarVision_GetTile(&vision, (uint8_t)i, now, &tile))
        {
            mask |= (uint8_t)(1U << i);
            if (tiles)
            {
                memcpy(tiles[i], tile.cells, 9);
            }
        }
    }

    return mask;
}

/*
 * 函数名称：merge_tiles_to_board
 * 函数功能：把当前已收到的数独子块拼进 6×6 棋盘，未收到位置填 0。
 * 参数说明：tiles     —— 四个 3×3 子块缓存；
 *           tile_mask —— bit0..bit3 对应左上/右上/左下/右下；
 *           board     —— 输出 36 格棋盘（1..6 或 0）。
 * 返回参数：无。
 * 备注信息：与 Sudoku_SolveDetailed() 采用完全一致的坐标展开。
 */
static void merge_tiles_to_board(const uint8_t tiles[4][9], uint8_t tile_mask, uint8_t board[36])
{
    unsigned i;

    for (i = 0; i < 36U; ++i)
    {
        unsigned r = i / 6U;
        unsigned c = i % 6U;
        unsigned t = (r / 3U) * 2U + (c / 3U);
        uint8_t d = (tile_mask & (1U << t)) ? tiles[t][(r % 3U) * 3U + (c % 3U)] : 0U;
        board[i] = (d <= 6U) ? d : 0U;
    }
}

/*
 * 函数名称：finish_tick
 * 函数功能：完赛后等车停稳，再收齐最后一帧数独块，最多等 1 s。
 * 参数说明：now —— 当前毫秒时间。
 * 返回参数：无。
 * 备注信息：置 finish_ready 后由主循环求解并显示，求解期间 PIT 阻止新车。
 */
static void finish_tick(uint32_t now)
{
    uint8_t still;

    if (!finish_pending || finish_ready)
    {
        return;
    }

    still = (car.state == CAR_STOP && fabsf(car.speed[0]) < 2 && fabsf(car.speed[1]) < 2);
    if (!still)
    {
        finish_timing = 0;
        return;
    }

    if (!finish_timing)
    {
        finish_still_ms = now;
        finish_timing = 1;
    }
    if (now - finish_still_ms < 100U)
    {
        return;
    }

    if (result_status == SUDOKU_SOLVED)
    {
        finish_tile_mask = 15U;
        finish_ready = 1;
        return;
    }

    finish_tile_mask = copy_tiles(NULL, now);
    if (finish_tile_mask != 15U && now - finish_started_ms < VIS_FINISH_TILE_WAIT_MS)
    {
        return;
    }
    finish_tile_mask = copy_tiles(finish_tiles, now);
    finish_ready = 1;
}

/*
 * 函数名称：chassis_speed_mmps
 * 函数功能：由左右轮实测转速换算车体线速度，单位 mm/s。
 * 参数说明：无。
 * 返回参数：int16 范围内的 mm/s，前进为正；非法值按 0 处理。
 * 备注信息：用 car.speed[]（滤波后实测 rpm）平均，不用菜单目标速度；
 *           换算系数与 TRACK_RPM_TO_MPS 一致（2πR/60）。
 */
static int16_t chassis_speed_mmps(void)
{
    const float mps_per_rpm = 6.2831853f * TRACK_RADIUS_M / 60.0f;
    float v = 0.5f * (car.speed[0] + car.speed[1]) * mps_per_rpm * 1000.0f;

    if (!isfinite(v)) return 0;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)(v >= 0.0f ? (v + 0.5f) : (v - 0.5f));
}

#if BOARD_VISION_ENABLE
static uint8_t pack_i32_scaled(float val, float scale, int32_t *out)
{
    float scaled;
    if (!isfinite(val))
    {
        *out = 0;
        return 0U;
    }
    scaled = val * scale;
    if (!isfinite(scaled) || scaled > 2147483000.0f || scaled < -2147483000.0f)
    {
        *out = 0;
        return 0U;
    }
    *out = (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    return 1U;
}

static uint8_t pack_i16_scaled(float val, float scale, int16_t *out)
{
    float scaled;
    if (!isfinite(val))
    {
        *out = 0;
        return 0U;
    }
    scaled = val * scale;
    if (!isfinite(scaled) || scaled > 32767.0f || scaled < -32768.0f)
    {
        *out = 0;
        return 0U;
    }
    *out = (int16_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    return 1U;
}

/*
 * 函数名称：vision_status_tick
 * 函数功能：组装并调度 F407 -> Pi 的 STATUS 帧（默认 v5 62 B，VISION_STATUS_USE_V5=0 回退 v4 50 B）。
 * 参数说明：now —— 本拍统一采样毫秒时间（与 Track_Step 同拍快照）。
 * 返回参数：无。
 * 备注信息：非比赛 100 ms 周期；比赛期间 v5 采用 20 ms 周期（50 Hz）；
 *           state/flags/bound_session 变化立即发送，最小间隔 20 ms。
 *           发送走非阻塞 UART 接口，忙时丢帧并统计 status_busy_drops，不影响 5 ms 控制节拍。
 */
static void vision_status_tick(uint32_t now)
{
    VisionStatus s;
    CarVisionObservation obs;
    uint8_t frame[VISION_STATUS_MAX_FRAME_SIZE];
    uint8_t flags = 0U;
    uint8_t state = car.state;
    uint32_t session = vision.session_valid ? vision.session : 0U;
    uint8_t active_flags = 0U;
    uint8_t status_lap = (car.motion == CAR_MOTION_RACE) ? track.lap : 0U;
    TrackLapProfile lp;
    uint16_t cur_la[5];
    uint8_t changed;
    uint32_t period_ms;
    uint16_t frame_len;
    uint8_t motion_flags = 0U;
    int32_t odom_mm = 0;
    int32_t yaw_mrad = 0;
    int16_t gyro_mrad_s = 0;
    int16_t omega_ref_mrad_s = 0;
    int16_t speed_cmd_mmps = 0;

    memset(&s, 0, sizeof s);
    Menu_GetLapProfile(&menu, &lp);
    cur_la[0] = lp.lap1_lookahead_px;
    cur_la[1] = lp.lap1_ring_lookahead_px;
    cur_la[2] = lp.lap2_lookahead_px;
    cur_la[3] = lp.lap2_ring_lookahead_px;
    cur_la[4] = lp.sudoku_lookahead_px;
    if (car.motion == CAR_MOTION_RACE && track.sudoku_zone_active)
    {
        active_flags |= VISION_STATUS_ACTIVE_SUDOKU;
    }
    if (car.motion == CAR_MOTION_RACE &&
        (track.sudoku_stage == TRACK_SUDOKU_REWIND ||
         track.sudoku_stage == TRACK_SUDOKU_ENTRY_BACK))
    {
        active_flags |= VISION_STATUS_ACTIVE_SUDOKU_PAUSE;
    }
    if (car.motion == CAR_MOTION_RACE && track.ring_active)
    {
        active_flags |= VISION_STATUS_ACTIVE_RING;
    }

    if (state == CAR_STOP && !finish_pending)
    {
        flags |= VISION_STATUS_FLAG_ALLOW_HELLO;
    }
    if (vision.session_valid)
    {
        flags |= VISION_STATUS_FLAG_SESSION_VALID;
    }
    if (finish_pending)
    {
        flags |= VISION_STATUS_FLAG_FINISH_PENDING;
    }
    if (Uart_VisionFault())
    {
        flags |= VISION_STATUS_FLAG_UART_FAULT;
    }
    if (CarVision_GetObservation(&vision, now, &obs))
    {
        flags |= VISION_STATUS_FLAG_OBS_FRESH;
    }
    if (car.motion == CAR_MOTION_RACE)
    {
        flags |= VISION_STATUS_FLAG_AUTONOMOUS;
    }
    if (CarVision_LinkAlive(&vision, now))
    {
        flags |= VISION_STATUS_FLAG_LINK_ALIVE;
    }
    if (vision_request)
    {
        flags |= VISION_STATUS_FLAG_VISION_REQUEST;
    }

#if VISION_STATUS_USE_V5
    period_ms = (car.motion == CAR_MOTION_RACE || car.bench_enable)
              ? VISION_STATUS_RACE_PERIOD_MS : VISION_STATUS_PERIOD_MS;
#else
    period_ms = VISION_STATUS_PERIOD_MS;
#endif

    changed = (uint8_t)(!status_valid || state != status_prev_state ||
                        flags != status_prev_flags ||
                        session != status_prev_session ||
                        status_lap != status_prev_lap ||
                        active_flags != status_prev_active ||
                        s_sudoku_epoch != status_prev_sudoku_epoch ||
                        memcmp(cur_la, status_prev_la, sizeof cur_la) != 0);
    if (!changed && (uint32_t)(now - status_last_ms) < period_ms)
    {
        return;
    }
    /* 最小发送间隔对周期帧和变化帧同时生效，避免两帧靠得过近。 */
    if (status_valid &&
        (uint32_t)(now - status_last_ms) < VISION_STATUS_MIN_GAP_MS)
    {
        return;
    }

    s.seq = status_seq;
    s.state = state;
    s.fault = car.fault;
    s.flags = flags;
    s.reject = vision.last_reject;
    s.bound_session = session;
    s.accepted = vision.accepted_frames;
    s.rejected = vision.rejected_frames;
    s.bad = vision.bad_frames;
    if (vision.have_observation)
    {
        uint32_t age = (uint32_t)(now - vision.observation.received_ms) +
                       vision.observation.processing_age_ms;
        s.obs_age_ms = (age > 0xFFFFU) ? 0xFFFFU : (uint16_t)age;
    }
    else
    {
        s.obs_age_ms = 0xFFFFU;
    }
    s.uptime_ms = now;
    s.speed_mmps = chassis_speed_mmps();   /* STATUS v2：车体实测速度 */
    s.lap = status_lap;
    /* tile_mask 低 4 位为已确认子块位图，高 4 位为无解清空重置纪元 s_sudoku_epoch（0..15 循环）。 */
    s.tile_mask = (uint8_t)((copy_tiles(NULL, now) & 0x0FU) |
                            ((s_sudoku_epoch & 0x0FU) << 4));

    /* 里程、航向与采样时刻取自同一控制拍快照；字段写入前逐项校验有限性与范围，失效清有效位。 */
    if (pack_i32_scaled(track.distance, 1000.0f, &odom_mm))
    {
        motion_flags |= VISION_STATUS_MOTION_ODOM_VALID;
    }
    s.odom_mm = odom_mm;

    if (pack_i32_scaled(track.yaw, 1000.0f, &yaw_mrad))
    {
        /* 无陀螺时轮差航向仍可置 YAW_VALID，同时清 GYRO_FRESH 供视觉端明确识别降级来源。 */
        motion_flags |= VISION_STATUS_MOTION_YAW_VALID;
    }
    s.yaw_mrad = yaw_mrad;

    if (s_pit_motion.valid && s_pit_motion.gyro_fresh &&
        pack_i16_scaled(s_pit_motion.gyro_rate, 1000.0f, &gyro_mrad_s))
    {
        motion_flags |= VISION_STATUS_MOTION_GYRO_FRESH;
    }
    else
    {
        gyro_mrad_s = 0;
    }
    s.gyro_mrad_s = gyro_mrad_s;

    if (car.motion == CAR_MOTION_RACE || car.bench_enable)
    {
        if (isfinite(track.turn_pwm) && fabsf(track.turn_pwm) >= (TRACK_GYRO_PWM_LIMIT - 1.0f))
        {
            motion_flags |= VISION_STATUS_MOTION_PWM_SAT;
        }
        (void)pack_i16_scaled(track.omega_ref, 1000.0f, &omega_ref_mrad_s);
        (void)pack_i16_scaled(track.speed_cmd, 1000.0f, &speed_cmd_mmps);
    }
    if (car.motion == CAR_MOTION_RACE && status_lap >= 2U) {
        if (track.orbit.test && track.orbit.test_active) {
            motion_flags |= VISION_STATUS_ORBIT_TEST;
        } else if (track.sudoku_stage == TRACK_SUDOKU_DWELL && track.sudoku_hold_tile < 4U &&
            speed_cmd_mmps == 0 && fabsf(car.speed[0]) < 2.f && fabsf(car.speed[1]) < 2.f &&
            (uint32_t)(now - track.sudoku_stage_ms) >= 120U &&
            (uint32_t)(now - sudoku_last_motion_ms) >= 90U) {
            motion_flags |= (uint8_t)(VISION_STATUS_READ_TILE | (track.sudoku_hold_tile << 4));
        } else if (track.orbit.enabled && track.sudoku_stage == TRACK_SUDOKU_DONE &&
                   track.sudoku_tile_mask == 15U) {
            motion_flags |= VISION_STATUS_FIND_POST;
        }
    }
    s.motion_flags = motion_flags;
    s.motion_epoch = s_motion_epoch;
    s.omega_ref_mrad_s = omega_ref_mrad_s;
    s.speed_cmd_mmps = speed_cmd_mmps;

    s.lap1_lookahead_px = cur_la[0];
    s.lap1_ring_lookahead_px = cur_la[1];
    s.lap2_lookahead_px = cur_la[2];
    s.lap2_ring_lookahead_px = cur_la[3];
    s.sudoku_lookahead_px = cur_la[4];
    s.active_flags = active_flags;

#if VISION_STATUS_USE_V5
    frame_len = VisionStatus_EncodeV5(&s, frame);
#else
    frame_len = VisionStatus_Encode(&s, frame);
#endif
    if (frame_len > 0U && Uart_SendVisionStatus(frame, frame_len))
    {
        status_seq++;   /* 只有真正启动发送才推进序号 */
    }
    else if (frame_len > 0U)
    {
        status_busy_drops++;
    }

    status_last_ms = now;
    status_prev_state = state;
    status_prev_flags = flags;
    status_prev_session = session;
    status_prev_lap = status_lap;
    status_prev_active = active_flags;
    status_prev_sudoku_epoch = s_sudoku_epoch;
    memcpy(status_prev_la, cur_la, sizeof cur_la);
    status_valid = 1U;
}
#endif

/*
 * 函数名称：vision_handshake_snapshot
 * 函数功能：把视觉链路的会话、新鲜帧和最近拒绝原因合成握手快照。
 * 参数说明：hs    —— 输出快照，不能为空；
 *           now   —— 当前毫秒时间；
 *           fresh —— 本拍是否有 200 ms 内的新鲜 TYPE=1。
 * 返回参数：无。
 * 备注信息：只在同一执行上下文读取 vision；调用方负责把它传给
 *           Menu_StartCondition 和 MenuView，避免菜单与发车条件两处判断漂移。
 */
static void vision_handshake_snapshot(VisionHandshake *hs, uint32_t now, uint8_t fresh)
{
    if (hs == NULL)
    {
        return;
    }
    hs->enabled = (uint8_t)BOARD_VISION_ENABLE;
    hs->link_alive = (uint8_t)(!Uart_VisionFault() &&
        CarVision_LinkAlive(&vision, now));
    hs->session_valid = vision.session_valid;
    hs->fresh = fresh;
    hs->reject = vision.last_reject;
    hs->phase = VisionHs_Phase(hs->enabled, hs->link_alive, hs->session_valid,
                               hs->fresh, hs->reject);
}

/*
 * 函数名称：poll_menu
 * 函数功能：主循环里按行刷新菜单，每 MENU_REFRESH_MS 画一行。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：整屏快照在临界区内一次性取好，避免同一屏出现新旧混合状态；
 *           数独求解也在本函数里做（阻塞几毫秒，此时车已停）。
 */
static void poll_menu(void)
{
    static MenuView view;
    static uint8_t shown_board[36];
    static unsigned row = LCD_ROWS;
    static uint32_t last;
    static uint8_t shown_result;
    uint32_t now = HAL_GetTick(), mask;

    if (menu_refresh)
    {
        menu_refresh = 0;
        row = LCD_ROWS;
        last = now - MENU_REFRESH_MS;
    }

    if (live_reset_pending)
    {
        mask = __get_PRIMASK();
        __disable_irq();
        live_reset_pending = 0U;
        memset(result_board, 0, sizeof result_board);
        __set_PRIMASK(mask);
        live_tile_mask = 0U;
        memset(live_tiles_cache, 0, sizeof live_tiles_cache);
    }

    /* 行进间/台架实时数独上屏：收到任意子块立即切到数独页并绘制已识别数字，
     * 收齐 4/4 子块后直接在主循环求解并立即显示完整 6×6 答案（不阻塞 5 ms PIT）。
     * 一旦本场已唯一解出（SUDOKU_SOLVED）或已完赛停车，即锁定结果不再被后续帧覆盖，
     * 直到下一轮正式发车才清零重新采集。 */
    {
        uint8_t cur_tiles[4][9];
        uint8_t cur_mask = 0U;
        uint8_t cur_finish_pending;
        uint8_t cur_locked;
        uint8_t cur_rewinding;

        memset(cur_tiles, 0, sizeof cur_tiles);
        mask = __get_PRIMASK();
        __disable_irq();
        cur_finish_pending = finish_pending;
        cur_rewinding = (uint8_t)(car.motion == CAR_MOTION_RACE &&
                                  track.sudoku_stage == TRACK_SUDOKU_REWIND);
        cur_locked = (uint8_t)(track.orbit.test ||
                               result_status == SUDOKU_SOLVED ||
                               (car.motion == CAR_MOTION_RACE &&
                                (result_status == SUDOKU_INVALID ||
                                 result_status == SUDOKU_AMBIGUOUS ||
                                 result_status == SUDOKU_LIMIT)) ||
                               (track.phase == TRACK_SEGMENT_FINISHED &&
                                car.motion != CAR_MOTION_RACE));
        if (!cur_finish_pending && !cur_locked && !cur_rewinding)
        {
            cur_mask = copy_tiles(cur_tiles, now);
        }
        __set_PRIMASK(mask);

        if (!cur_finish_pending && !cur_locked && cur_mask == 0U && live_tile_mask != 0U)
        {
            live_tile_mask = 0U;
            memset(live_tiles_cache, 0, sizeof live_tiles_cache);
        }
        else if (!cur_finish_pending && !cur_locked && !cur_rewinding && cur_mask != 0U &&
                 (cur_mask != live_tile_mask ||
                  memcmp(cur_tiles, live_tiles_cache, sizeof cur_tiles) != 0))
        {
            live_tile_mask = cur_mask;
            memcpy(live_tiles_cache, cur_tiles, sizeof cur_tiles);

            if (cur_mask == 15U)
            {
                uint8_t solved_board[36];
                SudokuStatus solved = Sudoku_SolveDetailed((const uint8_t (*)[9])cur_tiles, solved_board);
                if (solved != SUDOKU_SOLVED)
                {
                    merge_tiles_to_board((const uint8_t (*)[9])cur_tiles, cur_mask, solved_board);
                }
                mask = __get_PRIMASK();
                __disable_irq();
                if (!track.orbit.test && !finish_pending && result_status != SUDOKU_SOLVED &&
                    !(car.motion == CAR_MOTION_RACE && track.sudoku_stage == TRACK_SUDOKU_REWIND) &&
                    !(track.phase == TRACK_SEGMENT_FINISHED && car.motion != CAR_MOTION_RACE))
                {
                    memcpy(result_board, solved_board, sizeof result_board);
                    result_status = (uint8_t)solved;
                    if (solved == SUDOKU_SOLVED)
                    {
                        finish_tile_mask = 15U;
                    }
                    else if (car.motion == CAR_MOTION_RACE)
                    {
                        /* 比赛中 4 块收齐但未解出：保留已识别 4 块与状态，不清空重扫，直接放行做软件盲盒！ */
                        sudoku_solve_failed_req = 1U;
                        finish_tile_mask = 15U;
                    }
                    else
                    {
                        finish_tile_mask = 15U;
                    }
                    Menu_ShowResult(&menu);
                }
                __set_PRIMASK(mask);
            }
            else
            {
                uint8_t partial_board[36];
                merge_tiles_to_board((const uint8_t (*)[9])cur_tiles, cur_mask, partial_board);
                mask = __get_PRIMASK();
                __disable_irq();
                if (!track.orbit.test && !finish_pending && result_status != SUDOKU_SOLVED &&
                    !(car.motion == CAR_MOTION_RACE && track.sudoku_stage == TRACK_SUDOKU_REWIND) &&
                    !(track.phase == TRACK_SEGMENT_FINISHED && car.motion != CAR_MOTION_RACE))
                {
                    memcpy(result_board, partial_board, sizeof result_board);
                    result_status = SUDOKU_COLLECTING;
                    Menu_ShowResult(&menu);
                }
                __set_PRIMASK(mask);
            }
            row = LCD_ROWS;
            last = now - MENU_REFRESH_MS;
        }
    }

    if (finish_ready && finish_pending)
    {
        /* PIT 在 finish_pending 期间禁止新车，求解时数独块是稳定的。
         * 若第二圈行进间已唯一解出，则直接保留既有答案，不再重复覆盖。 */
        uint8_t already_solved;

        mask = __get_PRIMASK();
        __disable_irq();
        already_solved = (uint8_t)(result_status == SUDOKU_SOLVED);
        __set_PRIMASK(mask);

        if (already_solved)
        {
            mask = __get_PRIMASK();
            __disable_irq();
            finish_tile_mask = 15U;
            Menu_ShowResult(&menu);
            finish_ready = finish_pending = 0;
            __set_PRIMASK(mask);
        }
        else
        {
            uint8_t solved_board[36];
            SudokuStatus solved = (finish_tile_mask == 15U) ?
                Sudoku_SolveDetailed((const uint8_t (*)[9])finish_tiles, solved_board) : SUDOKU_MISSING;

            mask = __get_PRIMASK();
            __disable_irq();
            if (solved == SUDOKU_SOLVED)
            {
                memcpy(result_board, solved_board, sizeof result_board);
                result_status = (uint8_t)SUDOKU_SOLVED;
            }
            else if (result_status != SUDOKU_SOLVED)
            {
                result_status = (uint8_t)solved;
            }
            Menu_ShowResult(&menu);
            finish_ready = finish_pending = 0;
            __set_PRIMASK(mask);
        }
        row = LCD_ROWS;
        last = now - MENU_REFRESH_MS;
    }

    if (row == LCD_ROWS)
    {
        unsigned i;
        const Car_PidInc_Struct *pid;
        VisionHandshake hs;
        uint32_t refresh_ms = (car.motion == CAR_MOTION_RACE) ? 400U : MENU_REFRESH_MS;

        if (now - last < refresh_ms)
        {
            return;
        }
        last = now;

        mask = __get_PRIMASK();
        __disable_irq();
        view.menu = menu;
        {
            CarParams current;
            Menu_FillParams(&menu, &car, &current);
            view.params_saved = params_saved;
            view.params_dirty = !params_saved || !CarParams_Equal(&current, &saved_params);
        }
        view.start = menu_start;
        view.launch_road_count = launch_road.count;
        view.race_rpm = Menu_GetRaceRpm(&menu);
        view.race_cmd_rpm = car.target_avg_rpm * (car.fault_derate_us ?
            1.0f - (float)CAR_FAULT_DERATE_PERCENT / 100.0f : 1.0f);
        view.race_rpm_lap2 = Menu_GetRaceRpmLap2(&menu);
        view.state = car.state;
        view.motion = car.motion;
        view.fault = car.fault;
        view.fault_derate = (uint8_t)(car.fault_derate_us > 0U);
        memcpy(view.fault_log, car.fault_log, sizeof view.fault_log);
        view.uptime_s = now / 1000U;
        view.timing_fault_us = car.timing_fault_us;
        view.race_fault_reason = track.fault_reason;
        view.phase = (uint8_t)track.phase;
        view.degraded = (car.motion == CAR_MOTION_RACE) ? track.degraded : 0;
        view.vis_pred_active = (car.motion == CAR_MOTION_RACE) ? track.vis_pred_active : 0;
        view.ring_failsafe = (car.motion == CAR_MOTION_RACE) ? track.ring_failsafe : 0;
        view.zebra_active = (car.motion == CAR_MOTION_RACE) ? track.zebra_active : 0;
        view.sudoku_zone_active = (car.motion == CAR_MOTION_RACE) ? track.sudoku_zone_active : 0;
        view.sudoku_stage = (car.motion == CAR_MOTION_RACE) ? track.sudoku_stage : 0;
        view.orbit_stage = track.orbit.stage;
        view.orbit_wait_yellow = (uint8_t)(track.orbit.test && !track.orbit.test_active);
        view.orbit_test = launch_calib != LAUNCH_CALIB_IDLE ? launch_orbit_test : track.orbit.test;
        view.sudoku_target_tile = (car.motion == CAR_MOTION_RACE) ? track.sudoku_target_tile : 0;
        view.ring_active = (car.motion == CAR_MOTION_RACE) ? track.ring_active : 0;
        view.obs_approach = (car.motion == CAR_MOTION_RACE) ? track.obs_approach : 0;
        view.bypass_stage = (car.motion == CAR_MOTION_RACE) ? track.bypass_stage : 0;
        view.lap = track.lap;
        view.zebra_cross_count = track.zebra_cross_count;
        view.distance = track.distance;
        view.yaw_deg = track.yaw * 57.29578f;
        for (i = 0; i < 2; ++i)
        {
            view.speed[i] = car.speed[i];
            view.reference[i] = car.reference[i];
            view.pwm[i] = car.output[i] / 100.0f;
        }
        pid = car.orbit_wheels ? &car.pid_orbit[0] : &car.pid_speed[0];
        view.gains[0] = pid->kp;
        view.gains[1] = pid->ki;
        view.gains[2] = pid->kd;
        /* 菜单显示“实际生效值”：命令 9 或菜单写过就用 RAM，否则用编译默认。 */
        view.yaw_configured = car.yaw_configured;
        view.yaw_kp = car.yaw_configured ? car.yaw_kp : TRACK_YAW_KP;
        view.yaw_ki = car.yaw_configured ? car.yaw_ki : TRACK_YAW_KI;
        view.yaw_enable = car.yaw_configured ? car.yaw_enable : 1U;
        view.fresh = !Uart_VisionFault() && CarVision_GetObservation(&vision, now, &view.obs);
        view.vision_ok = vision.accepted_frames;
        view.vision_bad = vision.bad_frames;
        view.vision_rejected = vision.rejected_frames;
        view.vision_enabled = (uint8_t)BOARD_VISION_ENABLE;
        view.session_valid = vision.session_valid;
        view.have_obs = vision.have_observation;
        vision_handshake_snapshot(&hs, now, view.fresh);
        view.vision_phase = (uint8_t)hs.phase;
        view.vision_reject = vision.last_reject;
        view.camera_status = CarVision_GetCameraStatus(&vision, now);
        /* 香橙派链路只看是否收到合法帧，与相机是否出图独立。 */
        view.pi_connected = (uint8_t)(!Uart_VisionFault() &&
            CarVision_LinkAlive(&vision, now));
        view.bt_connected = (uint8_t)(bt_last_ms != 0U &&
            (uint32_t)(now - bt_last_ms) <= BT_STATUS_TIMEOUT_MS);
        view.tile_mask = (result_status == SUDOKU_COLLECTING || result_status == SUDOKU_WAITING) ?
            copy_tiles(NULL, now) : finish_tile_mask;
        memcpy(shown_board, result_board, sizeof shown_board);
        shown_result = result_status;
        __set_PRIMASK(mask);

        view.imu_present = Gyro_Present();
        view.launch_calibrating = (uint8_t)(launch_calib != LAUNCH_CALIB_IDLE);
        view.samples = (uint16_t)Gyro_Samples();
        view.samples_target = (uint16_t)Gyro_TargetSamples();
        view.gyro_ok = Gyro_Fresh();
        view.bias_dps = Gyro_BiasRad() * 57.2957795f;
        view.gyro_dps = Gyro_RateRad() * 57.2957795f;
        view.gyro_angle_deg = Gyro_AngleDeg();
        view.battery_v = Battery_VoltageV();
        view.battery_pct = Battery_Percent();
        view.battery_valid = Battery_Valid();
        view.battery_low = Battery_IsLow();
        view.battery_raw = Battery_RawAdc();
        row = 0;
    }

    Menu_DrawRow(&view, row++, shown_board, shown_result);
}

/*
 * 函数名称：poll_launch_calib
 * 函数功能：主循环响应发车前校零请求：解锁 I²C、软复位并唤醒 MPU6050，启动 1 s 静止零偏标定。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：必须在主循环调用（内含 ~220 ms 硬件复位延时），前后喂狗防 IWDG 误复位。
 */
static void poll_launch_calib(void)
{
    uint32_t mask;

    if (launch_calib != LAUNCH_CALIB_REQ)
    {
        return;
    }
    iwdg_feed();
    Gyro_Recalibrate(GYRO_LAUNCH_BIAS_SAMPLES);
    iwdg_feed();

    mask = __get_PRIMASK();
    __disable_irq();
    if (launch_calib == LAUNCH_CALIB_REQ)
    {
        launch_calib = LAUNCH_CALIB_WAIT;
        launch_calib_start_ms = HAL_GetTick();
    }
    __set_PRIMASK(mask);
}

static void menu_jump_launch_page(uint8_t item)
{
    menu.depth = 2U;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = item;
    menu.nav_sp = 1U;
    menu.nav_stack[0] = MENU_RACE;
    menu.parent = MENU_RACE;
}

/* 把一/二圈常态与双环岛全部独立参数同步进巡线状态机。 */
static void sync_track_all_slots(void)
{
    TrackCurveParams curve_slots[TRACK_SLOT_COUNT];
    TrackNavParams nav1, nav2;
    TrackRingParams ring1, ring2;
    TrackLapProfile lp;
    OrbitParams orbit_p;
    uint8_t y1_en, y2_en;
    float y1_kp, y1_ki, y2_kp, y2_ki;
    uint32_t su_kp_x100, su_kd_x100;
    uint16_t su_ki_x100;

    Menu_GetCurveSlots(&menu, curve_slots);
    Menu_GetNavForLap(&menu, 0U, &nav1);
    Menu_GetNavForLap(&menu, 1U, &nav2);
    Menu_GetRingForLap(&menu, 0U, &ring1);
    Menu_GetRingForLap(&menu, 1U, &ring2);
    Menu_GetLapProfile(&menu, &lp);
    Menu_GetYawForLap(&menu, &car, 0U, &y1_en, &y1_kp, &y1_ki);
    Menu_GetYawForLap(&menu, &car, 1U, &y2_en, &y2_kp, &y2_ki);
    Menu_GetSudokuPid(&menu, &su_kp_x100, &su_ki_x100, &su_kd_x100);

    Track_SetCurveSlots(&track, curve_slots);
    Track_SetNavParams(&track, &nav1);
    Track_SetNavParamsLap2(&track, &nav2);
    Track_SetRingParams(&track, &ring1);
    Track_SetRingParamsLap2(&track, &ring2);
    Track_SetLapProfile(&track, &lp);
    Menu_GetOrbitParams(&menu, &orbit_p);
    Track_SetOrbitParams(&track, &orbit_p);
    Car_SetDiffGains(&car, (float)lp.diff_out_pct * 0.01f, (float)lp.diff_in_pct * 0.01f);
    track.yaw_enable = y1_en;
    track.yaw_kp = y1_kp;
    track.yaw_ki = y1_ki;
    Track_SetYawLap2(&track, y2_en, y2_kp, y2_ki);
    Track_SetSudokuPid(&track, su_kp_x100, su_ki_x100, su_kd_x100);
}

static void apply_active_speed_slot(uint8_t slot)
{
    float pid_g[3];
    Menu_GetSpeedPid(&menu, &car, slot, pid_g);
    Car_ApplySpeedPidLive(&car, pid_g[0], pid_g[1], pid_g[2]);
}

static void cancel_launch_calib(void)
{
    if (launch_calib != LAUNCH_CALIB_IDLE && menu.group == MENU_LAUNCH_CTRL &&
        menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_STATUS)
        menu.item[MENU_LAUNCH_CTRL] = launch_orbit_test ? LAUNCH_ITEM_ORBIT_TEST : LAUNCH_ITEM_START;
    launch_calib = LAUNCH_CALIB_IDLE;
}

/*
 * 函数名称：track_tick
 * 函数功能：每拍处理按键/发车，并在自动模式下推进巡线状态机写目标转速。
 * 参数说明：l/r     —— 左右轮本拍计数增量；
 *           dt_us   —— 本拍实际周期，微秒。
 * 返回参数：无。
 * 备注信息：PE10 的停车优先级最高：先处理急停，再处理菜单事件；
 *           发车成功后才启动 Track_Step，避免“未发车就按视觉跑”。
 */
static void track_tick(int32_t l, int32_t r, uint32_t dt_us)
{
    static unsigned scan_ms, stop_release_ms;
    Key_Event_Struct key;
    CarVisionObservation o = {0};
    VisionHandshake hs;
    uint32_t now = HAL_GetTick();
    uint8_t fresh = CarVision_GetObservation(&vision, now, &o);
    uint8_t still = (fabsf(car.speed[0]) < 2 && fabsf(car.speed[1]) < 2);
    uint8_t up, start_race_now = 0;
    MenuAction launch = MENU_IDLE;

    chassis_still = still && car.state == CAR_STOP;
    up = (NEUQ_GPIO_read(KEY_UP_PIN) == GPIO_Low) ? 1U : 0U;
    status_led_tick();                              /* 心跳/按键灯，每 5 ms 推进一步 */

    scan_ms += BOARD_PERIOD_MS;
    if (scan_ms >= KEY_SCAN_PERIOD_MS)
    {
        Key_Scan();
        scan_ms = 0;
    }

    /* 停车优先于排队的 OK，也优先于本拍收到的蓝牙 ARM 与发车前校零；整段按住都算停车/取消。 */
    if (up && (car.state != CAR_STOP || stop_release_ms || launch_calib != LAUNCH_CALIB_IDLE ||
               menu.race_armed == MENU_ARM_ORBIT_TEST))
    {
        vision_stop_event = 1U;
        Car_LocalStop(&car);
        Menu_Disarm(&menu);
        cancel_launch_calib();
        stop_release_ms = KEY_DEBOUNCE_COUNT * KEY_SCAN_PERIOD_MS;
    }
    else if (stop_release_ms)
    {
        Car_LocalStop(&car);
        stop_release_ms -= BOARD_PERIOD_MS;
    }

    if (car.bt_stop_req)
    {
        car.bt_stop_req = 0U;
        car.bt_start_req = 0U;
        car.web_auto_launch = 0U;
        vision_stop_event = 1U;
        Car_LocalStop(&car);
        Menu_Disarm(&menu);
        cancel_launch_calib();
        stop_release_ms = KEY_DEBOUNCE_COUNT * KEY_SCAN_PERIOD_MS;
    }

    if (finish_pending)
    {
        vision_stop_event = 1U;
        Car_LocalStop(&car);
        Menu_Disarm(&menu);
        launch_calib = LAUNCH_CALIB_IDLE;
    }

    /* 停车且收尾完成后结束本轮视觉会话：发送端不必重启，下一次 HELLO
     * 即使会话号相同也能重新绑定，但必须等新的实测道路帧才能发车。 */
    if (car.state == CAR_STOP && !finish_pending && race_session != 0U)
    {
        if (vision.session_valid && vision.session == race_session)
        {
            CarVision_CloseRaceSession(&vision);
            fresh = 0;
        }
        race_session = 0U;
        Menu_Disarm(&menu);
        memset(&launch_road, 0, sizeof launch_road);
    }

    vision_handshake_snapshot(&hs, now, (uint8_t)(fresh && !Uart_VisionFault()));
    menu_start = Menu_StartCondition(&launch_road, &car, still, finish_pending, &hs,
                                     (fresh && !Uart_VisionFault()) ? &o : NULL,
                                     race_session);

    while (Key_GetEvent(&key))
    {
        MenuAction action;

        if (key.type == KEY_EVENT_PRESS)
        {
            status_led_key(key.id);                 /* 每个键按下闪 1~4 下 */
        }
        if (stop_release_ms || (up && key.id != KEY_UP))
        {
            continue;
        }

        if (key.type == KEY_EVENT_PRESS && key.id == KEY_BACK &&
            car.motion == CAR_MOTION_RACE && track.orbit.test)
        {
            /* 空场等待时退出状态页也必须取消，防止之后看到圆盘自行起步。 */
            vision_stop_event = 1U;
            Car_LocalStop(&car);
            Menu_Disarm(&menu);
            break;
        }
        if (key.type == KEY_EVENT_PRESS && key.id == KEY_BACK && launch_calib != LAUNCH_CALIB_IDLE)
        {
            cancel_launch_calib();
            continue;
        }
        if (launch_calib != LAUNCH_CALIB_IDLE)
        {
            continue;
        }
        if (key.type == KEY_EVENT_PRESS && key.id == KEY_OK && car.state == CAR_STOP &&
            menu.group == MENU_LAUNCH_CTRL && (menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_START ||
                                                menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_ORBIT_TEST))
        {
            vision_start_event = 1U; /* 停车后仍留在发车控制页：再按发车启动重新请求视觉 */
        }

        action = Menu_Key(&menu, key, &car, menu_start);
        if (action == MENU_SAVE_PARAMS)
        {
            params_pending = 1;
            Car_LocalStop(&car);
            break;
        }
        if (action == MENU_LAUNCH || action == MENU_LAUNCH_ORBIT_TEST)
        {
            launch = action;
            break;
        }
    }

    /* 本地独测与蓝牙普通发车互斥，不允许等待圆盘时被改成正常巡线。 */
    if (menu.race_armed == MENU_ARM_ORBIT_TEST || launch == MENU_LAUNCH_ORBIT_TEST)
    {
        car.web_auto_launch = 0U;
        car.bt_start_req = 0U;
    }

    /* 手机蓝牙文本发车（START / GO / RUN / 1）：任意菜单页均可直接发车，
     * 走与按键发车完全相同的 1 s 陀螺校零与全参数同步流程，并自动切到比赛状态页。 */
    if (car.bt_start_req)
    {
        car.bt_start_req = 0U;
        vision_start_event = 1U;
        if (launch_calib != LAUNCH_CALIB_IDLE)
        {
            car.bt_start_reason = 0U;
            car.bt_text_event |= BT_EVT_START_CAL;
        }
        else if (car.state == CAR_FAULT)
        {
            car.bt_start_reason = 1U; /* FAULT */
            car.bt_text_event |= BT_EVT_START_FAIL;
        }
        else if (car.state != CAR_STOP)
        {
            car.bt_start_reason = 2U; /* RUNNING */
            car.bt_text_event |= BT_EVT_START_FAIL;
        }
        else if (!still || menu_start == START_MOVING)
        {
            car.bt_start_reason = 3U; /* MOVING */
            car.bt_text_event |= BT_EVT_START_FAIL;
        }
        else if (finish_pending || menu_start == START_RESULT)
        {
            car.bt_start_reason = 4U; /* RESULT */
            car.bt_text_event |= BT_EVT_START_FAIL;
        }
        else if (!BOARD_VISION_ENABLE)
        {
            car.bt_start_reason = 5U; /* VIS_OFF */
            car.bt_text_event |= BT_EVT_START_FAIL;
        }
        else if (menu_start == START_VISION_ERROR)
        {
            car.bt_start_reason = 6U; /* VIS_ERR */
            car.bt_text_event |= BT_EVT_START_FAIL;
        }
        else if (menu_start == START_READY)
        {
            menu.race_armed = 0U;
            menu_jump_launch_page(LAUNCH_ITEM_STATUS);
            launch = MENU_LAUNCH;
            car.bt_start_reason = 0U;
            car.bt_text_event |= BT_EVT_START_CAL;
        }
        else
        {
            /* 视觉尚未绑定/确认完成：进入自动预备，视觉就绪即自动校零发车；发 STOP 可随时取消。 */
            car.web_auto_launch = 1U;
            menu_jump_launch_page(LAUNCH_ITEM_START);
            menu.race_armed = MENU_ARM_RACE;
            car.bt_start_reason = 1U;
            car.bt_text_event |= BT_EVT_START_CAL;
        }
    }

    /* 预备发车：视觉就绪后自动触发，和按 OK 走同一条发车通路。 */
    if (launch_calib == LAUNCH_CALIB_IDLE && launch == MENU_IDLE && !up && !stop_release_ms)
        launch = Menu_PollArmed(&menu, menu_start);
    if (launch != MENU_IDLE)
    {
        car.web_auto_launch = 0U;
        if (car.bt_telem_mode != BT_TELEM_BINARY)
        {
            car.bt_start_reason = 0U;
            car.bt_text_event |= BT_EVT_START_CAL;
        }
    }

    /* 网页/蓝牙自动发车：复用 menu_start（同一套 3 帧/会话/曲率/元素判定）。
     * 与菜单预备相同的取消条件；START_READY 时只发一次。 */
    if (launch_calib == LAUNCH_CALIB_IDLE && car.web_auto_launch)
    {
        if (menu_start == START_READY)
        {
            car.web_auto_launch = 0U;
            menu.race_armed = 0U;
            menu_jump_launch_page(LAUNCH_ITEM_STATUS);
            launch = MENU_LAUNCH;
            if (car.bt_telem_mode != BT_TELEM_BINARY)
            {
                car.bt_start_reason = 0U;
                car.bt_text_event |= BT_EVT_START_CAL;
            }
        }
        else if (menu_start == START_STOP_FIRST || menu_start == START_MOVING ||
                 menu_start == START_RESULT || menu_start == START_NO_VISION ||
                 menu_start == START_VISION_ERROR)
        {
            car.web_auto_launch = 0U;
        }
    }

    /* 每次启动发车必先重初始化并静止校零 MPU6050（约 1.2 s），防止撞击后陀螺锁死或零偏漂移。 */
    if (launch != MENU_IDLE && car.state == CAR_STOP && !finish_pending && launch_calib == LAUNCH_CALIB_IDLE)
    {
        Car_LocalStop(&car);
        launch_orbit_test = (uint8_t)(launch == MENU_LAUNCH_ORBIT_TEST);
        launch_calib = LAUNCH_CALIB_REQ;
        launch_calib_start_ms = now;
        launch_calib_session = o.session;
    }

    if (launch_calib != LAUNCH_CALIB_IDLE)
    {
        Car_LocalStop(&car);
        if (launch_calib == LAUNCH_CALIB_WAIT)
        {
            if (launch_orbit_test && (!Gyro_Present() || !vision.session_valid ||
                vision.session != launch_calib_session || !VISION_STATUS_USE_V5))
            {
                cancel_launch_calib();
            }
            else if (launch_orbit_test ? (Gyro_Calibrated() && Gyro_Fresh() && still &&
                                         !l && !r && fabsf(Gyro_RateRad()) <= .055f &&
                                         fresh && !Uart_VisionFault() && o.session == launch_calib_session)
                                       : (Gyro_Calibrated() || !Gyro_Present()))
            {
                launch_calib = LAUNCH_CALIB_IDLE;
                start_race_now = 1;
            }
            else if ((uint32_t)(now - launch_calib_start_ms) >= GYRO_LAUNCH_CALIB_TIMEOUT_MS)
            {
                cancel_launch_calib();
            }
        }
    }

    if (start_race_now && Car_StartRace(&car))
    {
        TrackLapProfile lp_launch;
        uint32_t sess = o.session ? o.session : launch_calib_session;
        /* 发车前先把停车状态下可能经蓝牙改过的槽 0 速度环镜像到菜单槽 0。 */
        menu.speed_pid[TRACK_SLOT_LAP1_NORMAL][0] = car.pid_speed[0].kp;
        menu.speed_pid[TRACK_SLOT_LAP1_NORMAL][1] = car.pid_speed[0].ki;
        menu.speed_pid[TRACK_SLOT_LAP1_NORMAL][2] = car.pid_speed[0].kd;
        menu.speed_pid_init = 1U;
        Menu_GetLapProfile(&menu, &lp_launch);
        /* 新比赛从空数独缓存开始；Pi 会在 STATUS 进入自主 RUN 时同步 reset。 */
        CarVision_ClearTiles(&vision);
        if (launch_orbit_test)
            Track_StartOrbitTest(&track, menu.orbit_radius_cm, now);
        else
        {
            Track_StartWithRpm(&track, (float)lp_launch.lap1_rpm);
            track.orbit.enabled = menu.orbit_enable;
            track.orbit.radius_cm = menu.orbit_radius_cm;
        }
#if BOARD_VISION_ENABLE
        s_motion_epoch++;
        s_sudoku_epoch = 0U;
#endif
        sync_track_all_slots();
        apply_active_speed_slot(Track_ActiveSlot(&track));
        race_was_on = 1U;
        display_session = sess;
        race_session = sess;
        result_status = SUDOKU_COLLECTING;
        finish_tile_mask = 0U;
        sudoku_solve_failed_req = 0U;
        live_reset_pending = 1U;
        menu_start = START_STOP_FIRST;
        if (car.bt_telem_mode != BT_TELEM_BINARY)
        {
            car.bt_text_event |= (uint8_t)(BT_EVT_START_GO | BT_EVT_STATUS);
        }
    }

    if (car.bench_enable)
    {
        /* 角速度台架：平均速度 PI + 陀螺角速度环直出差速 PWM。 */
        float v;
        TrackDrive bcmd;

        if (!bench_was_on)
        {
            Track_Start(&track);
#if BOARD_VISION_ENABLE
            s_motion_epoch++;
#endif
            Track_SetCurveParams(&track, &menu.curve);
            Track_SetNavParams(&track, &menu.nav);
            bench_was_on = 1U;
        }
        Track_SetNavParams(&track, &menu.nav);
        if (car.yaw_configured)           /* 命令 9 可在台架中在线改增益 */
        {
            track.yaw_kp = car.yaw_kp;
            track.yaw_ki = car.yaw_ki;
            track.yaw_enable = car.yaw_enable;
        }
        v = TRACK_RPM_TO_MPS((float)car.bench_speed_rpm);
        bcmd = Track_BenchStep(&track, v,
                               (float)car.bench_curvature_milli * 0.001f,
                               Gyro_RateRad(), Gyro_Fresh(), dt_us * 0.000001f);
        Car_BenchDirect(&car, bcmd.target_rpm, bcmd.turn_pwm, bcmd.rpm);
    }
    else
    {
        bench_was_on = 0U;
    }

    if (car.motion == CAR_MOTION_RACE)
    {
        float metres = 6.2831853f * TRACK_RADIUS_M / ENCODER_CPR;
        float gyro_rate_snap = Gyro_RateRad();
        uint8_t gyro_fresh_snap = Gyro_Fresh();
#if BOARD_VISION_ENABLE
        s_pit_motion.now_ms = now;
        s_pit_motion.gyro_rate = gyro_rate_snap;
        /* 速度环停车会清速度窗口，直接核验两轮脉冲和角速度。 */
        if (l || r || track.sudoku_stage != TRACK_SUDOKU_DWELL ||
            (gyro_fresh_snap && fabsf(gyro_rate_snap) > .10f))
            sudoku_last_motion_ms = now;
        s_pit_motion.gyro_fresh = gyro_fresh_snap;
        s_pit_motion.valid = 1U;
#endif
        /* 每拍同步四态独立参数、已确认数独块位图及求解状态；倒回物理第 1 块期间保持视觉数独缓存清空。 */
        sync_track_all_slots();
        if (track.sudoku_stage == TRACK_SUDOKU_REWIND)
        {
            CarVision_ClearTiles(&vision);
        }
        Track_SetSudokuTiles(&track, copy_tiles(NULL, now));
        {
            uint8_t solve_st = (uint8_t)TRACK_SUDOKU_SOLVE_PENDING;
            if (result_status == SUDOKU_SOLVED)
            {
                solve_st = (uint8_t)TRACK_SUDOKU_SOLVE_OK;
            }
            else if (sudoku_solve_failed_req ||
                     result_status == SUDOKU_INVALID ||
                     result_status == SUDOKU_AMBIGUOUS ||
                     result_status == SUDOKU_LIMIT)
            {
                sudoku_solve_failed_req = 0U;
                solve_st = (uint8_t)TRACK_SUDOKU_SOLVE_FAILED;
            }
            Track_SetSudokuSolveState(&track, solve_st);
        }
        track.sudoku_stop_cm = menu.sudoku_stop_cm;
        TrackDrive cmd = Track_Step(&track,
                                    (fresh && !Uart_VisionFault()) ? &o : NULL,
                                    l * metres, r * metres, dt_us * 0.000001f,
                                    gyro_rate_snap, gyro_fresh_snap, still, now);
        if (track.sudoku_clear_req)
        {
            track.sudoku_clear_req = 0U;
            CarVision_ClearTiles(&vision);
#if BOARD_VISION_ENABLE
            s_sudoku_epoch = (uint8_t)((s_sudoku_epoch + 1U) & 0x0FU);
#endif
            result_status = SUDOKU_COLLECTING;
            finish_tile_mask = 0U;
            sudoku_solve_failed_req = 0U;
            live_reset_pending = 1U;
        }
        apply_active_speed_slot(Track_ActiveSlot(&track));

        if (track.orbit.test && track.phase == TRACK_SEGMENT_FINISHED)
        {
            /* 盲盒正常完成即停车。 */
            Car_LocalStop(&car);
            vision_stop_event = 1U;
            menu_refresh = 1U;
        }
        else if (track.phase == TRACK_SEGMENT_FAULT)
        {
            Car_Fault(&car, CAR_RACE_FAULT);
            Car_RaceDirect(&car, 0.0f, 0.0f, cmd.rpm);
        }
        else if (track.phase == TRACK_SEGMENT_FINISHED)
        {
            finish_pending = 1;
            finish_ready = finish_timing = 0;
            finish_started_ms = now;
            if (result_status != SUDOKU_SOLVED &&
                result_status != SUDOKU_INVALID &&
                result_status != SUDOKU_AMBIGUOUS &&
                result_status != SUDOKU_LIMIT)
            {
                result_status = SUDOKU_WAITING;
            }
            Menu_ShowResult(&menu);
            Car_LocalStop(&car);
        }
        else if (Orbit_ControlsWheels(&track.orbit))
        {
            Car_RaceOrbitWheels(&car, cmd.rpm, menu.orbit_pid_x100);
        }
        else if (!Track_ActiveYawEnable(&track))
        {
            /* 旁路陀螺角速度环（仅跑速度环）时切回左右轮独立速度环 PID 闭环差速，
             * 避免 Car_RaceDirect 的纯开环前馈 PWM 被电机死区和万向轮摩擦吞掉。 */
            Car_RaceWheels(&car, cmd.rpm);
        }
        else
        {
            Car_RaceDirect(&car, cmd.target_rpm, cmd.turn_pwm, cmd.rpm);
        }
    }
    if (race_was_on && car.motion != CAR_MOTION_RACE)
    {
        /* 完成、急停或中断后恢复一圈常态。保留独测完成/失败状态，人工停止不显示旧动作。 */
        if (track.orbit.test && track.phase != TRACK_SEGMENT_FINISHED && track.phase != TRACK_SEGMENT_FAULT)
        {
            track.orbit.test = 0U;
            track.orbit.test_active = 0U;
            track.orbit.searching = 0U;
            track.orbit.hits = 0U;
            track.orbit.stage = ORBIT_IDLE;
            menu_jump_launch_page(LAUNCH_ITEM_ORBIT_TEST);
        }
        if (menu.speed_pid_init)
        {
            Car_ApplySpeedPidLive(&car,
                                  menu.speed_pid[TRACK_SLOT_LAP1_NORMAL][0],
                                  menu.speed_pid[TRACK_SLOT_LAP1_NORMAL][1],
                                  menu.speed_pid[TRACK_SLOT_LAP1_NORMAL][2]);
        }
        race_was_on = 0U;
    }
    vision_gate_tick();
}

/*
 * 函数名称：poll_params
 * 函数功能：把当前内环增益写入 Flash 掉电保存。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：只在停车且双轮静止时执行；写 Flash 会阻塞取指，写入前先关中断、
 *           撤输出，写完后重建 FIFO、清串口溢出并丢弃残留字节。
 */
static void poll_params(void)
{
    CarParams current;
    CarParamsStatus status;
    uint32_t mask;

    if (!params_pending)
    {
        return;
    }

    mask = __get_PRIMASK();
    __disable_irq();
    if (car.state != CAR_STOP || finish_pending ||
        !(fabsf(car.speed[0]) < 2 && fabsf(car.speed[1]) < 2))
    {
        menu.params_status = PARAMS_STOP_FIRST;
        params_pending = 0;
        menu_refresh = 1;
        __set_PRIMASK(mask);
        return;
    }
    Menu_FillParams(&menu, &car, &current);
    Motor_Apply(0, 0);
    Motor_Apply(1, 0);
    __set_PRIMASK(mask);

    /* 前台执行：保留中断以便 HAL 超时；PIT 已被上方条件挡住；
     * 串口入队暂停，避免把 Flash 阻塞期间堆积的字节当成命令。 */
    Uart_Gate(1);
    Lcd_Print(3, UI_STYLE_WARN, "保存中...请勿断电");
    status = CarParams_FlashSave(&current);
    Uart_Gate(0);

    mask = __get_PRIMASK();
    __disable_irq();
    if (status == PARAMS_SAVED || status == PARAMS_UNCHANGED)
    {
        saved_params = current;
        params_saved = 1;
    }
    menu.params_status = status;
    Car_LocalStop(&car);
    Uart_Reset();
    Uart_Gate(0);
    CarVision_Invalidate(&vision);
    Key_ClearEvents();
    params_rebase = 1;
    params_pending = 0;
    menu_refresh = 1;
    __set_PRIMASK(mask);
}

/*
 * 函数名称：telemetry_i16
 * 函数功能：把浮点量按比例缩放、四舍五入并饱和到 int16 范围。
 * 参数说明：value —— 待打包的浮点值；
 *           scale —— 缩放系数（rpm 用 1，位置 0.01 rev 用 100）。
 * 返回参数：int16 范围内的整数；NaN/过小返回 -32768，过大返回 32767。
 * 备注信息：不依赖 lroundf，避免为了一个遥测帧引入额外的库函数。
 */
static int16_t telemetry_i16(float value, float scale)
{
    float scaled = value * scale;

    if (!(scaled > -32768.0f))          /* NaN 或小于下限 */
    {
        return -32768;
    }
    if (scaled > 32767.0f)
    {
        return 32767;
    }

    return (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

/*
 * 函数名称：telemetry_put_i16
 * 函数功能：把有符号 16 位整数按大端顺序写入字节缓冲。
 * 参数说明：p     —— 目标字节位置；
 *           value —— 待写入的整数。
 * 返回参数：无。
 */
static void telemetry_put_i16(uint8_t *p, int16_t value)
{
    p[0] = (uint8_t)((uint16_t)value >> 8);
    p[1] = (uint8_t)value;
}

/*
 * 函数名称：telemetry_fast_frame
 * 函数功能：组装并发送快帧（左右实测 rpm + 状态），100 Hz。
 * 参数说明：c —— 整车控制对象。
 * 返回参数：无。
 * 备注信息：帧格式 A5 | 左 rpm int16 | 右 rpm int16 | 状态 u8 | XOR。
 */
static void telemetry_fast_frame(const Car_Core *c)
{
    uint8_t frame[7];                   /* 7 字节整帧 */

    frame[0] = 0xA5U;
    telemetry_put_i16(&frame[1], telemetry_i16(c->speed[0], 1.0f));
    telemetry_put_i16(&frame[3], telemetry_i16(c->speed[1], 1.0f));
    frame[5] = c->state;
    frame[6] = (uint8_t)(frame[0] ^ frame[1] ^ frame[2] ^
                         frame[3] ^ frame[4] ^ frame[5]);
    (void)Vofa_PushFrame(frame, sizeof(frame));
}

/*
 * 函数名称：telemetry_slow_frame
 * 函数功能：组装并发送慢帧（左右位置 + 状态），20 Hz。
 * 参数说明：c —— 整车控制对象。
 * 返回参数：无。
 * 备注信息：帧格式 A6 | 左位置 int16(0.01 rev) | 右位置 int16 | 状态 u8 | XOR。
 */
static void telemetry_slow_frame(const Car_Core *c)
{
    uint8_t frame[7];                   /* 7 字节整帧 */

    frame[0] = 0xA6U;
    telemetry_put_i16(&frame[1], telemetry_i16(c->position[0], 100.0f));
    telemetry_put_i16(&frame[3], telemetry_i16(c->position[1], 100.0f));
    frame[5] = c->state;
    frame[6] = (uint8_t)(frame[0] ^ frame[1] ^ frame[2] ^
                         frame[3] ^ frame[4] ^ frame[5]);
    (void)Vofa_PushFrame(frame, sizeof(frame));
}

/* 偏航率调参帧分频：3 × 5 ms = 66.7 Hz，9 B → 约 600 B/s。 */
#define TELEMETRY_YAW_TICKS 3U

/*
 * 函数名称：telemetry_yaw_frame
 * 函数功能：发送 A8 偏航率调参帧（9 B，66.7 Hz）。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：帧格式
 *     A8 | ω_ref int16 | ω_gyro int16 | ω_cmd int16 | status:u8 | XOR
 *   ω 均为 rad/s、放大 1000。status 位：
 *     bit0 偏航率环启用，bit1 陀螺有效，bit2 指令饱和，bit3 修正饱和，
 *     bit4 比赛模式，bit5 RUN，bit6 正常巡线段，bit7 存在故障记录。
 *   该帧只在命令 9 打开数据流时发送，独占遥测带宽（A5/A6/A7 暂停），
 *   使 9600 蓝牙也能获得 66 Hz 的偏航率数据。
 */
static void telemetry_yaw_frame(void)
{
    uint8_t frame[9];
    uint8_t status = 0U;
    float gyro = Gyro_Fresh() ? Gyro_RateRad() : 0.0f;
    float ref = 0.0f, cmd = 0.0f;
    unsigned k;

    if (car.motion == CAR_MOTION_RACE || car.bench_enable)
    {
        ref = track.omega_ref;
        cmd = track.omega_cmd;
    }
    if (track.yaw_enable) status |= 1U;
    if (Gyro_Fresh()) status |= 2U;
    if (fabsf(track.turn_pwm) >= TRACK_GYRO_PWM_LIMIT - 1.0f) status |= 4U;
    if (track.yaw_enable && fabsf(track.yaw_integral) >= TRACK_GYRO_I_LIMIT_PWM - 1.0f) status |= 8U;
    if (car.motion == CAR_MOTION_RACE) status |= 16U;
    if (car.state == CAR_RUN) status |= 32U;
    if (car.motion == CAR_MOTION_RACE && track.phase == TRACK_SEGMENT_TRACK) status |= 64U;
    if (car.fault != CAR_NO_FAULT) status |= 128U;

    frame[0] = 0xA8U;
    telemetry_put_i16(frame + 1, telemetry_i16(ref, 1000.0f));
    telemetry_put_i16(frame + 3, telemetry_i16(gyro, 1000.0f));
    telemetry_put_i16(frame + 5, telemetry_i16(cmd, 1000.0f));
    frame[7] = status;
    frame[8] = 0U;
    for (k = 0; k < 8U; ++k) frame[8] ^= frame[k];
    (void)Vofa_PushFrame(frame, sizeof frame);
}

/* 诊断慢帧分频：100 × 5 ms = 500 ms（2 Hz）。
 * 生产蓝牙是 9600：A5(700 B/s)+A6(140 B/s)+A7(50 B/s)=890 B/s，留出余量。
 * 台架调参时把蓝牙改成 115200，并把这里临时改为 2（100 Hz）。 */
#define TELEMETRY_DIAG_TICKS 100U

/*
 * 函数名称：telemetry_diag_frame
 * 函数功能：发送曲率滤波与偏航率环诊断帧（A7），生产 2 Hz。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：帧格式
 *     A7 | κ_target | κ_far | κ_cmd | κ_track | κ_pp
 *        | gear:u8 | ω_ref | ω_gyro | ω_cmd | v_mmps | speed_mmps | L | XOR
 *   κ 与 ω 均为 int16、放大 1000；v 与 speed_mmps 为 mm/s。
 *   κ_far 复用原 κ_shaped 槽位：远端预瞄曲率（仅用于提前降速，无效时为 0）。
 *   L 是图像端预瞄距离，控制端不可见，固定填 0 占位。
 */
static void telemetry_diag_frame(void)
{
    uint8_t frame[25];              /* 1 + 5×2 + 1 + 3×2 + 3×2 + 1 */
    unsigned i = 1U, k;

    frame[0] = 0xA7U;
    telemetry_put_i16(frame + i, telemetry_i16(track.curve_target, 1000.0f)); i += 2U;
    telemetry_put_i16(frame + i, telemetry_i16(track.far_curve_valid ? track.curve_far : 0.0f, 1000.0f)); i += 2U; /* κ_far（原 κ_shaped 占位） */
    telemetry_put_i16(frame + i, telemetry_i16(track.curve_cmd, 1000.0f)); i += 2U; /* κ_cmd */
    telemetry_put_i16(frame + i, telemetry_i16(track.curve_track, 1000.0f)); i += 2U;
    telemetry_put_i16(frame + i, telemetry_i16(track.curve_pp, 1000.0f)); i += 2U;
    frame[i++] = 0U;   /* 曲率三档滤波已删除，占位 0 */
    telemetry_put_i16(frame + i, telemetry_i16(track.omega_ref, 1000.0f)); i += 2U;
    telemetry_put_i16(frame + i, telemetry_i16(track.omega_gyro, 1000.0f)); i += 2U;
    telemetry_put_i16(frame + i, telemetry_i16(track.omega_cmd, 1000.0f)); i += 2U;
    telemetry_put_i16(frame + i, telemetry_i16(track.speed_cmd, 1000.0f)); i += 2U;
    telemetry_put_i16(frame + i, chassis_speed_mmps()); i += 2U;
    telemetry_put_i16(frame + i, 0); i += 2U;   /* L：控制端不可见，占位 */
    frame[i] = 0U;
    for (k = 0; k < i; ++k) frame[i] ^= frame[k];
    (void)Vofa_PushFrame(frame, i + 1U);
}

/* 发车状态帧：无变化时 1 Hz 重发；变化最快 5 Hz，避免和 A5/A6/A7
 * 一起超过 9600 蓝牙带宽（7 B × 5 = 35 B/s，总计约 925 B/s）。 */
#define LAUNCH_STATUS_HEARTBEAT_MS 1000U
#define LAUNCH_STATUS_MIN_GAP_MS   200U

/*
 * 函数名称：launch_status_tick
 * 函数功能：发送 A9 发车状态帧（8 B），变化立即发 + 1 Hz 心跳。
 * 参数说明：now —— 当前毫秒时间。
 * 返回参数：无。
 * 备注信息：帧格式
 *     A9 | start_condition:u8 | handshake_phase:u8 | flags:u8
 *        | element:u8 | road_confirm:u8 | state:u8 | XOR
 *   element 为最近一帧道路观测的元素（0..8），无新鲜观测时为 255；
 *   元素只显示、不阻止发车。flags: bit0 网页自动发车预备，bit1 视觉已启用，
 *   bit2 数独收尾中，bit3 比赛模式，bit4 有故障记录，bit5 视觉链路在线，
 *   bit6 视觉串口故障，bit7 已绑定会话。
 *   字段与车端菜单的 Menu_StartCondition / VisionHs_Phase 完全同源，
 *   网页因此能显示和菜单一致的“发车条件/握手阶段/元素/3 帧确认”状态。
 *   变化帧最小间隔 200 ms（5 Hz），和 A5/A6/A7 一起仍低于 9600 带宽。
 */
static void launch_status_tick(uint32_t now)
{
    static uint8_t prev[6];
    static uint32_t last_ms;
    static uint8_t valid;
    CarVisionObservation obs;
    VisionHandshake hs;
    uint8_t fresh = CarVision_GetObservation(&vision, now, &obs);
    uint8_t flags = 0U;
    uint8_t frame[8];
    uint8_t changed;
    unsigned k;

    vision_handshake_snapshot(&hs, now, (uint8_t)(fresh && !Uart_VisionFault()));

    if (car.web_auto_launch) flags |= 1U;
    if (BOARD_VISION_ENABLE) flags |= 2U;
    if (finish_pending) flags |= 4U;
    if (car.motion == CAR_MOTION_RACE) flags |= 8U;
    if (car.fault != CAR_NO_FAULT) flags |= 16U;
    if (CarVision_LinkAlive(&vision, now)) flags |= 32U;
    if (Uart_VisionFault()) flags |= 64U;
    if (vision.session_valid) flags |= 128U;

    frame[1] = (uint8_t)menu_start;
    frame[2] = (uint8_t)hs.phase;
    frame[3] = flags;
    frame[4] = fresh ? obs.element : 0xFFU;
    frame[5] = launch_road.count;
    frame[6] = car.state;

    changed = (uint8_t)(!valid ||
                        frame[1] != prev[0] || frame[2] != prev[1] ||
                        frame[3] != prev[2] || frame[4] != prev[3] ||
                        frame[5] != prev[4] || frame[6] != prev[5]);
    if (!changed && (uint32_t)(now - last_ms) < LAUNCH_STATUS_HEARTBEAT_MS) return;
    if (valid && (uint32_t)(now - last_ms) < LAUNCH_STATUS_MIN_GAP_MS) return;

    frame[0] = 0xA9U;
    frame[7] = 0U;
    for (k = 0; k < 7U; k++) frame[7] ^= frame[k];
    if (Vofa_PushFrame(frame, sizeof frame))
    {
        memcpy(prev, frame + 1, 6U);
        valid = 1U;
        last_ms = now;
    }
}

/* PWM 分解帧分频：与 A6 慢帧相同，20 Hz（115200 波特率下有充裕带宽）。 */
#define TELEMETRY_PWM_TICKS BOARD_TELEMETRY_SLOW_TICKS

/*
 * 函数名称：telemetry_pwm_frame
 * 函数功能：发送 AA PWM 分解帧（10 B），20 Hz。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：帧格式
 *     AA | output[0]:i16 | output[1]:i16 | pwm_base:i16 | turn_pwm:i16 | XOR
 *   值均为原始 PWM 整数（±9000 范围），直接截断到 int16。
 *   整帧 10 字节：1 帧号 + 4×2 数据 + 1 校验。
 */
static void telemetry_pwm_frame(void)
{
    uint8_t frame[10];
    unsigned k;

    frame[0] = 0xAAU;
    telemetry_put_i16(frame + 1, (int16_t)car.output[0]);
    telemetry_put_i16(frame + 3, (int16_t)car.output[1]);
    telemetry_put_i16(frame + 5, (int16_t)car.pwm_base);
    telemetry_put_i16(frame + 7, (int16_t)car.turn_pwm);
    frame[9] = 0U;
    for (k = 0; k < 9U; ++k) frame[9] ^= frame[k];
    (void)Vofa_PushFrame(frame, sizeof frame);
}

/*
 * 函数名称：telemetry_param_frame
 * 函数功能：发送 AB 参数回送帧（7 B），按需逐个回送。
 * 参数说明：index —— 参数索引；value —— 参数值（大端 int32）。
 * 返回参数：无。
 * 备注信息：帧格式
 *     AB | index:u8 | value[0..3]:i32(BE) | XOR
 */
static void telemetry_param_frame(uint8_t index, int32_t value)
{
    uint8_t frame[7];
    unsigned k;

    frame[0] = 0xABU;
    frame[1] = index;
    frame[2] = (uint8_t)((uint32_t)value >> 24);
    frame[3] = (uint8_t)((uint32_t)value >> 16);
    frame[4] = (uint8_t)((uint32_t)value >> 8);
    frame[5] = (uint8_t)((uint32_t)value);
    frame[6] = 0U;
    for (k = 0; k < 6U; ++k) frame[6] ^= frame[k];
    (void)Vofa_PushFrame(frame, sizeof frame);
}

/* 手机文本遥测速率（仅 BT_TELEM_TEXT 模式有效，9600 下约占 30% 带宽）。 */
#define BT_TEXT_PERIOD_MS          250U
#define BT_TEXT_CHANGE_MIN_GAP_MS  100U

static const char *bt_element_name(uint8_t el)
{
    switch (el)
    {
        case VISION_ELEMENT_NONE:   return "NONE";
        case VISION_ELEMENT_RING:   return "RING";
        case VISION_ELEMENT_CROSS:  return "CROSS";
        case VISION_ELEMENT_GAP:    return "GAP";
        case VISION_ELEMENT_GREEN:  return "GREEN";
        case VISION_ELEMENT_YELLOW: return "YELLOW";
        case VISION_ELEMENT_RED:    return "RED";
        case VISION_ELEMENT_FINISH: return "FINISH";
        case VISION_ELEMENT_TAG:    return "TAG";
        case VISION_ELEMENT_ZEBRA:  return "ZEBRA";
        case 254U:                  return "NO_VIS";
        case 255U:                  return "STALE";
        default:                    return "UNK";
    }
}

static const char *bt_phase_name(uint8_t phase)
{
    switch (phase)
    {
        case TRACK_SEGMENT_TRACK:    return "TRK";
        case TRACK_SEGMENT_GAP:      return "GAP";
        case TRACK_SEGMENT_BYPASS:   return "BYP";
        case TRACK_SEGMENT_RED:      return "RED";
        case TRACK_SEGMENT_FINISHED: return "FIN";
        case TRACK_SEGMENT_FAULT:    return "FLT";
        default:                     return "UNK";
    }
}

/* 不用 printf %f：整数放大 100 倍格式化两位小数，兼容 MicroLIB 且零告警。 */
static void bt_fmt_2dp(char *buf, size_t size, float val)
{
    long centi;
    unsigned long mag;
    char sign;

    if (!isfinite(val))
    {
        (void)snprintf(buf, size, "---");
        return;
    }
    if (val > 99.99f) val = 99.99f;
    if (val < -99.99f) val = -99.99f;
    centi = (long)((val >= 0.0f) ? (val * 100.0f + 0.5f) : (val * 100.0f - 0.5f));
    sign = (centi < 0L) ? '-' : '+';
    mag = (unsigned long)((centi < 0L) ? -centi : centi);
    (void)snprintf(buf, size, "%c%lu.%02lu", sign, mag / 100UL, mag % 100UL);
}

static void bt_text_push(const char *s)
{
    size_t len = strlen(s);
    uint32_t mask = __get_PRIMASK();

    __disable_irq();
    (void)Vofa_PushFrame((const uint8_t *)s, (uint32_t)len);
    __set_PRIMASK(mask);
}

static void poll_bt_text(void)
{
    static uint8_t prev_valid;
    static uint8_t prev_el, prev_state, prev_phase, prev_kcode;
    static uint32_t last_ms;
    uint32_t now = HAL_GetTick();
    uint32_t mask;
    uint8_t telem_mode, events, start_reason, state, motion, fault, phase, lap, have_curve, zcross;
    uint8_t fresh, link_alive, vis_fault, el, k_code, k_has_val, changed;
    int16_t rpm_l, rpm_r, set_rpm, turn_pwm_i, pwm_l, pwm_r;
    float curve_cmd;
    CarVisionObservation obs;
    const char *k_stat;
    char k_str[12], d_str[12], sec_str[40], hdr[24], el_tag[8], line[128];

    memset(&obs, 0, sizeof(obs));
    mask = __get_PRIMASK();
    __disable_irq();
    telem_mode = car.bt_telem_mode;
    events = car.bt_text_event;
    start_reason = car.bt_start_reason;
    car.bt_text_event = 0U;
    state = car.state;
    motion = car.motion;
    fault = car.fault;
    rpm_l = telemetry_i16(car.speed[0], 1.0f);
    rpm_r = telemetry_i16(car.speed[1], 1.0f);
    set_rpm = telemetry_i16(car.target_avg_rpm, 1.0f);
    turn_pwm_i = telemetry_i16(car.turn_pwm, 1.0f);
    pwm_l = telemetry_i16(car.output[0], 0.01f);
    pwm_r = telemetry_i16(car.output[1], 0.01f);
    phase = (uint8_t)track.phase;
    lap = track.lap;
    have_curve = track.have_curve;
    zcross = track.zebra_cross_count;
    curve_cmd = track.curve_cmd;
    fresh = CarVision_GetObservation(&vision, now, &obs);
    link_alive = CarVision_LinkAlive(&vision, now);
    vis_fault = Uart_VisionFault();
    __set_PRIMASK(mask);

    if (telem_mode == BT_TELEM_BINARY)
    {
        prev_valid = 0U;
        return;
    }

    if (events & BT_EVT_STOP)
    {
        bt_text_push("[BT] STOP OK\r\n");
    }
    if (events & BT_EVT_START_CAL)
    {
        if (start_reason == 1U)
        {
            bt_text_push("[BT] START ARMED (wait vision)\r\n");
        }
        else
        {
            bt_text_push("[BT] START CAL (keep still 1s)\r\n");
        }
    }
    if (events & BT_EVT_START_GO)
    {
        bt_text_push("[BT] START GO\r\n");
    }
    if (events & BT_EVT_START_FAIL)
    {
        static const char *const reasons[] = {
            "BUSY", "FAULT(send STOP)", "RUNNING", "MOVING", "RESULT", "VIS_OFF", "VIS_ERR"
        };
        const char *rsn = (start_reason < (uint8_t)(sizeof reasons / sizeof reasons[0]))
                        ? reasons[start_reason] : "REJECT";
        (void)snprintf(line, sizeof(line), "[BT] START REJECT: %s\r\n", rsn);
        bt_text_push(line);
    }
    if (events & BT_EVT_TEXT_ON)
    {
        bt_text_push("[BT] TEXT LIVE\r\n");
    }
    if (events & BT_EVT_TEXT_OFF)
    {
        bt_text_push("[BT] TEXT MUTE (send ON/T to resume)\r\n");
    }
    if (events & BT_EVT_HELP)
    {
        bt_text_push("[BT] CMD: START(GO/1) STOP(S/0) STAT(?) ON(T) OFF BIN HELP\r\n");
    }

    if (fresh)
    {
        el = obs.element;
    }
    else if (!link_alive || vis_fault)
    {
        el = 254U;
    }
    else
    {
        el = 255U;
    }

    if (fresh && (obs.valid_mask & VISION_CURVATURE_VALID))
    {
        bt_fmt_2dp(k_str, sizeof(k_str), obs.curvature_inv_m);
        k_has_val = 1U;
        if (obs.valid_mask & VISION_CURVATURE_ESTIMATED)
        {
            k_stat = "EST";
            k_code = 2U;
        }
        else
        {
            k_stat = "OK";
            k_code = 1U;
        }
    }
    else if (motion == CAR_MOTION_RACE && have_curve)
    {
        bt_fmt_2dp(k_str, sizeof(k_str), curve_cmd);
        k_has_val = 1U;
        k_stat = "HOLD";
        k_code = 3U;
    }
    else if (fresh)
    {
        k_has_val = 0U;
        k_stat = "NONE";
        k_code = 4U;
    }
    else
    {
        k_has_val = 0U;
        k_stat = "LOST";
        k_code = 5U;
    }
    if (!k_has_val)
    {
        (void)snprintf(k_str, sizeof(k_str), "---");
    }

    changed = (uint8_t)(!prev_valid || el != prev_el || state != prev_state ||
                        phase != prev_phase || k_code != prev_kcode);
    if (!((events & BT_EVT_STATUS) ||
          (telem_mode == BT_TELEM_TEXT &&
           (!prev_valid ||
            (uint32_t)(now - last_ms) >= BT_TEXT_PERIOD_MS ||
            (changed && (uint32_t)(now - last_ms) >= BT_TEXT_CHANGE_MIN_GAP_MS)))))
    {
        return;
    }

    if (state == CAR_STOP)
    {
        (void)snprintf(hdr, sizeof(hdr), "[STOP]");
    }
    else if (state == CAR_FAULT)
    {
        (void)snprintf(hdr, sizeof(hdr), "[FLT%u]", (unsigned)fault);
    }
    else if (motion == CAR_MOTION_RACE)
    {
        (void)snprintf(hdr, sizeof(hdr), "[RACE:%s L%u C%u]", bt_phase_name(phase),
                       (unsigned)lap, (unsigned)zcross);
    }
    else
    {
        (void)snprintf(hdr, sizeof(hdr), "[MAN]");
    }

    if (fresh && el == VISION_ELEMENT_TAG && obs.tag_id < 8U)
    {
        (void)snprintf(el_tag, sizeof(el_tag), "#%u", (unsigned)obs.tag_id);
    }
    else
    {
        el_tag[0] = '\0';
    }

    if (fresh && (obs.valid_mask & VISION_DISTANCE_VALID))
    {
        char dist_num[10];
        bt_fmt_2dp(dist_num, sizeof(dist_num), obs.distance_m);
        (void)snprintf(d_str, sizeof(d_str), " D=%s", (dist_num[0] == '+') ? (dist_num + 1) : dist_num);
    }
    else
    {
        d_str[0] = '\0';
    }

    if (motion == CAR_MOTION_RACE)
    {
        (void)snprintf(sec_str, sizeof(sec_str), " SET=%d T=%d P=%d/%d",
                       (int)set_rpm, (int)turn_pwm_i, (int)pwm_l, (int)pwm_r);
    }
    else if (fresh && (obs.valid_mask & VISION_TRACK_CURVATURE_VALID))
    {
        char kt_num[10];
        bt_fmt_2dp(kt_num, sizeof(kt_num), obs.track_curvature_inv_m);
        (void)snprintf(sec_str, sizeof(sec_str), " KT=%s", kt_num);
    }
    else
    {
        sec_str[0] = '\0';
    }

    (void)snprintf(line, sizeof(line), "%s EL=%s%s%s K=%s(%s)%s RPM=%d/%d\r\n",
                   hdr, bt_element_name(el), el_tag, d_str, k_str, k_stat, sec_str,
                   (int)rpm_l, (int)rpm_r);
    bt_text_push(line);

    prev_valid = 1U;
    prev_el = el;
    prev_state = state;
    prev_phase = phase;
    prev_kcode = k_code;
    last_ms = now;
}

/*
 * 函数名称：Car_PIT_Handler
 * 函数功能：5 ms 控制中断：采样、解析、控制、输出、视觉、遥测。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：执行顺序固定；电机输出在视觉解析之前完成，避免解析耗时
 *           影响 PWM 相位。遥测为打包二进制帧：A5 快帧 100 Hz、
 *           A6 慢帧 20 Hz，合计约 840 B/s。
 */
void Car_PIT_Handler(void)
{
    static unsigned telemetry_fast; /* 快帧分频计数 */
    static unsigned telemetry_slow; /* 慢帧分频计数 */
    static unsigned telemetry_diag; /* 诊断帧分频计数 */
    static unsigned telemetry_yaw;  /* 偏航率调参帧分频计数 */
    static unsigned telemetry_pwm;  /* PWM 分解帧分频计数 */
    static unsigned telemetry_param;/* 参数回送帧分频计数 */
    unsigned n;                     /* 本拍已处理的字节数 */
    uint8_t byte;                   /* 从 FIFO 读出的临时字节 */
    uint32_t dt_us;                 /* 实际控制周期，微秒 */
    int32_t l;                      /* 左轮本拍计数增量 */
    int32_t r;                      /* 右轮本拍计数增量 */
    VisionHandshake hs;             /* 本拍视觉握手快照 */

    dt_us = Clock_PeriodUs();
#if BOARD_VISION_ENABLE
    if (dt_us > pit_dt_us_max)
    {
        pit_dt_us_max = dt_us;
    }
    s_pit_motion.now_ms = HAL_GetTick();
    s_pit_motion.gyro_rate = Gyro_RateRad();
    s_pit_motion.gyro_fresh = Gyro_Fresh();
    s_pit_motion.valid = 1U;
#endif

    l = Encoder_Delta(0);
    r = Encoder_Delta(1);

    /* Flash 阻塞期间不做控制：保持停车、双轮输出 0，并丢弃本拍采样。 */
    if (params_pending || params_rebase)
    {
        params_rebase = 0;
        Car_LocalStop(&car);
        Motor_Apply(0, 0);
        Motor_Apply(1, 0);
        return;
    }

    /* A8 数据流租约：网页约 1 Hz 刷新；网页异常退出后自动恢复常规遥测。 */
    if (car.yaw_tune_stream)
    {
        if (car.yaw_stream_lease_ms > BOARD_PERIOD_MS)
        {
            car.yaw_stream_lease_ms -= BOARD_PERIOD_MS;
        }
        else
        {
            Car_SetYawStream(&car, 0U);
        }
    }

    /* 偏航率台架租约：网页 20 Hz 刷新；网页异常后自动退出并停车。 */
    if (car.bench_enable)
    {
        if (car.bench_lease_ms > BOARD_PERIOD_MS)
        {
            car.bench_lease_ms -= BOARD_PERIOD_MS;
        }
        else
        {
            car.bench_enable = 0U;
            car.bench_lease_ms = 0U;
            Car_LocalStop(&car);
        }
    }

    /* 蓝牙字节可能丢失，不再信任残留队列：先停车，再清空。 */
    if (Uart_BtFault())
    {
        if (car.motion != CAR_MOTION_RACE)
        {
            Car_Fault(&car, CAR_RX_FAULT);
        }
        Uart_DrainBt();
        Uart_ClearBtFault();
    }
    else
    {
        uint32_t now = HAL_GetTick();
        uint32_t frames = car.frames;

        /* 每拍最多处理 32 字节，限制串口解析占用的中断时间。 */
        for (n = 0; n < 32U && Uart_TakeBt(&byte); n++)
        {
            Car_FeedByte(&car, byte);
        }
        /* 解析出完整命令帧才认为上位机在线；纯串口噪声不刷新。 */
        if (car.frames != frames) bt_last_ms = now;
    }

    /*
     * 视觉先于控制解析（每拍最多 64 字节，168 MHz 仅约 15 us）：
     * 刚进 FIFO 的最新视觉帧在本拍立刻参与 Track_Step，减少整整 5 ms 死区延迟。
     */
    chassis_still = (uint8_t)(car.state == CAR_STOP &&
                              fabsf(car.speed[0]) < 2.0f && fabsf(car.speed[1]) < 2.0f);
    if (Uart_VisionFault())
    {
        CarVision_Invalidate(&vision);
        Uart_DrainVision();
        Uart_ClearVisionFault();
    }
    else
    {
        uint32_t now = HAL_GetTick();

        for (n = 0; n < 64U && Uart_TakeVision(&byte); n++)
        {
            uint32_t accepted = vision.accepted_frames;
            CarVisionObservation road;
            uint8_t road_fresh;

            /* 只有停车状态才允许接受新的 HELLO 会话。 */
            CarVision_Feed(&vision, byte, now,
                           (car.state == CAR_STOP && !finish_pending) ? 1U : 0U);
            if (vision.accepted_frames == accepted) continue;

            /* 每接受一帧就推进一次发车确认，避免一拍内多帧被漏计。 */
            road_fresh = CarVision_GetObservation(&vision, now, &road);
            vision_handshake_snapshot(&hs, now,
                                      (uint8_t)(road_fresh && !Uart_VisionFault()));
            menu_start = Menu_StartCondition(&launch_road, &car, chassis_still,
                                             finish_pending, &hs,
                                             (road_fresh && !Uart_VisionFault()) ? &road : NULL,
                                             race_session);
        }
    }

    /* 视觉会话切换：仅在尚未定格结果（采集中）时清空实时预览缓冲；
     * 完赛停车后 CarVision_CloseRaceSession 会立刻触发香橙派自动重绑新会话，
     * 此时必须保留本场已解/已收尾的数独结果与棋盘，直到下一轮正式发车才清零。 */
    if (vision.session_valid && vision.session != display_session)
    {
        display_session = vision.session;
        if (result_status == SUDOKU_COLLECTING)
        {
            finish_tile_mask = 0U;
            live_reset_pending = 1U;
        }
    }

    /* 用实测周期更新控制器，并把双轮输出应用到电机。 */
    if (dt_us >= TASK_MIN_CONTROL_US && dt_us <= TASK_MAX_CONTROL_US)
    {
        track_tick(l, r, dt_us);
    }
    else
    {
        /* 控制周期异常：本拍不受理发车/菜单，并由 Car_TickDt 记录故障 5。 */
        if (launch_orbit_test && launch_calib != LAUNCH_CALIB_IDLE)
            cancel_launch_calib();
        Menu_Disarm(&menu);
        Key_ClearEvents();
    }
    Car_TickDt(&car, l, r, dt_us);
    Motor_Apply(0, car.output[0]);
    Motor_Apply(1, car.output[1]);

    finish_tick(HAL_GetTick());

    /* 仅二进制模式发送 A5/A6/A7/A8/A9，避免手机文本模式下串口混入二进制乱码。 */
    if (car.bt_telem_mode == BT_TELEM_BINARY)
    {
        /* 发车状态帧（A9）：给网页显示与菜单一致的条件/握手/确认数。 */
        launch_status_tick(HAL_GetTick());

        if (car.param_read_next < car.param_read_end)
        {
            /* 参数回送（AB）独占遥测：A5/A6/A7/A8/AA 暂停，每 2 拍回送 1 个
             * （7 B × 50 Hz ≈ 350 B/s），9600 蓝牙也能可靠完成全量同步；
             * 82 个参数约 0.8 s。 */
            telemetry_fast = telemetry_slow = telemetry_diag = telemetry_pwm = telemetry_yaw = 0U;
            if (++telemetry_param >= 2U)
            {
                CarParams snap;
                telemetry_param = 0U;
                Menu_FillParams(&menu, &car, &snap);
                telemetry_param_frame(car.param_read_next,
                                      CarParams_ReadIndex(&snap, car.param_read_next));
                car.param_read_next++;
            }
        }
        else if (car.yaw_tune_stream)
        {
            /* 偏航率调参模式：A8 独占遥测（9 B × 66.7 Hz ≈ 600 B/s）。
             * A5/A6/A7 暂停，保证 9600 蓝牙也有足够带宽。 */
            telemetry_fast = telemetry_slow = telemetry_diag = telemetry_pwm = 0U;
            if (++telemetry_yaw >= TELEMETRY_YAW_TICKS)
            {
                telemetry_yaw = 0U;
                telemetry_yaw_frame();
            }
        }
        else
        {
            telemetry_yaw = 0U;

            /* 打包二进制遥测：快帧 100 Hz、慢帧 20 Hz。 */
            if (++telemetry_fast >= BOARD_TELEMETRY_FAST_TICKS)
            {
                telemetry_fast = 0;
                telemetry_fast_frame(&car);
            }

            if (++telemetry_slow >= BOARD_TELEMETRY_SLOW_TICKS)
            {
                telemetry_slow = 0;
                telemetry_slow_frame(&car);
            }

            /* 曲率滤波/偏航率环诊断帧，2 Hz。 */
            if (++telemetry_diag >= TELEMETRY_DIAG_TICKS)
            {
                telemetry_diag = 0;
                telemetry_diag_frame();
            }

            /* PWM 分解帧（AA），20 Hz，与 A6 同频率。 */
            if (++telemetry_pwm >= TELEMETRY_PWM_TICKS)
            {
                telemetry_pwm = 0;
                telemetry_pwm_frame();
            }
        }
    }
    else
    {
        telemetry_fast = telemetry_slow = telemetry_diag = telemetry_yaw = telemetry_pwm = telemetry_param = 0U;
    }

    /* 蓝牙参数写入（CMD 11）：从中断上下文拿到 pending，在此处执行实际写入。 */
    if (car.param_write_pending)
    {
        CarParams snap;
        Menu_FillParams(&menu, &car, &snap);
        if (CarParams_WriteIndex(&snap, car.param_write_index, car.param_write_value))
        {
            Menu_LoadParams(&menu, &snap);
            /* 速度 PID 和偏航率增益支持热更新到 Car_Core。 */
            if (car.param_write_index >= 11U && car.param_write_index <= 22U)
            {
                unsigned slot = (car.param_write_index - 11U) / 3U;
                if (slot == 0U)
                    Car_ApplySpeedPidLive(&car, snap.speed_pid[0][0],
                                          snap.speed_pid[0][1], snap.speed_pid[0][2]);
            }
            else if (car.param_write_index >= 23U && car.param_write_index <= 25U)
            {
                /* 只同步一圈偏航率到 Car_Core；二圈增益已写入 MenuState，
                 * 由 sync_track_all_slots() 在下次发车/台架启动时应用，
                 * 不能覆盖 car.yaw_*（一圈在线增益会读这里）。 */
                Car_SetYaw(&car, snap.yaw_enable, snap.yaw_kp, snap.yaw_ki);
            }
        }
        else
        {
            car.result = 2U;
        }
        car.param_write_pending = 0U;
    }

    /* 蓝牙 Flash 保存（CMD 13）：仅 STOP 状态已在协议层校验。
     * Flash 擦写会阻塞数十毫秒，禁止在 5 ms 控制中断里执行；这里只挂起请求，
     * 由主循环 poll_params() 在停车且双轮静止时完成真正的写入。 */
    if (car.param_save_pending)
    {
        params_pending = 1U;
        menu_refresh = 1U;
        car.param_save_pending = 0U;
    }

#if BOARD_VISION_ENABLE
    /* F407 -> Pi 状态帧：与本拍 Track_Step 使用同一采样时刻与传感器快照。 */
    vision_status_tick(s_pit_motion.valid ? s_pit_motion.now_ms : HAL_GetTick());
#endif
}

#if BOARD_VISION_ENABLE
uint32_t Car_GetStatusBusyDrops(void)
{
    return status_busy_drops;
}

uint32_t Car_GetPitMaxPeriodUs(void)
{
    return pit_dt_us_max;
}
#endif

/*
 * 函数名称：Car_HoldMotorsOff
 * 函数功能：上电最早期把两路 EN 拉低。
 * 参数说明：无。
 * 返回参数：无。
 * 备注信息：保留该名字供 HAL main() 调用，实际动作在驱动层。
 */
void Car_HoldMotorsOff(void)
{
    Motor_HoldOff();
}

/*
 * 函数名称：Car_GetVisionObservation
 * 函数功能：临界区内复制道路观测快照。
 * 参数说明：out —— 接收副本的对象。
 * 返回参数：1 成功；0 无数据/过期/参数无效。
 */
uint8_t Car_GetVisionObservation(CarVisionObservation *out)
{
    uint32_t saved = __get_PRIMASK();
    uint8_t result;

    __disable_irq();
    result = CarVision_GetObservation(&vision, HAL_GetTick(), out);
    __set_PRIMASK(saved);
    return result;
}

/*
 * 函数名称：Car_GetVisionTile
 * 函数功能：临界区内复制指定索引的数独子块。
 * 参数说明：index —— 0..3；out —— 接收副本的对象。
 * 返回参数：1 成功；0 参数无效或数据不可用。
 */
uint8_t Car_GetVisionTile(uint8_t index, CarVisionTile *out)
{
    uint32_t saved = __get_PRIMASK();
    uint8_t result;

    __disable_irq();
    result = CarVision_GetTile(&vision, index, HAL_GetTick(), out);
    __set_PRIMASK(saved);
    return result;
}

/*
 * 函数名称：Car_Main
 * 函数功能：初始化全部外设和共享对象后进入主循环。
 * 参数说明：无。
 * 返回参数：正常不会返回。
 * 备注信息：初始化顺序有依赖：
 *   1. 先建控制对象与参数；
 *   2. 先拉高 Flash 片选，再复用 PA5/PA6/PA7；
 *   3. 方向、PWM、编码器、串口按依赖顺序初始化；
 *   4. 建立编码器基准与控制时基；
 *   5. 最后启动 PIT，避免中断访问未初始化对象。
 */
void Car_Main(void)
{
    int loaded;

#if BOARD_LED_TEST
    /*
     * 最小自检：不依赖 SysTick/HAL/中断，只用忙等翻转 PA8。
     * 独立上电后 LED2 闪烁 = MCU 在执行本固件；不闪 = 启动/烧录问题。
     */
    {
        volatile uint32_t d;

        NEUQ_GPIO_init(PA8, GPIO_Mode_Output_PushPull, GPIO_High);
        for (;;)
        {
            NEUQ_GPIO_write(PA8, GPIO_Low);
            for (d = 0U; d < 2000000U; d++) { }
            NEUQ_GPIO_write(PA8, GPIO_High);
            for (d = 0U; d < 2000000U; d++) { }
        }
    }
#endif

    /* 独立上电也要在首个外设延时之前使能 DWT。 */
    NEUQ_Delay_init();
    /* 蓝牙独占 USART1，在初始化 LCD/I²C 之前关闭 printf 输出。 */
    NEUQ_Debug_set_output_enabled(0);

    Car_Init(&car);                                  /* 控制对象复位到 STOP */
    Menu_Init(&menu);                                /* 链表式菜单复位到组页 */
    loaded = CarParams_Load(&CarParams_FlashIO, &saved_params);
    params_saved = (uint8_t)(loaded == 1 && CarParams_Apply(&car, &saved_params));
    /* v1/v2/v3 记录加载时 saved_params.curve/nav 与开关已被解码器填成默认值。 */
    if (params_saved)
    {
        Menu_LoadParams(&menu, &saved_params);
    }
    menu.params_status = params_saved ? PARAMS_LOADED :
                         (loaded == 0 ? PARAMS_DEFAULTS : PARAMS_ERROR);
    CarVision_Init(&vision);
    Key_Init();
    Uart_Init();
    Uart_Gate(0);

    /* 先取消板载 Flash 片选，再把共用的 PA5/PA6/PA7 用于方向和编码器。 */
    NEUQ_GPIO_init(BOARD_FLASH_CS, GPIO_Mode_Output_PushPull, GPIO_High);

    Motor_Init();                                    /* 方向脚 + PWM 通道 */
    Encoder_Init();                                  /* 编码器 + 输入滤波 + 基准 */

    /* 再次确认 W25Q 片选为高：只要 CS 为高，Flash 不会驱动 MISO。 */
    NEUQ_GPIO_write(BOARD_FLASH_CS, GPIO_High);

#if BOARD_VISION_ENABLE
    NEUQ_Uart_init((UART_DEV_ENUM)BOARD_UART_VIS_INDEX, BOARD_UART_VIS_BAUD);
    /* UART4 必须能抢占 5 ms 控制中断：115200 下一个字节约 86.8 us，
     * 控制中断执行期间若阻塞 UART4，单字节接收寄存器会 ORE 溢出。 */
    NEUQ_Uart_Enable_RX_Interrupt((UART_DEV_ENUM)BOARD_UART_VIS_INDEX, 0);
#endif

    NEUQ_GPIO_init(BOARD_HEARTBEAT_LED_PIN, GPIO_Mode_Output_PushPull, GPIO_Low);
    NEUQ_GPIO_init(BOARD_KEY_LED_PIN, GPIO_Mode_Output_PushPull, GPIO_Low);

    Lcd_Init();
    Gyro_Init();
    Battery_Init();

    /* 慢速初始化做完，才开始接收蓝牙命令。 */
    NEUQ_Uart_init((UART_DEV_ENUM)BOARD_UART_BT_INDEX, BOARD_UART_BT_BAUD);
    Vofa_Init((uint8_t)BOARD_UART_BT_INDEX);
    NEUQ_Uart_Enable_RX_Interrupt((UART_DEV_ENUM)BOARD_UART_BT_INDEX, 3);

    /* 时基初始化失败时 dt 保持 0，Car_TickDt 会判时序故障。 */
    Clock_Init();

    NEUQ_PIT_init_ms(PIT_CH1, BOARD_PERIOD_MS);
#if BOARD_VISION_ENABLE
    /* 库把 TIM6 设为优先级 0；这里降到 1，让 UART4 视觉接收（0）能抢占，
     * 避免控制中断执行期间漏收视觉字节。蓝牙仍是 3，不抢占控制中断。 */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
#endif
    iwdg_start();                                    /* 初始化完成后再启动 4 s 看门狗 */

    /* 控制和按键由 PIT 驱动，慢速外设分次在主循环推进。
     * 跑车期间跳过 Lcd_Poll 2 秒整屏重画，并在 poll_menu 前后均补采 Gyro_Poll，
     * 杜绝阻塞 SPI 刷屏卡顿 200 Hz 陀螺采样引发的角速度内环相位滞后与左右剧烈抖动。 */
    for (;;)
    {
        poll_params();
        poll_launch_calib();
        poll_bt_text();
        Vofa_Poll();
        Gyro_Poll(chassis_still);
        Battery_Poll(HAL_GetTick());
        if (car.state != CAR_RUN)
        {
            Lcd_Poll(HAL_GetTick());                 /* 仅停车/故障态执行周期整屏自愈重画 */
        }
        poll_menu();                                 /* 每轮最多画 1 行，跑车期自动限频 400 ms */
        Gyro_Poll(chassis_still);
        iwdg_feed();                                 /* 只有主循环完整走完一轮才喂狗 */
    }
}
