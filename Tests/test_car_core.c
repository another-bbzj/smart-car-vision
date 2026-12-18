#include "Task_Fsm.h"
#include "Proto_Bluetooth.h"
#include "Board_Config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void command(Car_Core *c, unsigned char cmd, const unsigned char *data, unsigned char len)
{
    unsigned char frame[16], i, crc=0;
    frame[0]=0xc3; frame[1]=0x3c; frame[2]=cmd; frame[3]=len;
    if(len) memcpy(frame+4,data,len);
    for(i=2;i<4+len;i++) crc=Car_Crc8(crc,frame[i]);
    frame[4+len]=crc;
    for(i=0;i<5+len;i++) Car_FeedByte(c,frame[i]);
}
static void wheels(Car_Core *c, int l, int r)
{
    unsigned char p[4]={(unsigned char)(l>>8),(unsigned char)l,(unsigned char)(r>>8),(unsigned char)r};
    command(c,3,p,4);
}
static void openloop(Car_Core *c, unsigned wheel, int pwm)
{
    unsigned char p[3]={(unsigned char)wheel,(unsigned char)(pwm>>8),(unsigned char)pwm};
    command(c,6,p,3);
}
static void ticks(Car_Core *c, int n, int l, int r)
{ int i; for(i=0;i<n;i++) Car_Tick(c,l,r); }
static void feed_text(Car_Core *c, const char *s)
{
    while(*s) Car_FeedByte(c, (unsigned char)*s++);
}

/* 手机 ASCII 文本指令与自动行驶期急停回归测试。 */
static void test_phone_bluetooth_stop_and_text(void)
{
    Car_Core c;
    const float ref[2] = {200.0f, 200.0f};
    unsigned i;

    Car_Init(&c);
#if BOARD_BT_DEFAULT_TEXT
    assert(c.bt_telem_mode == BT_TELEM_TEXT);
#else
    assert(c.bt_telem_mode == BT_TELEM_BINARY);
#endif

    /* 自动行驶中收到无换行的 "STOP"：立即停车、清运动模式并请求菜单撤防。 */
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 220.0f, 300.0f, ref);
    Car_Tick(&c, 8, 8);
    assert(c.state == CAR_RUN && c.motion == CAR_MOTION_RACE);
    feed_text(&c, "STOP");
    assert(c.state == CAR_STOP && c.motion == CAR_MOTION_IDLE);
    assert(c.output[0] == 0.0f && c.output[1] == 0.0f);
    assert(c.bt_stop_req == 1U && (c.bt_text_event & BT_EVT_STOP));
    assert(c.bt_telem_mode == BT_TELEM_TEXT);

    /* 小写 "stop\r\n"、"s\n"、"0\r\n" 均可在 CAR_MOTION_RACE 下停车。 */
    c.bt_stop_req = 0U; c.bt_text_event = 0U;
    assert(Car_StartRace(&c));
    feed_text(&c, "stop\r\n");
    assert(c.state == CAR_STOP && c.motion == CAR_MOTION_IDLE && c.bt_stop_req == 1U);

    c.bt_stop_req = 0U; c.bt_text_event = 0U;
    assert(Car_StartRace(&c));
    feed_text(&c, "s\n");
    assert(c.state == CAR_STOP && c.motion == CAR_MOTION_IDLE && c.bt_stop_req == 1U);

    c.bt_stop_req = 0U; c.bt_text_event = 0U;
    assert(Car_StartRace(&c));
    feed_text(&c, "0\r\n");
    assert(c.state == CAR_STOP && c.motion == CAR_MOTION_IDLE && c.bt_stop_req == 1U);

    /* 二进制 BT_CMD_STOP 在 CAR_MOTION_RACE 下允许急停，且切回 PC 二进制遥测；HEARTBEAT/WHEELS 仍拒绝。 */
    c.bt_stop_req = 0U; c.bt_text_event = 0U;
    assert(Car_StartRace(&c));
    command(&c, BT_CMD_HEARTBEAT, 0, 0);
    assert(c.result == 1U && c.state == CAR_RUN && c.motion == CAR_MOTION_RACE);
    wheels(&c, 80, 80);
    assert(c.result == 1U && c.state == CAR_RUN && c.motion == CAR_MOTION_RACE);
    command(&c, BT_CMD_STOP, 0, 0);
    assert(c.result == 0U && c.state == CAR_STOP && c.motion == CAR_MOTION_IDLE);
    assert(c.bt_stop_req == 1U && c.bt_telem_mode == BT_TELEM_BINARY);

    /* STAT / ? / OFF / ON / BIN / HELP 文本控制开关与应答事件。 */
    c.bt_text_event = 0U;
    feed_text(&c, "STAT\r\n");
    assert(c.bt_telem_mode == BT_TELEM_TEXT && (c.bt_text_event & BT_EVT_STATUS));
    c.bt_text_event = 0U;
    feed_text(&c, "?\n");
    assert(c.bt_text_event & BT_EVT_STATUS);
    c.bt_text_event = 0U;
    feed_text(&c, "OFF\r\n");
    assert(c.bt_telem_mode == BT_TELEM_TEXT_MUTE && (c.bt_text_event & BT_EVT_TEXT_OFF));
    c.bt_text_event = 0U;
    feed_text(&c, "ON\r\n");
    assert(c.bt_telem_mode == BT_TELEM_TEXT && (c.bt_text_event & (BT_EVT_TEXT_ON | BT_EVT_STATUS)));
    c.bt_text_event = 0U;
    feed_text(&c, "BIN\r\n");
    assert(c.bt_telem_mode == BT_TELEM_BINARY && c.bt_text_event == 0U);
    feed_text(&c, "HELP\r\n");
    assert(c.bt_telem_mode == BT_TELEM_TEXT && (c.bt_text_event & BT_EVT_HELP));

    /* 手机文本启动指令：START 不等回车立即置位 bt_start_req；go/run/1 加回车同样置位；STOP 立即清除。 */
    Car_Init(&c);
    c.bt_telem_mode = BT_TELEM_BINARY;
    feed_text(&c, "START");
    assert(c.bt_start_req == 1U && c.bt_telem_mode == BT_TELEM_TEXT && c.state == CAR_STOP);
    c.bt_start_req = 0U;
    feed_text(&c, "\r\n");
    assert(c.bt_start_req == 0U);
    feed_text(&c, "start\r\n");
    assert(c.bt_start_req == 1U);
    c.bt_start_req = 0U;
    feed_text(&c, "go\n");
    assert(c.bt_start_req == 1U);
    c.bt_start_req = 0U;
    feed_text(&c, "run\r\n");
    assert(c.bt_start_req == 1U);
    c.bt_start_req = 0U;
    feed_text(&c, "1\r\n");
    assert(c.bt_start_req == 1U);
    feed_text(&c, "STOP");
    assert(c.bt_start_req == 0U && c.bt_stop_req == 1U);

    /* 二进制负载恰好包含 ASCII 'S','T','O','P' (0x53 0x54 0x4F 0x50) 时，绝不能触发文本停车。 */
    Car_Init(&c);
    command(&c, BT_CMD_ARM, 0, 0);
    {
        unsigned char stop_bytes[4] = {'S', 'T', 'O', 'P'};
        command(&c, BT_CMD_WHEELS, stop_bytes, 4);
    }
    assert(c.result == 0U && c.state == CAR_RUN && c.bt_stop_req == 0U);
    assert(c.target[0] == BOARD_RPM_LIMIT && c.target[1] == BOARD_RPM_LIMIT);

    /* 半截 ASCII 命令 "ST" 超时清除后，后续 "OP\r\n" 不得拼成 "STOP"。 */
    Car_Init(&c);
    assert(Car_StartRace(&c));
    feed_text(&c, "ST");
    for (i = 0U; i < (BT_TEXT_TIMEOUT_MS / BOARD_PERIOD_MS) + 2U; ++i)
    {
        Car_RaceDirect(&c, 200.0f, 0.0f, ref);
        Car_Tick(&c, 8, 8);
    }
    feed_text(&c, "OP\r\n");
    assert(c.state == CAR_RUN && c.motion == CAR_MOTION_RACE && c.bt_stop_req == 0U);
}

/* 命令 10：网页自动发车预备；手动 ARM/WHEELS/STOP 都应取消。 */
static void test_auto_launch_command(void)
{
    Car_Core c;
    unsigned char p[1] = {1};

    Car_Init(&c);
    command(&c, 10, p, 1);
    assert(c.result == 0 && c.web_auto_launch == 1);
    command(&c, 1, 0, 0);                        /* 手动 ARM 优先 */
    assert(c.state == CAR_RUN && c.web_auto_launch == 0);

    command(&c, 2, 0, 0);
    command(&c, 10, p, 1);
    assert(c.web_auto_launch == 1);
    command(&c, 1, 0, 0);
    command(&c, 10, p, 1);                       /* 非 STOP 拒绝 */
    assert(c.result == 1);

    command(&c, 2, 0, 0);
    p[0] = 2;
    command(&c, 10, p, 1);                       /* 非法参数 */
    assert(c.result == 2 && !c.web_auto_launch);

    p[0] = 1;
    command(&c, 10, p, 1);
    assert(c.web_auto_launch == 1);
    command(&c, 2, 0, 0);                        /* STOP 取消 */
    assert(c.web_auto_launch == 0);
}

/* 命令 9：比赛期间唯一允许的命令，只改偏航率增益/数据流，不写轮速目标。 */
static void test_yaw_command(void)
{
    Car_Core c;
    unsigned char p[7] = {0, 1, 0, 70, 0, 220, 0}; /* Kp=0.70, Ki=2.20 */
    Car_Init(&c);
    command(&c, 9, p, 7);
    assert(c.result == 0 && c.yaw_configured && c.yaw_enable);
    assert(fabsf(c.yaw_kp - 0.70f) < 1e-4f && fabsf(c.yaw_ki - 2.20f) < 1e-4f);

    /* 长度必须为 7。 */
    command(&c, 9, p, 6);
    assert(c.result == 3);

    /* RACE 期间命令 9 仍可执行，其他命令继续拒绝。 */
    c.motion = CAR_MOTION_RACE;
    c.state = CAR_RUN;
    p[1] = 0;
    command(&c, 9, p, 7);
    assert(c.result == 0 && !c.yaw_enable);
    command(&c, 5, 0, 0);
    assert(c.result == 1);

    /* 大 Kp 不再受 20.00 上限限制：80.00 应被接受并生效；Ki 超 500 仍拒绝。 */
    c.motion = CAR_MOTION_IDLE;
    p[0] = 0; p[1] = 1; p[2] = 0x1F; p[3] = 0x40; /* Kp=80.00, Ki=2.20 */
    command(&c, 9, p, 7);
    assert(c.result == 0 && fabsf(c.yaw_kp - 80.0f) < 1e-4f);
    p[4] = 0xEA; p[5] = 0x60; /* Ki=600.00 > 500 */
    command(&c, 9, p, 7);
    assert(c.result == 2 && fabsf(c.yaw_kp - 80.0f) < 1e-4f);
    /* 还原 Ki=2.20 供后续子命令测试使用。 */
    p[2] = 0; p[3] = 70; p[4] = 0; p[5] = 220;
    command(&c, 9, p, 7);
    assert(c.result == 0 && fabsf(c.yaw_kp - 0.70f) < 1e-4f);

    /* 数据流开关与 3 s 租约。 */
    p[0] = 1; p[1] = 1;
    command(&c, 9, p, 7);
    assert(c.result == 0 && c.yaw_tune_stream && c.yaw_stream_lease_ms == 3000U);
    p[1] = 0;
    command(&c, 9, p, 7);
    assert(c.result == 0 && !c.yaw_tune_stream && c.yaw_stream_lease_ms == 0U);

    /* 子命令 2：台架。非 RUN 拒绝；RUN 接受速度/曲率；RACE 不接管；关闭停车。 */
    Car_Init(&c);
    p[0] = 2; p[1] = 1; p[2] = 0; p[3] = 150; p[4] = 0xFF; p[5] = 0x06; p[6] = 0;
    command(&c, 9, p, 7);
    assert(c.result == 1);                       /* STOP 不是 RUN */
    command(&c, 1, 0, 0);                        /* ARM -> RUN */
    command(&c, 9, p, 7);
    assert(c.result == 0 && c.bench_enable);
    assert(c.bench_speed_rpm == 150U && c.bench_curvature_milli == -250);
    assert(c.bench_lease_ms == 1000U);
    c.motion = CAR_MOTION_RACE;
    p[1] = 0;
    command(&c, 9, p, 7);
    assert(c.result == 1 && c.bench_enable);     /* 比赛模式不允许台架接管 */
    c.motion = CAR_MOTION_BT;
    p[1] = 0;
    command(&c, 9, p, 7);
    assert(c.result == 0 && !c.bench_enable && c.state == CAR_STOP);
}

static void test_right_reverse_protection(void)
{
    Car_Core c;
    int i;
    Car_Init(&c);
    command(&c,1,0,0);
    wheels(&c,-120,-120);
    /* Left wheel reverses; right wheel keeps moving forward at about 218 rpm.
     * Keep the link alive and stay below the overspeed threshold so only the
     * direction protection can stop this reproduction of the reported fault. */
    for(i=0;i<600 && c.state==CAR_RUN;i++) {
        if(i%20==0) command(&c,5,0,0);
        Car_Tick(&c,-4,8);
    }
    assert(c.state==CAR_FAULT && c.fault==CAR_DIRECTION_FAULT);
    assert(c.output[0]==0 && c.output[1]==0);

    /* Correct reverse feedback must remain drivable, not trip the same guard. */
    Car_Init(&c);
    command(&c,1,0,0);
    wheels(&c,-120,-120);
    for(i=0;i<600;i++) {
        if(i%20==0) command(&c,5,0,0);
        Car_Tick(&c,-4,-4);
        assert(c.state==CAR_RUN);
    }
}
static void test_open_loop(void)
{
    Car_Core c;
    int i;

    /* 开环测试只在 RUN 接受，进入后直接覆盖 PID 输出。 */
    Car_Init(&c);
    openloop(&c, 0, 1500);
    assert(c.result == 1 && c.open_loop[0] == 0 && c.output[0] == 0);
    command(&c, 1, 0, 0);
    openloop(&c, 0, 1500);
    assert(c.result == 0 && c.open_loop[0] == 1 && c.open_loop_pwm[0] == 1500);
    Car_Tick(&c, 0, 0);
    assert(c.output[0] == 1500 && c.output[1] == 0);

    /* 轮号和幅值越界必须拒绝，且保留上一帧的有效命令。 */
    openloop(&c, 2, 1500);
    assert(c.result == 2);
    openloop(&c, 0, 3001);
    assert(c.result == 2 && c.open_loop_pwm[0] == 1500);

    /* 刷新命令会更新输出；轮速命令立即退出开环。 */
    for (i = 0; i < 20; i++) {
        if (i == 10) openloop(&c, 0, 2000);
        Car_Tick(&c, 0, 0);
    }
    assert(c.state == CAR_RUN && c.open_loop[0] == 1 && c.output[0] == 2000);
    wheels(&c, 80, 0);
    assert(c.open_loop[0] == 0);
    Car_Tick(&c, 0, 0);
    assert(c.target[0] > 0);

    /* 行驶目标未清零时，首次进入开环必须被拒绝。 */
    openloop(&c, 1, -1200);
    assert(c.result == 2 && c.open_loop[1] == 0);
    wheels(&c, 0, 0);

    /* 心跳只续租链路，不能刷新开环命令；500 ms 后开环必须自撤输出。 */
    openloop(&c, 1, -1200);
    assert(c.open_loop[1] == 1 && c.open_loop_pwm[1] == -1200);
    Car_Tick(&c, 0, 0);
    assert(c.output[1] == -1200 && c.output[0] == 0);
    for (i = 0; i < 101; i++) {
        if (i % 20 == 0) command(&c, 5, 0, 0);
        Car_Tick(&c, 0, 0);
    }
    assert(c.state == CAR_RUN && c.open_loop[1] == 0 && c.output[1] == 0);

    /* STOP 必须清除两轮的开环状态。 */
    openloop(&c, 0, 1000);
    command(&c, 2, 0, 0);
    assert(c.open_loop[0] == 0 && c.open_loop[1] == 0);

    /* 开环没有参考转速，但堵转保护仍须工作。 */
    command(&c, 1, 0, 0);
    openloop(&c, 0, 1500);
    for (i = 0; i < 320 && c.state == CAR_RUN; i++) {
        if (i % 20 == 0) openloop(&c, 0, 1500);
        Car_Tick(&c, 0, 0);
    }
    assert(c.state == CAR_FAULT && c.fault == CAR_STALL_FAULT);

    /* 开环方向反馈相反时，方向保护仍须工作。 */
    Car_Init(&c);
    command(&c, 1, 0, 0);
    openloop(&c, 0, 1500);
    for (i = 0; i < 400 && c.state == CAR_RUN; i++) {
        if (i % 20 == 0) openloop(&c, 0, 1500);
        Car_Tick(&c, -4, 0);
    }
    assert(c.state == CAR_FAULT && c.fault == CAR_DIRECTION_FAULT);
}

/* 解耦模式：平均速度环 PI + 陀螺直出差速 PWM，含转向优先防饱和与前进防内轮倒转。 */
static void test_decoupled_avg_speed_and_turn_pwm(void)
{
    Car_Core c;
    const float ref_rpm[2] = {200.0f, 400.0f};
    float avg_out, diff_out;

    Car_Init(&c);
    /* 修改左右轮速度环增益时，平均速度环 pid_avg 必须同步为均值。 */
    assert(Car_SetPid(&c, 0U, 8.0f, 0.6f, 0.0f) == 0U);
    assert(Car_SetPid(&c, 1U, 12.0f, 1.0f, 0.0f) == 0U);
    assert(fabsf(c.pid_avg.kp - 10.0f) < 1e-4f);
    assert(fabsf(c.pid_avg.ki - 0.8f) < 1e-4f);
    assert(fabsf(c.pid_avg.integral_limit - TASK_AVG_PID_INTEGRAL_LIMIT_PWM) < 0.01f);
    assert(fabsf(TASK_AVG_PID_INTEGRAL_LIMIT_PWM - 3000.0f) < 0.01f);

    /* 中速巡航 + 差速 PWM：输出严格满足 L = base - turn, R = base + turn。 */
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 300.0f, 1000.0f, ref_rpm);
    Car_Tick(&c, 11, 11); /* 两轮约 300 rpm，avg_speed 接近目标 */
    avg_out = 0.5f * (c.output[0] + c.output[1]);
    diff_out = c.output[1] - c.output[0];
    assert(avg_out > 2500.0f && avg_out < 7000.0f);
    assert(fabsf(diff_out - 2000.0f) < 1.0f);
    assert(c.output[0] >= 0.0f && c.output[1] > c.output[0]);

    /* 固定速度环输出，覆盖正、负制动基值和左右转。 */
    {
        const float bases[] = {200.0f, -2000.0f, 1300.0f, 2200.0f};
        unsigned i, side;
        for (i = 0; i < 4; ++i) for (side = 0; side < 2; ++side)
        {
            Car_Init(&c);
            assert(Car_StartRace(&c));
            Car_RaceDirect(&c, 350.0f, side ? -3000.0f : 3000.0f, ref_rpm);
            c.pid_avg.kp = c.pid_avg.ki = c.pid_avg.kd = 0.0f;
            c.pid_avg.kv = c.pid_avg.ks = 0.0f;
            c.pid_avg.integral_limit = BOARD_PWM_LIMIT;
            c.pid_avg.integral = bases[i];
            Car_Tick(&c, 13, 13);
            assert(fabsf(c.pwm_base - bases[i]) < 0.1f);
            assert(c.output[side] >= -1800.0f);
            assert(c.output[1-side] - c.output[side] >= 2300.0f);
            if (i < 2) assert(0.5f * (c.output[0] + c.output[1]) <= 1500.0f);
            if (i == 2) assert(c.output[side] == -900.0f && c.output[1-side] == 4300.0f);
            if (i == 3) assert(c.output[side] == 0.0f && c.output[1-side] == 4400.0f);
        }
    }

    /* 高速外轮触顶：外轮削掉多少 excess，内轮同步再削多少，保持完整差速
     * turn_out+turn_in=6000（pwm_base 本身仍是 PID 输出 10000 不改）。 */
    Car_Init(&c);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 800.0f, 3000.0f, ref_rpm);
    Car_Tick(&c, 0, 0); /* pwm_base 顶到 10000；外轮 raw=13000→10000 excess=3000 => 内轮=10000-3000-3000=4000 */
    assert(fabsf(c.pwm_base - BOARD_PWM_LIMIT) < 1.0f);
    assert(fabsf(c.output[1] - BOARD_PWM_LIMIT) < 1.0f);
    assert(fabsf(c.output[0] - 4000.0f) < 1.0f);
    assert(fabsf((c.output[1] - c.output[0]) - 6000.0f) < 1.0f);
    assert(c.output[0] >= 0.0f);

    /* 非对称差速 0.70/1.30：外轮削顶后内轮同步扣 excess，差速仍为 (0.7+1.3)*2000=4000。 */
    Car_Init(&c);
    Car_SetDiffGains(&c, 0.70f, 1.30f);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 800.0f, 2000.0f, ref_rpm);
    Car_Tick(&c, 0, 0);
    /* raw out=10000+1400=11400 => excess=1400；raw in=10000-2600=7400 => in=6000 */
    assert(fabsf(c.output[1] - BOARD_PWM_LIMIT) < 1.0f);
    assert(fabsf(c.output[0] - 6000.0f) < 1.0f);
    assert(fabsf((c.output[1] - c.output[0]) - 4000.0f) < 1.0f);

    /* 内轮同步扣到 0 后钳住：差速到物理上限 10000，外轮不超 10000、内轮不反转。 */
    Car_Init(&c);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 800.0f, 8000.0f, ref_rpm);
    Car_Tick(&c, 0, 0);
    assert(fabsf(c.output[1] - BOARD_PWM_LIMIT) < 1.0f);
    assert(fabsf(c.output[0]) < 1e-4f);

    /* 低速轻度越零死区（<= 300 PWM）：内轮钳到 0，防止方向脚高频翻转抖动。 */
    Car_Init(&c);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 50.0f, 1250.0f, ref_rpm);
    Car_Tick(&c, 2, 2);
    assert(fabsf(c.output[0]) < 1e-4f && c.output[1] > 1500.0f);

    /* 死区边界连续性：越过 pwm_base + TASK_INNER_REV_DEADBAND_PWM 时内轮从 0 连续起步，无 300 PWM 阶跃。 */
    {
        float base_est = c.pwm_base;
        float below_out, above_out;
        Car_Init(&c);
        assert(Car_StartRace(&c));
        Car_RaceDirect(&c, 50.0f, base_est + TASK_INNER_REV_DEADBAND_PWM - 5.0f, ref_rpm);
        Car_Tick(&c, 2, 2);
        below_out = c.output[0];

        Car_Init(&c);
        assert(Car_StartRace(&c));
        Car_RaceDirect(&c, 50.0f, base_est + TASK_INNER_REV_DEADBAND_PWM + 5.0f, ref_rpm);
        Car_Tick(&c, 2, 2);
        above_out = c.output[0];
        assert(fabsf(below_out) < 1e-4f);
        assert(above_out <= 0.0f && fabsf(above_out - below_out) < 10.0f);
    }

    /* 低速急弯大差速：越零超过死区后允许内轮主动反刹（受 TASK_INNER_REV_MAX_PWM 约束）。 */
    Car_Init(&c);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 50.0f, 4000.0f, ref_rpm);
    Car_Tick(&c, 2, 2);
    assert(c.output[0] < -500.0f && c.output[0] >= -TASK_INNER_REV_MAX_PWM - 1.0f && c.output[1] > 3000.0f);

    /* 零目标零差速：立即归零并复位 pid_avg。 */
    Car_RaceDirect(&c, 0.0f, 0.0f, ref_rpm);
    Car_Tick(&c, 0, 0);
    assert(c.output[0] == 0.0f && c.output[1] == 0.0f && c.pid_avg.integral == 0.0f);

    /* 不对称差速系数（外轮 0.50、内轮 1.50）：左/右转总差速保持 2000，外轮少加内轮多减以抑高速摆尾。 */
    Car_Init(&c);
    Car_SetDiffGains(&c, 0.50f, 1.50f);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 400.0f, 1000.0f, ref_rpm); /* 左转：L=base-1500, R=base+500 */
    Car_Tick(&c, 15, 15);
    assert(fabsf((c.output[1] - c.output[0]) - 2000.0f) < 1.0f);
    {
        float base_left = c.output[1] - 500.0f;
        assert(fabsf(c.output[0] - (base_left - 1500.0f)) < 1.0f);
    }
    Car_Init(&c);
    Car_SetDiffGains(&c, 0.50f, 1.50f);
    assert(Car_StartRace(&c));
    Car_RaceDirect(&c, 400.0f, -1000.0f, ref_rpm); /* 右转：L=base+500, R=base-1500 */
    Car_Tick(&c, 15, 15);
    assert(fabsf((c.output[0] - c.output[1]) - 2000.0f) < 1.0f);
    Car_SetDiffGains(&c, 0.0f, 0.0f); /* 不可同为 0：安全回退 1.0 / 1.0 */
    assert(fabsf(c.diff_out_gain - 1.0f) < 1e-4f && fabsf(c.diff_in_gain - 1.0f) < 1e-4f);

    /* 平均速度环积分固定限幅 ±3000 PWM（30% 满量程）：即使速度误差长期存在也只积到 3000。 */
    Car_Init(&c);
    assert(Car_SetPid(&c, 0U, 0.0f, 1.0f, 0.0f) == 0U);
    assert(Car_SetPid(&c, 1U, 0.0f, 1.0f, 0.0f) == 0U); /* 隔离前馈和比例，只看积分 */
    assert(Car_StartRace(&c));
    c.pid_avg.kv = c.pid_avg.ks = c.pid_avg.ka = 0.0f;
    for (unsigned i = 0; i < 10U; ++i) {
        Car_RaceDirect(&c, 800.0f, 0.0f, ref_rpm);
        Car_Tick(&c, 0, 0);
    }
    assert(fabsf(c.pid_avg.integral - TASK_AVG_PID_INTEGRAL_LIMIT_PWM) < 0.1f);
    assert(fabsf(c.pid_avg.integral - 3000.0f) < 0.1f);

    /* 大 turn 时按有效 base 预算动态收紧正积分：k_out=1 turn=8000 => base_budget=2000，
     * 积分止步于 2000 而不是 3000；turn 归零后预算恢复，积分才继续到 3000。 */
    Car_Init(&c);
    assert(Car_SetPid(&c, 0U, 0.0f, 1.0f, 0.0f) == 0U);
    assert(Car_SetPid(&c, 1U, 0.0f, 1.0f, 0.0f) == 0U);
    assert(Car_StartRace(&c));
    c.pid_avg.kv = c.pid_avg.ks = c.pid_avg.ka = 0.0f;
    for (unsigned i = 0; i < 8U; ++i) {
        Car_RaceDirect(&c, 800.0f, 8000.0f, ref_rpm);
        Car_Tick(&c, 0, 0);
    }
    assert(fabsf(c.pid_avg.integral - 2000.0f) < 0.1f);
    for (unsigned i = 0; i < 6U; ++i) {
        Car_RaceDirect(&c, 800.0f, 0.0f, ref_rpm);
        Car_Tick(&c, 0, 0);
    }
    assert(fabsf(c.pid_avg.integral - 3000.0f) < 0.1f);

    /* 直道小差速（|turn|<=1500）下即使 k_in>k_out 也绝不泄放速度环积分；大急弯才按超额差速平滑泄放。 */
    Car_Init(&c);
    assert(Car_SetPid(&c, 0U, 10.0f, 0.0f, 0.0f) == 0U);
    assert(Car_SetPid(&c, 1U, 10.0f, 0.0f, 0.0f) == 0U); /* Ki=0 隔离泄放项本身 */
    Car_SetDiffGains(&c, 0.50f, 1.50f);
    assert(Car_StartRace(&c));
    c.pid_avg.integral = 1000.0f;
    Car_RaceDirect(&c, 300.0f, 800.0f, ref_rpm);
    Car_Tick(&c, 11, 11);
    assert(fabsf(c.pid_avg.integral - 1000.0f) < 1e-4f);
    Car_RaceDirect(&c, 300.0f, 2500.0f, ref_rpm); /* 超额 1000 PWM -> 泄放 0.5*1000*1.0*(5/120)=20.833 */
    Car_Tick(&c, 11, 11);
    assert(fabsf(c.pid_avg.integral - (1000.0f - 500.0f * (0.005f / 0.120f))) < 1e-2f);

    /* 带载积分保护 + 目标加速度前馈 + 欠速弹射补偿：
     *   1) 直道已建立 1600 PWM 带载/压降补偿积分后进入 800 rpm 高速弯（实测 736 rpm 欠速带载，turn=2500），
     *      旧逻辑会因 ff≈9000 PWM 在入弯第 1 拍把积分强行清 0，新逻辑保底保留 1600..1800 PWM 带载积分；
     *      一旦实测达标/微超速（>=800 rpm）立即按预算压回防出弯窜车；
     *   2) 目标转速从 450 -> 490 rpm 爬升时，加速度前馈与欠速弹射显著推高 pwm_base 加速响应。 */
    Car_Init(&c);
    assert(Car_StartRace(&c));
    c.pid_avg.integral = 1600.0f;
    for (unsigned i = 0U; i < 12U; ++i) {
        Car_RaceDirect(&c, 800.0f, 2500.0f, ref_rpm);
        Car_Tick(&c, 27, 27); /* 27 counts / 5ms ≈ 736.4 rpm，处于高速弯欠速带载态 */
    }
    assert(c.pid_avg.integral >= 1550.0f && c.pid_avg.integral <= TASK_AVG_PID_LOAD_RESERVE_PWM + 1.0f);
    for (unsigned i = 0U; i < 15U; ++i) {
        Car_RaceDirect(&c, 800.0f, 2500.0f, ref_rpm);
        Car_Tick(&c, 30, 30); /* 30 counts / 5ms ≈ 818.2 rpm，已达标/微超速 -> 立即压回防窜车 */
    }
    assert(c.pid_avg.integral < 50.0f);

    {
        Car_Core c_ramp, c_flat;
        Car_Init(&c_ramp);
        Car_Init(&c_flat);
        assert(Car_StartRace(&c_ramp) && Car_StartRace(&c_flat));
        for (unsigned i = 0U; i < 10U; ++i) {
            Car_RaceDirect(&c_ramp, 450.0f, 0.0f, ref_rpm);
            Car_Tick(&c_ramp, 16, 16); /* ~436 rpm */
            Car_RaceDirect(&c_flat, 450.0f, 0.0f, ref_rpm);
            Car_Tick(&c_flat, 16, 16);
        }
        Car_RaceDirect(&c_ramp, 490.0f, 0.0f, ref_rpm); /* +40 rpm / 5ms 加速斜坡触发 Ka 前馈 */
        Car_Tick(&c_ramp, 16, 16);
        Car_RaceDirect(&c_flat, 450.0f, 0.0f, ref_rpm);
        Car_Tick(&c_flat, 16, 16);
        assert(c_ramp.pwm_base > c_flat.pwm_base + 500.0f);
    }
}

int main(void)
{
    Car_Core c;
    test_right_reverse_protection();
    test_open_loop();
    test_auto_launch_command();
    test_yaw_command();
    test_decoupled_avg_speed_and_turn_pwm();
    test_phone_bluetooth_stop_and_text();
    { const unsigned char *p=(const unsigned char *)"123456789"; unsigned char crc=0;
      while(*p) { crc=Car_Crc8(crc,*p++); }
      assert(crc==0xf4); }
    Car_Init(&c);
    assert(c.state==CAR_STOP && c.output[0]==0);
    wheels(&c,80,80); assert(c.target[0]==0 && c.result==1);
    command(&c,1,0,0); wheels(&c,1200,-1200);
    assert(c.target[0]==BOARD_RPM_LIMIT && c.target[1]==-BOARD_RPM_LIMIT);
    /* 参考规划器已删除：reference 在同一拍直接等于 target，不再有渐升过程。 */
    Car_Tick(&c,0,0); assert(c.reference[0]==c.target[0] && c.reference[1]==c.target[1]);
    ticks(&c,99,0,0); assert(c.state==CAR_FAULT && c.fault==CAR_LINK_FAULT);
    assert(c.output[0]==0 && c.output[1]==0);
    command(&c,5,0,0); command(&c,1,0,0); assert(c.state==CAR_FAULT);
    command(&c,2,0,0); command(&c,1,0,0);
    assert(c.state==CAR_RUN && c.target[0]==0 && c.target[1]==0);
    wheels(&c,80,80); ticks(&c,10,0,0);
    wheels(&c,0,0); assert(c.output[0]==0 && c.reference[0]==0 && c.output[1]==0);
    wheels(&c,80,80); ticks(&c,10,0,0);
    { unsigned char bad[]={0xc3,0x3c,2,0,0xff}; unsigned i;
      for(i=0;i<sizeof(bad);i++) Car_FeedByte(&c,bad[i]); }
    assert(c.state==CAR_RUN);
    /* A truncated header immediately before STOP must not swallow STOP. */
    Car_FeedByte(&c,0xc3); Car_FeedByte(&c,0x3c);
    command(&c,2,0,0); assert(c.state==CAR_STOP && c.output[0]==0 && c.output[1]==0);
    command(&c,2,0,0); assert(c.output[0]==0 && c.target[0]==0);
    { unsigned char pid[]={0,0,200,0,12,0,0};
      command(&c,4,pid,7); assert(c.pid_speed[0].kp==2);
      command(&c,1,0,0); pid[2]=250; command(&c,4,pid,7); assert(c.pid_speed[0].kp==2 && c.result==1); }
    /* A truncated frame must expire, allowing the next complete STOP. */
    Car_FeedByte(&c,0xc3); Car_FeedByte(&c,0x3c); Car_FeedByte(&c,4);
    ticks(&c,21,0,0); command(&c,2,0,0); assert(c.state==CAR_STOP);
    /* Heartbeats keep the link alive but cannot hide a disconnected encoder. */
    command(&c,1,0,0); wheels(&c,180,180);
    { int i; for(i=0;i<1400 && c.state==CAR_RUN;i++) { if(i%20==0) command(&c,5,0,0); Car_Tick(&c,0,0); } }
    assert(c.state==CAR_FAULT && c.fault==CAR_STALL_FAULT);
    command(&c,2,0,0); command(&c,1,0,0); wheels(&c,180,180);
    { int i; for(i=0;i<500 && c.state==CAR_RUN;i++) { if(i%20==0) command(&c,5,0,0); Car_Tick(&c,-8,-8); } }
    assert(c.state==CAR_FAULT && c.fault==CAR_DIRECTION_FAULT);
    /* Persistent reverse motion must fault even before PWM saturates. */
    Car_Init(&c);
    assert(Car_SetPid(&c, 1, 0.1f, 0.0f, 0.0f) == 0);
    command(&c,1,0,0); wheels(&c,180,180);
    { int i; for(i=0;i<300 && c.state==CAR_RUN;i++) {
        if(i%20==0) command(&c,5,0,0);
        Car_Tick(&c,7,-8);
    } }
    assert(c.state==CAR_FAULT && c.fault==CAR_DIRECTION_FAULT);
    assert(c.output[0]==0 && c.output[1]==0);
    /* Corrupted heartbeats must not keep a moving vehicle enabled. */
    command(&c,2,0,0); command(&c,1,0,0); wheels(&c,80,80);
    { int i; for(i=0;i<100;i++) {
        Car_FeedByte(&c,0xc3); Car_FeedByte(&c,0x3c);
        Car_FeedByte(&c,5); Car_FeedByte(&c,0); Car_FeedByte(&c,0xff);
        Car_Tick(&c,0,0);
    } }
    assert(c.state==CAR_FAULT && c.fault==CAR_LINK_FAULT);
    command(&c,2,0,0); command(&c,1,0,0); wheels(&c,80,80);
    Car_TickDt(&c,0,0,20000);
    assert(c.state==CAR_FAULT && c.fault==CAR_TIMING_FAULT && c.output[0]==0);
    assert(c.timing_fault_us==20000U);
    command(&c,2,0,0); command(&c,1,0,0); wheels(&c,80,80);
    { int i; for(i=0;i<50;i++)Car_TickDt(&c,0,0,10000); }
    assert(c.state==CAR_FAULT && c.fault==CAR_LINK_FAULT);
    Car_Init(&c);
    { int i; for(i=0;i<100;i++)Car_TickDt(&c,2,2,10000); }
    assert(c.speed[0]>27.2f && c.speed[0]<27.4f); /* Two counts /10ms, not /5ms. */
    /* Sliding speed window: one isolated burst of N counts is 218 rpm in a
     * single tick, but averaged over the full N-tick window it is 27.3 rpm.
     * After one 5 ms filter step the reading is alpha * 27.3 rpm, not the
     * 54.5 rpm a single-tick measurement with a 5 ms filter would produce.
     * Express the band symbolically so changing the window or filter does
     * not silently invalidate the test. */
    Car_Init(&c);
    {
        int i;
        float alpha;
        for(i=0;i<(int)TASK_WINDOW_TICKS;i++)Car_Tick(&c,0,0);
        Car_Tick(&c,(int)TASK_WINDOW_TICKS,(int)TASK_WINDOW_TICKS);
        alpha=0.005f/(TASK_SPEED_FILTER_TAU_S+0.005f);
        assert(c.speed[0]>alpha*27.0f*0.95f && c.speed[0]<alpha*27.5f*1.05f);
    }
    /* Identical encoder input and targets must produce identical speed and PWM
     * on both wheels, so a straight command cannot introduce a speed bias.
     * Production defaults use wheel-specific dead-zone feedforward; disable
     * both the new dead-zone model and the legacy Ks to isolate the symmetric
     * control law. */
    Car_Init(&c);
    c.pid_speed[0].ks = 0.0f;
    c.pid_speed[1].ks = 0.0f;
    c.pid_speed[0].kv = 0.0f;
    c.pid_speed[1].kv = 0.0f;
    command(&c,1,0,0); wheels(&c,90,90);
    { int i; for(i=0;i<100;i++) {
        if(i%20==0) command(&c,5,0,0);
        Car_Tick(&c,4,4);
    } }
    assert(c.speed[0]==c.speed[1]);
    assert(c.output[0]==c.output[1]);
    assert(c.state==CAR_RUN);
    Car_Init(&c);
    command(&c,1,0,0); wheels(&c,-180,180);
    { int i; for(i=0;i<60 && c.state==CAR_RUN;i++) {
        if(i%20==0) command(&c,5,0,0);
        Car_Tick(&c,-40,0);
    } }
    assert(c.state==CAR_FAULT && c.fault==CAR_OVERSPEED_FAULT);
    assert(c.output[0]==0 && c.output[1]==0);
    puts("car core: all checks passed");
    return 0;
}
