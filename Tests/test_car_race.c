#include "Track_Fsm.h"
#include "Sudoku.h"
#include "Proto_Bluetooth.h"
#include "Task_Fsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 曲率滤波开关：关闭时直通硬限幅后的曲率，重新开启后恢复变化率/低通。 */
static void curve_filter_switch(void) {
    TrackState r;
    CarVisionObservation o = {0};
    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.sequence = 1;
    o.curvature_inv_m = 0.0f;
    (void)Track_Step(&r,&o,0.01f,0.01f,0.005f,0,0,0,100); /* 首帧直通 */

    o.curvature_inv_m = 2.0f;
    ++o.sequence;
    (void)Track_Step(&r,&o,0.01f,0.01f,0.005f,0,0,0,200);
    assert(r.curve_cmd > 0.0f && r.curve_cmd < 2.0f);     /* 滤波开启 */

    Track_SetCurveEnable(&r, 0);
    o.curvature_inv_m = -2.0f;
    ++o.sequence;
    (void)Track_Step(&r,&o,0.01f,0.01f,0.005f,0,0,0,300);
    assert(fabsf(r.curve_cmd + 2.0f) < 0.0001f);           /* 关闭时直通 */

    Track_SetCurveEnable(&r, 1);
    o.curvature_inv_m = 0.0f;
    ++o.sequence;
    (void)Track_Step(&r,&o,0.01f,0.01f,0.005f,0,0,0,400);
    assert(r.curve_cmd < 0.0f);                            /* 重新开启后仍受限 */
}

/* A 200 Hz differential-drive plant with 25 Hz independent camera updates.
 * Generated course elements exercise real wheel targets and encoder feedback. */
static void two_laps(void) {
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive wheels = {{0,0}};
    unsigned ticks, gaps=0, stops=0, bypasses=0;
    unsigned stop_ms=0;
    float dl=0, dr=0, clearance=0;
    Track_Start(&r);
    for (ticks=0; ticks<160000 && r.phase!=TRACK_SEGMENT_FINISHED; ++ticks) {
        float position = fmodf(r.distance,TRACK_LAP_M);
        TrackPhase before = r.phase;
        if (ticks%8==0) {
            ++o.sequence;
            o.confidence=0.9f;
            o.element=VISION_ELEMENT_NONE;
            o.valid_mask=VISION_CURVATURE_VALID;
            o.curvature_inv_m=0;
            if (position>=5 && position<6.60f) { o.valid_mask=0; o.element=VISION_ELEMENT_GAP; }
            if (position>=12 && position<12.6f) {
                o.element=VISION_ELEMENT_YELLOW; o.distance_m=12.6f-position;
                o.valid_mask |= VISION_DISTANCE_VALID;
            }
            if (position>=20 && position<20.5f) {
                o.element=VISION_ELEMENT_RED; o.distance_m=20.5f-position;
                o.valid_mask |= VISION_DISTANCE_VALID;
            }
            if (position>=30 && position<31) o.element=VISION_ELEMENT_GREEN;
        }
        wheels=Track_Step(&r,&o,dl,dr,0.005f,0,0,dl==0 && dr==0,ticks*5);
        assert(r.phase!=TRACK_SEGMENT_FAULT);
        if (r.phase!=before && r.phase==TRACK_SEGMENT_GAP) ++gaps;
        if (r.phase!=before && r.phase==TRACK_SEGMENT_BYPASS) ++bypasses;
        if (r.phase==TRACK_SEGMENT_BYPASS && fabsf(r.goal_m-0.42f)<0.005f) clearance=fabsf(r.offset);
        if (r.phase!=before && r.phase==TRACK_SEGMENT_RED) { ++stops; stop_ms=ticks*5; }
        if (before==TRACK_SEGMENT_RED && r.phase!=before) assert(ticks*5-stop_ms>=5000);
        dl=wheels.rpm[0]*0.005f*6.2831853f*TRACK_RADIUS_M/60;
        dr=wheels.rpm[1]*0.005f*6.2831853f*TRACK_RADIUS_M/60;
    }
    assert(r.phase==TRACK_SEGMENT_FINISHED && gaps==2 && bypasses==2 && stops==1);
    assert(clearance>0.12f && wheels.rpm[0]==0 && wheels.rpm[1]==0);
}

/* Single-side estimated curvature may steer at normal speed (no hold-speed cap
 * now), but must not refresh the measured-road timestamp or straight distance. */
static void estimated_curvature_hold(void) {
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.curvature_inv_m = 0;
    o.sequence = 1;
    cmd = Track_Step(&r,&o,0.01f,0.01f,0.005f,0,0,0,100);
    assert(r.phase == TRACK_SEGMENT_TRACK && !r.degraded);
    assert(r.last_measured_curve == 0 && r.last_road_ms == 100);

    o.valid_mask |= VISION_CURVATURE_ESTIMATED;
    o.curvature_inv_m = 2.0f;
    ++o.sequence;
    r.straight_m = 0.12f;
    cmd = Track_Step(&r,&o,0.01f,0.01f,0.005f,0,0,0,200);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.degraded);
    assert(r.last_curve > 1.9f);           /* estimated curve still steers */
    assert(r.last_measured_curve == 0);    /* measured curve unchanged */
    assert(r.last_road_ms == 100);         /* line-loss timer not refreshed */
    assert(fabsf(r.straight_m - 0.13f) < 0.0001f); /* measured straight only */
    {
        float mps = 6.2831853f * TRACK_RADIUS_M / 60.0f * 0.5f * (cmd.rpm[0] + cmd.rpm[1]);
        /* 减速已取消：单边估计仍可转向，但不再被压到 0.18 m/s。 */
        assert(mps > TRACK_HOLD_SPEED_MPS + 0.001f);
    }
}

/* 黄灯必须连续 3 个新帧确认才进绕障；中间任一帧不满足立即清零。 */
static void yellow_confirmation(void) {
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_YELLOW;
    o.distance_m = 0.50f;
    o.sequence = 1;
    o.received_ms = 100;

    cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,100);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 1);
    assert(cmd.rpm[0] > 0.0f && cmd.rpm[1] > 0.0f);
    ++o.sequence; o.received_ms = 140;
    cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,140);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 2);

    /* 单帧元素异常：计数清零，重新开始。 */
    o.element = VISION_ELEMENT_NONE;
    ++o.sequence; o.received_ms = 180;
    cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,180);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 0);

    o.element = VISION_ELEMENT_YELLOW;
    ++o.sequence; o.received_ms = 220;
    cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,220);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 1);
    ++o.sequence; o.received_ms = 260;
    cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,260);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 2);
    ++o.sequence; o.received_ms = 300;
    cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,300);
    assert(r.phase == TRACK_SEGMENT_BYPASS);
}

/* 曲率指令整形：首帧直通、阶跃、尖峰、丢帧保持。 */
static void curve_filter_shaping(void) {
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    float peak;
    unsigned i;

    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_NONE;

    /* 首帧直通：第一帧 2 /m 直接成为指令，不从 0 爬升。 */
    Track_Start(&r);
    o.curvature_inv_m = 2.0f; o.sequence = 1;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    assert(r.curve_cmd > 1.999f && r.curve_shaped > 1.999f);

    /* 阶跃 0→2 /m：约 100 ms 跟上，且不过冲。 */
    Track_Start(&r);
    o.curvature_inv_m = 0.0f; o.sequence = 2;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    o.curvature_inv_m = 2.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,5);
    for (i=0;i<19U;i++) (void)Track_Step(&r,NULL,0,0,0.005f,0,0,1,10U+i*5U);
    assert(r.curve_cmd > 1.7f && r.curve_cmd < 2.001f);

    /* 单帧 15 /m 尖峰保持 40 ms：峰值约 0.7 /m，明显低于输入。 */
    Track_Start(&r);
    o.curvature_inv_m = 0.0f; o.sequence = 3;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    o.curvature_inv_m = 15.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,5);
    peak = r.curve_cmd;
    for (i=0;i<7U;i++) { (void)Track_Step(&r,NULL,0,0,0.005f,0,0,1,10U+i*5U); peak=fmaxf(peak,r.curve_cmd); }
    o.curvature_inv_m = 0.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,45);
    for (i=0;i<40U;i++) { (void)Track_Step(&r,NULL,0,0,0.005f,0,0,1,50U+i*5U); peak=fmaxf(peak,r.curve_cmd); }
    assert(peak < 1.0f);
    assert(r.curve_cmd < 0.1f);

    /* 丢帧：前 200 ms 保持最后目标；超过后向 0 衰减并把速度降到 90%。 */
    Track_Start(&r);
    o.curvature_inv_m = 3.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    for (i=0;i<39U;i++) (void)Track_Step(&r,NULL,0,0,0.005f,0,0,1,5U+i*5U);
    assert(r.curve_cmd > 2.99f);
    for (;i<120U;i++) cmd = Track_Step(&r,NULL,0,0,0.005f,0,0,1,5U+i*5U);
    assert(r.curve_cmd < 1.0f);
    {
        float mps = 6.2831853f*TRACK_RADIUS_M/60.0f*0.5f*(cmd.rpm[0]+cmd.rpm[1]);
        assert(fabsf(mps - 0.55f*TRACK_CURVE_LOST_SPEED_FACTOR) < 0.01f);
    }

    /* 持续仅收到单边估计（bit4）：200 ms 内可用估计转向，超过 200 ms 后向 0 衰减并降速 90%。 */
    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,1000);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
    o.curvature_inv_m = 4.0f;
    for (i=0;i<39U;i++) {
        ++o.sequence;
        (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,1005U+i*5U);
    }
    assert(fabsf(r.last_curve - 4.0f) < 1e-4f);
    for (;i<140U;i++) {
        ++o.sequence;
        cmd = Track_Step(&r,&o,0,0,0.005f,0,0,1,1005U+i*5U);
    }
    assert(r.last_curve < 0.01f && r.curve_cmd < 0.5f);
    {
        float mps = 6.2831853f*TRACK_RADIUS_M/60.0f*0.5f*(cmd.rpm[0]+cmd.rpm[1]);
        assert(fabsf(mps - 0.55f*TRACK_CURVE_LOST_SPEED_FACTOR) < 0.01f);
    }

    /* 上电延迟后以简化发车起步（now=5000 ms、首帧仅单边估计）：不立刻误触发 200 ms 衰减。 */
    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
    o.curvature_inv_m = 2.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,5000);
    assert(r.last_road_ms == 5000U && fabsf(r.last_curve - 2.0f) < 1e-4f);

}

/* 档位判据：κ_track 优先、迟滞保持、单边补线迟滞 2×。 */
static void curve_gear_hysteresis(void) {
    TrackState r;
    CarVisionObservation o = {0};

    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_NONE;
    Track_Start(&r);
    o.track_curvature_inv_m = 0.52f; o.sequence = 1;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    assert(r.curve_gear == 0U);              /* 0.52 < κ1+0.05 */
    o.track_curvature_inv_m = 0.56f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,5);
    assert(r.curve_gear == 1U);
    o.track_curvature_inv_m = 0.54f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,10);
    assert(r.curve_gear == 1U);              /* 迟滞内保持 */
    o.track_curvature_inv_m = 0.44f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,15);
    assert(r.curve_gear == 0U);
    o.track_curvature_inv_m = 1.56f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,20);
    assert(r.curve_gear == 2U);
    o.track_curvature_inv_m = 1.48f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,25);
    assert(r.curve_gear == 2U);
    o.track_curvature_inv_m = 1.44f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,30);
    assert(r.curve_gear == 1U);

    /* 单边补线估计：迟滞 2×，0.57 不足以从直道切中弯。 */
    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED |
                   VISION_TRACK_CURVATURE_VALID;
    o.track_curvature_inv_m = 0.0f; o.sequence = 100;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,100);
    assert(r.curve_gear == 0U);
    o.track_curvature_inv_m = 0.57f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,105);
    assert(r.curve_gear == 0U);              /* h=0.10，需 ≥0.60 */
    o.track_curvature_inv_m = 0.61f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0,0,1,110);
    assert(r.curve_gear == 1U);
}

/* 陀螺偏航率内环：符号、PI 作用、限幅/抗饱和、失效回退、低速旁路。 */
static void yaw_rate_loop(void) {
    TrackState r;
    CarVisionObservation o = {0};
    float ref;
    unsigned i;

    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;

    /* 陀螺失效：完全旁路，ω_cmd = ω_ref，积分清零。 */
    Track_Start(&r);
    o.sequence = 1;
    (void)Track_Step(&r,&o,0,0,0.005f,3.0f,0,1,0);
    assert(r.omega_cmd == r.omega_ref && r.yaw_integral == 0.0f);

    /* 符号：期望 0、陀螺 +1 rad/s（逆时针）→ 负修正。 */
    Track_Start(&r);
    ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,1.0f,1,1,0);
    assert(r.omega_cmd < 0.0f && r.omega_gyro > 0.999f);

    /* 期望 +0.55 rad/s、陀螺 0：积分累积后输出大于期望，但受限幅约束。 */
    Track_Start(&r);
    o.curvature_inv_m = 1.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,0.0f,1,1,0);
    ref = r.omega_ref;
    assert(ref > 0.5f && ref < 0.6f);
    for (i=0;i<200U;i++) (void)Track_Step(&r,NULL,0,0,0.005f,0.0f,1,1,5U+i*5U);
    assert(r.omega_cmd > r.omega_ref);
    assert(r.omega_cmd <= TRACK_YAW_COMMAND_LIMIT + 1e-4f);
    assert(fabsf(r.yaw_integral) <= TRACK_YAW_CORRECTION_LIMIT + 1e-4f);

    /* 低速旁路：20 rpm ≈ 0.068 m/s < 0.2 m/s。 */
    Track_StartWithRpm(&r, (float)TRACK_MIN_RPM);
    o.curvature_inv_m = 5.0f; ++o.sequence;
    (void)Track_Step(&r,&o,0,0,0.005f,1.0f,1,1,0);
    assert(r.omega_cmd == r.omega_ref);
    assert(r.yaw_integral == 0.0f);
}

/* 偏航率台架：手动曲率经同一套 yaw_rate_tick + drive() 输出。 */
static void yaw_bench_step(void) {
    TrackState r;
    TrackDrive cmd;

    Track_Start(&r);
    r.yaw_kp = 0.7f;
    r.yaw_ki = 22.0f;
    r.yaw_enable = 1U;

    cmd = Track_BenchStep(&r, 0.5f, 1.0f, 0.0f, 1, 0.005f);
    assert(fabsf(r.curve_cmd - 1.0f) < 1e-6f);
    assert(fabsf(r.omega_ref - 0.5f) < 1e-5f);
    assert(r.omega_cmd > r.omega_ref);
    assert(cmd.rpm[0] > 0.0f && cmd.rpm[1] > cmd.rpm[0]); /* 左弯：右轮更快 */

    /* 陀螺失效：旁路 ω_cmd=ω_ref，积分清零。 */
    cmd = Track_BenchStep(&r, 0.5f, 1.0f, 1.0f, 0, 0.005f);
    assert(r.omega_cmd == r.omega_ref && r.yaw_integral == 0.0f);

    /* 曲率硬限幅默认 15 /m。 */
    cmd = Track_BenchStep(&r, 0.5f, 50.0f, 0.0f, 0, 0.005f);
    assert(fabsf(r.curve_cmd - 15.0f) < 1e-6f);

    /* 菜单限幅生效：曲率 5 /m、总角速度 2 rad/s。 */
    Track_Start(&r);
    r.curve.curve_limit_milli = 5000U;
    r.curve.omega_limit_milli = 2000U;
    cmd = Track_BenchStep(&r, 0.5f, 50.0f, 0.0f, 0, 0.005f);
    assert(fabsf(r.curve_cmd - 5.0f) < 1e-6f);
    assert(fabsf(r.omega_cmd - 2.0f) < 1e-6f);

    /* 非法限幅整组回退默认。 */
    {
        TrackCurveParams p;
        Track_CurveDefaults(&p);
        p.curve_limit_milli = 999U;
        Track_SetCurveParams(&r, &p);
        assert(r.curve.curve_limit_milli == TRACK_CURVE_LIMIT_MILLI);
        assert(r.curve.omega_limit_milli == TRACK_YAW_COMMAND_LIMIT_MILLI);
    }
}

/* 赛段故障必须带原因，供菜单“故障 7”显示。 */
static void fault_reason_period(void) {
    TrackState r;
    Track_Start(&r);
    (void)Track_Step(&r, NULL, 0, 0, 0.0f, 0, 0, 1, 0);
    assert(r.phase == TRACK_SEGMENT_FAULT);
    assert(r.fault_reason == TRACK_FAULT_PERIOD);
}

int main(void) {
    TrackState r;
    TrackDrive cmd;
    Car_Core car;
    CarVisionObservation o = {0};
    uint8_t tiles[4][9]={{1,0,3,0,5,0,2,0,1},{4,0,0,0,2,3,5,0,4},
                         {5,6,0,0,1,2,6,0,0},{0,3,1,6,0,5,0,1,0}};
    const uint8_t solution[36]={1,2,3,4,5,6,4,5,6,1,2,3,2,3,1,5,6,4,
                                5,6,4,2,3,1,3,1,2,6,4,5,6,4,5,3,1,2};
    uint8_t answer[36];
    assert(Sudoku_Solve(tiles,answer) && !memcmp(answer,solution,36));
    tiles[0][1]=1;
    assert(!Sudoku_Solve(tiles,answer));
    memset(tiles,0,sizeof(tiles));
    assert(!Sudoku_Solve(tiles,answer));
    estimated_curvature_hold();
    curve_filter_shaping();
    curve_gear_hysteresis();
    yaw_rate_loop();
    yaw_bench_step();
    yellow_confirmation();
    fault_reason_period();
    Track_Start(&r);
    o.valid_mask=VISION_CURVATURE_VALID; o.curvature_inv_m=3; o.confidence=1;
    cmd=Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    assert(cmd.rpm[1]>cmd.rpm[0] && cmd.rpm[0]>0);
    Car_Init(&car);
    assert(Car_StartRace(&car));
    Car_RaceWheels(&car,cmd.rpm);
    Car_Tick(&car,0,0);
    assert(car.reference[0]>0 && car.reference[1]>car.reference[0]);
    Car_LocalStop(&car);
    assert(car.state==CAR_STOP && !(car.motion == CAR_MOTION_RACE) && !car.output[1]);
    /* A curvature spike beyond the chassis turning limit must not command the
     * inner wheel to reverse while the car is moving forward: it may stop, but
     * its target stays on the commanded side instead of being lost. */
    o.curvature_inv_m=15;
    cmd=Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    assert(cmd.rpm[0]>=0 && cmd.rpm[1]>0);
    o.curvature_inv_m=-15;
    cmd=Track_Step(&r,&o,0,0,0.005f,0,0,1,0);
    assert(cmd.rpm[0]>0 && cmd.rpm[1]>=0);
    /* A missing/stale link must hold the last curvature and keep driving. */
    cmd=Track_Step(&r,NULL,0,0,0.005f,0,0,1,5);
    assert(r.phase==TRACK_SEGMENT_TRACK && r.degraded && cmd.rpm[0]>0 && cmd.rpm[1]>=0);
    /* Even a prolonged outage must not fault the race; only the warning stays. */
    for (unsigned i=0;i<400;++i) {
        cmd=Track_Step(&r,NULL,0,0,0.005f,0,0,1,20U+i*5U);
        assert(r.phase==TRACK_SEGMENT_TRACK && r.degraded);
    }
    /* A fresh frame that found no road is the same hold, not a fault. */
    o.valid_mask=0;
    ++o.sequence;
    cmd=Track_Step(&r,&o,0,0,0.005f,0,0,1,2500);
    assert(r.phase==TRACK_SEGMENT_TRACK && r.degraded && cmd.rpm[0]>0);
    /* The next valid curvature frame clears the warning. */
    o.valid_mask=VISION_CURVATURE_VALID;
    o.curvature_inv_m=0;
    o.confidence=1;
    ++o.sequence;
    cmd=Track_Step(&r,&o,0,0,0.005f,0,0,1,2505);
    assert(r.phase==TRACK_SEGMENT_TRACK && !r.degraded && cmd.rpm[0]>0);
    curve_filter_switch();
    two_laps();
    puts("PASS race authority, geometry, vision hold, curve filter switch, two laps, 1.60 m gaps, bypass clearance, red dwell, finish and Sudoku");
    return 0;
}
