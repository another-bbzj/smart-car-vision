#include "Track_Fsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void armed(TrackState *r)
{
    Track_StartAtLap(r, 160, 2);
    r->orbit.enabled = 1;
    r->orbit.radius_cm = 24;
    r->sudoku_stage = TRACK_SUDOKU_DONE;
    Track_SetSudokuTiles(r, 15);
    Track_SetSudokuSolveState(r, TRACK_SUDOKU_SOLVE_OK);
    r->orbit.searching = 1;
    r->orbit.search_yaw = -3.14f;
}

static CarVisionObservation post(int color)
{
    CarVisionObservation o = {0};
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.confidence = .88f;
    o.element = color;
    o.distance_m = .83f;
    o.tag_id = 7;
    o.sequence = 1;
    return o;
}

/* 从计时线到最后一块，覆盖四块的所有物理顺序和前后角 Tag。 */
static void task_sequence(int stop_cm, int a, int b, int c)
{
    const int order[] = {a,b,c,6-a-b-c};
    TrackState r;
    CarVisionObservation o = post(VISION_ELEMENT_NONE);
    unsigned ms=1000, mask=0;
    Track_StartWithRpm(&r,300);
    r.orbit.enabled=1;
    r.sudoku_stop_cm=(uint16_t)stop_cm;
    r.distance=32.f;
    r.zebra_seen_valid=1;
    r.zebra_seen_odom=31.f;
    r.zebra_seen_far_m=.25f;
    r.zebra_cross_count=(a&1);
    o.received_ms=ms;
    Track_Step(&r,&o,0,0,.005f,0,1,1,ms);
    assert(r.lap==2 && r.sudoku_zone_active && r.sudoku_stage==TRACK_SUDOKU_SEARCH);
    for (int j=0;j<4;++j) {
        int id=order[j];
        o.element=VISION_ELEMENT_TAG;
        o.tag_id=(uint8_t)(2*id+(j&1));
        o.valid_mask=VISION_CURVATURE_VALID;
        o.received_ms=(ms+=20); ++o.sequence;
        Track_Step(&r,&o,0,0,.005f,0,1,1,ms);
        assert(r.sudoku_zone_active && r.sudoku_stage==TRACK_SUDOKU_FWD);
        o.valid_mask|=VISION_DISTANCE_VALID;
        o.distance_m=stop_cm*.01f+((j&1)?0:TRACK_SUDOKU_BOARD_SPAN_M)+.13f;
        o.received_ms=(ms+=20); ++o.sequence;
        Track_Step(&r,&o,.002f,.002f,.005f,0,1,0,ms);
        assert(r.sudoku_stage==TRACK_SUDOKU_FWD);
        o.distance_m-=.14f;
        o.received_ms=(ms+=20); ++o.sequence;
        Track_Step(&r,&o,.002f,.002f,.005f,0,1,0,ms);
        assert(r.sudoku_stage==TRACK_SUDOKU_DWELL && r.sudoku_hold_tile==id);
        for (int i=0;i<90;++i) {
            ms+=5;
            if (!(i%5)) { ++o.sequence; o.received_ms=ms; }
            TrackDrive d=Track_Step(&r,&o,0,0,.005f,0,1,1,ms);
            if (i>45) assert(!d.target_rpm && !d.turn_pwm);
            assert(!r.orbit.stage && r.sudoku_zone_active);
        }
        mask |= 1U<<id;
        Track_SetSudokuTiles(&r,(uint8_t)mask);
        o.received_ms=(ms+=20); ++o.sequence;
        Track_Step(&r,&o,0,0,.005f,0,1,1,ms);
        assert(r.sudoku_zone_active && r.sudoku_stage==(j==3?TRACK_SUDOKU_DWELL:TRACK_SUDOKU_FWD));
    }
    o=post(VISION_ELEMENT_GREEN);
    o.received_ms=(ms+=3000);
    Track_Step(&r,&o,0,0,.005f,0,1,1,ms);
    assert(!r.orbit.searching && r.sudoku_stage==TRACK_SUDOKU_DWELL);
    Track_SetSudokuSolveState(&r,TRACK_SUDOKU_SOLVE_OK);
    o.received_ms=(ms+=5); ++o.sequence;
    Track_Step(&r,&o,0,0,.005f,0,1,1,ms);
    assert(r.orbit.searching && !r.orbit.stage && !r.sudoku_zone_active);
}

static void guards(void)
{
    TrackState r;
    CarVisionObservation o = post(VISION_ELEMENT_YELLOW);
    TrackDrive cmd;
    unsigned i;
    armed(&r);
    r.orbit.search_yaw = 0;
    for (i = 0; i < 10; ++i) {
        o.sequence++;
        Track_Step(&r,&o,0,0,.005f,0,1,1,100+i*5);
        assert(!r.orbit.stage && r.phase == TRACK_SEGMENT_TRACK);
    }
    r.orbit.search_yaw = -3;
    o.lateral_m = .25f;
    for (i = 0; i < 5; ++i) {
        o.sequence++;
        Track_Step(&r,&o,0,0,.005f,0,1,1,200+i*5);
        assert(!r.orbit.hits);
    }
    o.lateral_m = 0;
    o.sequence++;
    for (i = 0; i < 18; ++i)
        Track_Step(&r,&o,0,0,.005f,0,1,1,300+i*5);
    assert(r.orbit.hits == 1 && !r.orbit.stage);
    o.sequence++;
    Track_Step(&r,&o,0,0,.005f,0,1,1,400);
    assert(r.orbit.stage == ORBIT_APPROACH);
    /* 陀螺不可用不再异常停车，继续按轮速差航向接近。 */
    cmd = Track_Step(&r,NULL,0,0,.005f,0,0,1,405);
    assert(r.orbit.stage == ORBIT_APPROACH && (cmd.rpm[0] != 0 || cmd.rpm[1] != 0));
    armed(&r);
    r.orbit.stage = ORBIT_CIRCLE;
    r.orbit.y = r.orbit.radius = .24f;
    for (i=1;i<180;++i) Track_Step(&r,NULL,0,0,.005f,1.2f,1,0,i*5);
    assert(r.orbit.stage == ORBIT_CIRCLE && fabsf(r.orbit.angle) < .001f);
    armed(&r);
    r.sudoku_stage = TRACK_SUDOKU_DWELL;
    r.sudoku_tile_mask = 7;
    r.sudoku_solve_state = TRACK_SUDOKU_SOLVE_PENDING;
    r.zebra_cross_count = 2;
    r.zebra_seen_valid = 1;
    r.distance = 8.f;
    for (i=1;i<20;++i) {
        o.sequence++;
        Track_Step(&r,&o,0,0,.005f,0,1,1,5*i);
        assert(!r.orbit.stage && r.phase == TRACK_SEGMENT_TRACK);
    }
}

/* 盲盒独测起步先进入第二圈正常巡线；看到黄障后才切入盲盒状态并等待 POST_DEBUG 桩位。 */
static void test_launch_guards(void)
{
    TrackState r;
    CarVisionObservation road = post(VISION_ELEMENT_NONE);
    CarVisionObservation p = post(VISION_ELEMENT_YELLOW);
    TrackDrive cmd;
    unsigned now = 1100;
    Track_StartOrbitTest(&r,24,now);
    assert(r.lap == 2U && r.orbit.test && !r.orbit.test_active && !r.orbit.searching &&
           r.orbit.stage == ORBIT_IDLE && !Orbit_ControlsWheels(&r.orbit));
    assert(Track_ActiveSlot(&r) == TRACK_SLOT_LAP2_NORMAL);
    /* 正常第二圈巡线：有效曲率帧驱动车轮，不原地等待。 */
    road.valid_mask = VISION_CURVATURE_VALID;
    road.element = VISION_ELEMENT_NONE;
    road.confidence = .9f;
    road.curvature_inv_m = 0.0f;
    for (int i = 0; i < 5; ++i) {
        road.sequence++; road.received_ms = (now += 5);
        cmd = Track_Step(&r, &road, 0, 0, .005f, 0, 1, 1, now);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK && !r.orbit.test_active && cmd.target_rpm > 0.0f);
    /* 普通元素不触发盲盒。 */
    road.element = VISION_ELEMENT_NONE;
    road.tag_id = 255U;
    road.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    road.distance_m = .85f;
    for (int i = 0; i < 2; ++i) {
        road.sequence++; road.received_ms = (now += 70);
        cmd = Track_Step(&r, &road, 0, 0, .005f, 0, 1, 1, now);
    }
    assert(!r.orbit.test_active && cmd.target_rpm > 0.0f);
    /* 颜色路障先像红障一样预减速逼近，距离未到触发距离不切盲盒、不提前停车。 */
    road.element = VISION_ELEMENT_YELLOW;
    road.distance_m = 1.00f;
    for (int i = 0; i < 2; ++i) {
        road.sequence++; road.received_ms = (now += 70);
        cmd = Track_Step(&r, &road, 0, 0, .005f, 0, 1, 1, now);
    }
    assert(!r.orbit.test_active && cmd.target_rpm > 0.0f);
    /* 距离降到“盲盒触发距离”(默认 75 cm)以内后切入盲盒状态并停车等待桩坐标。 */
    road.distance_m = 0.70f;
    road.sequence++; road.received_ms = (now += 70);
    cmd = Track_Step(&r, &road, 0, 0, .005f, 0, 1, 1, now);
    assert(r.orbit.test_active && r.orbit.searching && r.orbit.stage == ORBIT_IDLE &&
           !cmd.rpm[0] && !cmd.rpm[1] && Orbit_ControlsWheels(&r.orbit));
    /* 进入盲盒状态后只接收 POST_DEBUG 桩位帧（tag_id=7，仅距离有效），两帧后进入接近。 */
    p.valid_mask = VISION_DISTANCE_VALID;
    p.tag_id = 7U;
    p.distance_m = .80f;
    p.lateral_m = 0.0f;
    for (int i = 0; i < 2; ++i) {
        p.sequence++; p.received_ms = (now += 70);
        cmd = Track_Step(&r, &p, 0, 0, .005f, 0, 1, 1, now);
    }
    assert(r.orbit.stage == ORBIT_APPROACH && (cmd.rpm[0] != 0 || cmd.rpm[1] != 0));
    /* 第二圈第一个颜色路障无论黄/绿/红都可触发盲盒。 */
    {
        const uint8_t colors[] = {VISION_ELEMENT_GREEN, VISION_ELEMENT_RED};
        for (unsigned k = 0; k < 2U; ++k) {
            Track_StartOrbitTest(&r, 24, now + 1000U);
            road.element = colors[k];
            road.tag_id = 255U;
            road.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
            road.distance_m = 0.70f;
            for (int i = 0; i < 2; ++i) {
                road.sequence++; road.received_ms = (now += 70);
                cmd = Track_Step(&r, &road, 0, 0, .005f, 0, 1, 1, now);
            }
            assert(r.orbit.test_active && !cmd.rpm[0] && !cmd.rpm[1]);
        }
    }
    Track_StartWithRpm(&r,300);
    assert(!r.orbit.test && !r.orbit.test_active && !r.orbit.searching && !r.orbit.stage && r.lap==1);
}

static void stop_and_clearance_guards(void)
{
    TrackState r;
    TrackDrive cmd;
    const float pulse = .000464f;
    /* 两轮相反各一脉冲，均速和陀螺恰好为零，仍必须从头计时。 */
    armed(&r);
    r.orbit.stage=ORBIT_HOLD;
    r.orbit.x=.315f;
    r.orbit.radius=.24f;
    for (unsigned ms=5; ms<=700; ms+=5) {
        const float inc = ms==350 ? pulse : 0.f;
        cmd=Track_Step(&r,NULL,inc,-inc,.005f,0,1,1,ms);
        assert(r.orbit.stage==ORBIT_HOLD && !cmd.rpm[0] && !cmd.rpm[1]);
    }
    /* 采样中断期间不能补算为连续静止。 */
    for (unsigned ms=800;ms<1150;ms+=5) {
        cmd=Track_Step(&r,NULL,0,0,.005f,0,1,1,ms);
        assert(r.orbit.stage==ORBIT_HOLD && !cmd.rpm[0] && !cmd.rpm[1]);
    }
    Track_Step(&r,NULL,0,0,.005f,0,1,1,1150);
    assert(r.orbit.stage==ORBIT_ALIGN);
    /* 越界/贴近盘边也不再判失败，停稳后照常进入原地转向。 */
    armed(&r);
    r.orbit.stage=ORBIT_HOLD;
    r.orbit.x=.302f;
    for(unsigned ms=5;ms<=355;ms+=5) {
        cmd=Track_Step(&r,NULL,0,0,.005f,0,1,1,ms);
        assert(!cmd.rpm[0] && !cmd.rpm[1]);
    }
    assert(r.orbit.stage==ORBIT_ALIGN);
    /* 入弯几何不贴合也照常转入绕行。 */
    armed(&r);
    r.orbit.stage=ORBIT_ENTRY;
    r.orbit.x=.005f; r.orbit.y=.265f; r.orbit.radius=.25f;
    cmd=Track_Step(&r,NULL,0,0,.005f,0,1,1,5);
    assert(r.orbit.stage==ORBIT_CIRCLE);
    /* 正对 24 cm 也只按首停距离正常进入停稳。 */
    armed(&r);
    r.orbit.stage=ORBIT_APPROACH;
    r.orbit.docking=1; r.orbit.x=.24f;
    cmd=Track_Step(&r,NULL,0,0,.005f,0,1,1,5);
    assert(r.orbit.stage==ORBIT_HOLD && !cmd.rpm[0] && !cmd.rpm[1]);
}

/* 可调参数生效，且盲盒各阶段不会因超时、偏角或视觉丢失异常停车。 */
static void approach_tunables(void)
{
    TrackState r;
    OrbitParams p;
    TrackDrive cmd;
    unsigned now = 1000;

    /* 到达首停距离时仍有速度和横向偏角：正常进入停稳，停稳后进入原地转向。 */
    armed(&r);
    r.orbit.stage = ORBIT_APPROACH;
    r.orbit.stage_ms = now;
    r.orbit.x = .290f;
    r.orbit.y = .04f;
    r.orbit.docking = 1U;
    r.v_meas_mps = .20f;
    now += 5;
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, now);
    assert(r.orbit.stage == ORBIT_HOLD && !cmd.rpm[0] && !cmd.rpm[1]);
    for (unsigned t = now + 5; t <= now + 360; t += 5)
        Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, t);
    assert(r.orbit.stage == ORBIT_ALIGN);

    /* 接近段超时、视觉丢失和偏角过大都不再停车退出。 */
    armed(&r);
    r.orbit.stage = ORBIT_APPROACH;
    r.orbit.stage_ms = 3000;
    r.orbit.seen_ms = 3000;
    r.orbit.x = .6f;
    r.orbit.y = .31f;            /* beta≈27°，旧逻辑会直接判失败 */
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 20000);
    assert(r.orbit.stage == ORBIT_APPROACH && (cmd.rpm[0] != 0 || cmd.rpm[1] != 0));

    /* 锁桩距离调大后更早冻结视觉。 */
    armed(&r);
    Orbit_ParamsDefaults(&p);
    p.lock_m = .45f;
    Track_SetOrbitParams(&r, &p);
    r.orbit.stage = ORBIT_APPROACH;
    r.orbit.stage_ms = 4000;
    r.orbit.seen_ms = 4000;
    r.orbit.x = .44f;
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 4005);
    assert(r.orbit.stage == ORBIT_APPROACH && r.orbit.docking == 1U);
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 4600);
    assert(r.orbit.stage == ORBIT_APPROACH);

    /* 首停距离可调：调到 25 cm 后 30 cm 处继续接近，24.8 cm 才停车。 */
    armed(&r);
    Orbit_ParamsDefaults(&p);
    p.stop_m = .25f;
    Track_SetOrbitParams(&r, &p);
    r.orbit.stage = ORBIT_APPROACH;
    r.orbit.docking = 1U;
    r.orbit.x = .30f;
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 5005);
    assert(r.orbit.stage == ORBIT_APPROACH && (cmd.rpm[0] != 0 || cmd.rpm[1] != 0));
    r.orbit.x = .248f;
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 5010);
    assert(r.orbit.stage == ORBIT_HOLD && !cmd.rpm[0] && !cmd.rpm[1]);

    /* 盲盒独测与正式赛锁桩冻结圆心时，均把之前估计出的桩位坐标直接向右推 5 cm
     * （y 左正，所以 y 减 0.05）。 */
    Track_StartOrbitTest(&r, 24, 6000);
    r.orbit.test_active = 1U;
    r.orbit.stage = ORBIT_APPROACH;
    r.orbit.stage_ms = 6000;
    r.orbit.x = .388f;
    r.orbit.y = 0.0f;
    r.orbit.docking = 0U;
    Orbit_ParamsDefaults(&p);
    p.center_right_shift_m = .05f;
    Track_SetOrbitParams(&r, &p);
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 6005);
    assert(r.orbit.docking == 1U && fabsf(r.orbit.y + .05f) < 1e-4f);

    armed(&r);
    r.orbit.stage = ORBIT_APPROACH;
    r.orbit.stage_ms = 7000;
    r.orbit.x = .388f;
    r.orbit.y = 0.0f;
    r.orbit.docking = 0U;
    p.center_fwd_shift_m = .18f;
    Track_SetOrbitParams(&r, &p);
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 7005);
    assert(r.orbit.docking == 1U && fabsf(r.orbit.x - .568f) < 1e-4f && fabsf(r.orbit.y + .05f) < 1e-4f);
    assert(r.orbit.stage == ORBIT_APPROACH && (cmd.rpm[0] > 0.f || cmd.rpm[1] > 0.f));

    /* 4 块数独收齐但未解出（SOLVE_FAILED）：直接退出数独区并进入软件盲盒找桩！ */
    Track_StartAtLap(&r, 160, 2);
    r.orbit.enabled = 1U;
    r.orbit.radius_cm = 24U;
    r.sudoku_stage = TRACK_SUDOKU_DWELL;
    r.sudoku_zone_active = 1U;
    Track_SetSudokuTiles(&r, 15U);
    Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_FAILED);
    cmd = Track_Step(&r, NULL, 0, 0, .005f, 0, 1, 1, 8000);
    assert(r.sudoku_stage == TRACK_SUDOKU_DONE && !r.sudoku_zone_active &&
           r.orbit.searching == 1U && r.sudoku_clear_req == 0U);

    /* 首停距离小于绕桩半径（stop_m=18cm < R=21cm）时，切圆段不再出现 d^2-R^2<=0 的猛右打左右抽搐！ */
    armed(&r);
    Orbit_ParamsDefaults(&p);
    p.stop_m = .18f;
    Track_SetOrbitParams(&r, &p);
    r.orbit.radius_cm = 21U;
    r.orbit.radius = .21f;
    r.orbit.stage = ORBIT_ALIGN;
    r.orbit.x = .18f;
    r.orbit.y = 0.0f;
    r.orbit.stage_ms = 9000U;
    {
        unsigned t = 9000U;
        float v = 0.f, w = 0.f;
        int entered_entry = 0, entered_circle = 0;
        for (int k = 0; k < 400; ++k) {
            t += 5U;
            const float dt = .005f, ds = v * dt;
            const int st = fabsf(v) < .006f && fabsf(w) < .03f;
            cmd = Track_Step(&r, NULL, ds - .5f*TRACK_WIDTH_M*w*dt, ds + .5f*TRACK_WIDTH_M*w*dt,
                             dt, w, 1, st, t);
            if (r.orbit.stage == ORBIT_ENTRY) entered_entry = 1;
            if (r.orbit.stage == ORBIT_CIRCLE) {
                entered_circle = 1;
                assert(r.orbit.w >= -.25f); /* 绝不出现 -8.0 猛右打 */
                break;
            }
            const float vl = TRACK_RPM_TO_MPS(cmd.rpm[0]), vr = TRACK_RPM_TO_MPS(cmd.rpm[1]);
            v += (.5f*(vl + vr) - v) * dt / .03f;
            w += ((vr - vl)/TRACK_WIDTH_M - w) * dt / .03f;
        }
        assert(entered_entry && entered_circle);
    }
}

static float worst_outer, min_inner = 1.f, closest_approach=1.f;
static void run(int color, int radius, int frame_ticks, float lateral, float tau, int bias, int test)
{
    TrackState r;
    CarVisionObservation o = post(color);
    float x=0,y=0,a=0,v=.45f,w=0;
    float start=0, angle=0, prev=0;
    int stop_ticks=0, seen=0, entered=0;
    if (test) {
        Track_StartOrbitTest(&r,(uint16_t)radius,0);
        r.orbit.test_active = 1U;  /* 模拟已看到黄障进入盲盒状态 */
        r.orbit.searching = 1U;
        v=0;
        o.valid_mask=VISION_DISTANCE_VALID;
    } else armed(&r);
    r.orbit.radius_cm = radius;
    r.v_meas_mps = v;
    for (int i=1;i<4000;++i) {
        const float dt=.005f, ds=v*dt;
        x+=ds*cosf(a+.5f*w*dt); y+=ds*sinf(a+.5f*w*dt); a+=w*dt;
        const float dx=.86f-x, dy=lateral-y;
        const float u=dx*cosf(a)+dy*sinf(a), z=dy*cosf(a)-dx*sinf(a);
        const float bearing=atan2f(-dy,-dx);
        if (i%frame_ticks == 1) {
            ++o.sequence; o.received_ms=i*5;
            o.distance_m=u+.015f*v+bias*.008f;
            o.lateral_m=z-bias*.006f;
            if (u<.385f) o.element=VISION_ELEMENT_NONE;
        }
        const int isStill=fabsf(v)<.006f && fabsf(w)<.03f;
        TrackDrive cmd=Track_Step(&r,&o,ds-.5f*TRACK_WIDTH_M*w*dt,ds+.5f*TRACK_WIDTH_M*w*dt,
                                  dt,w+bias*.004f,1,isStill,i*5);
        if (test) {
            assert(!r.sudoku_tile_mask && !r.sudoku_zone_active &&
                   r.zebra_cross_count == TRACK_ZEBRA_LAP2_COUNT);
            if (i<=frame_ticks) assert(!cmd.rpm[0] && !cmd.rpm[1]);
        }
        /* 用地面真值复核实际外廓，不引用控制器内估计的桩坐标。 */
        const float near_x = u - fminf(.218f, fmaxf(-.048f,u));
        const float inner = hypotf(near_x,fmaxf(0,fabsf(z)-.10f));
        if (r.orbit.stage == ORBIT_APPROACH)
            closest_approach=fminf(closest_approach,inner);
        if (r.orbit.stage==ORBIT_HOLD) {
            assert(!cmd.rpm[0] && !cmd.rpm[1] && u > .268f && fabsf(z)<.04f);
            if (isStill) ++stop_ticks; else stop_ticks = 0;
        }
        if (r.orbit.stage==ORBIT_ALIGN) {
            assert(stop_ticks>=70 && fabsf(cmd.rpm[0]+cmd.rpm[1])<.001f);
            assert(r.orbit.angle==0);
        }
        if (r.orbit.stage==ORBIT_ENTRY) entered=1;
        if (r.orbit.stage==ORBIT_ENTRY || (r.orbit.stage>=ORBIT_CIRCLE && r.orbit.stage<=ORBIT_DONE)) {
            assert(entered);
            if (!seen) { start=bearing; seen=1; prev=start; }
            angle+=atan2f(sinf(bearing-prev),cosf(bearing-prev)); prev=bearing;
        }
        if (r.orbit.stage>=ORBIT_HOLD && r.orbit.stage!=ORBIT_ABORT) {
            float outer=0;
            for(int j=0;j<4;++j)
                outer=fmaxf(outer,hypotf(u-((j&1)?.218f:-.048f),z-((j&2)?.10f:-.10f)));
            worst_outer=fmaxf(outer,worst_outer); min_inner=fminf(inner,min_inner);
            assert(inner>.05f);
            assert(outer<.45f);
        }
        if (r.orbit.stage==ORBIT_ABORT) {
            fprintf(stderr,"abort i=%d R=%d d=%f angle=%f yaw=%f bx=%f by=%f tau=%f bias=%d\n",
                    i,radius,hypotf(u,z),angle,a,r.orbit.x,r.orbit.y,tau,bias);
            assert(0);
        }
        if (r.phase==TRACK_SEGMENT_FINISHED) {
            assert(r.orbit.stage==ORBIT_DONE && isStill && !cmd.rpm[0] && !cmd.rpm[1]);
            assert(seen && angle>=6.283185f && angle<6.42f);
            return;
        }
        const float vl=TRACK_RPM_TO_MPS(cmd.rpm[0]), vr=TRACK_RPM_TO_MPS(cmd.rpm[1]);
        const float l=vl*(1+.015f*bias), rr=vr*(1-.015f*bias);
        v+=(.5f*(l+rr)-v)*dt/tau;
        w+=((rr-l)/TRACK_WIDTH_M-w)*dt/tau;
    }
    assert(0);
}

int main(void)
{
    guards();
    test_launch_guards();
    stop_and_clearance_guards();
    approach_tunables();
    for (int a=0;a<4;++a) for(int b=0;b<4;++b) for(int c=0;c<4;++c)
        if(a!=b && a!=c && b!=c) for(int cm=15;cm<=65;cm+=5) task_sequence(cm,a,b,c);
    puts("264 Sudoku order/distance cases passed");
    for (int c=VISION_ELEMENT_GREEN;c<=VISION_ELEMENT_YELLOW;++c)
        for (int r=21;r<=25;++r) for(int frame=4;frame<=10;frame+=3)
            for (int j=-1;j<=1;++j) for(int delay=1;delay<=3;++delay)
                run(c,r,frame,j*.065f,.02f*delay,0,0);
    for (int c=VISION_ELEMENT_GREEN;c<=VISION_ELEMENT_YELLOW;++c)
        for (int bias=-1;bias<=1;bias+=2) for(int frame=4;frame<=10;frame+=3)
            for (int j=-1;j<=1;++j) for(int delay=1;delay<=3;++delay)
                run(c,24,frame,j*.065f,.02f*delay,bias,0);
    printf("378 simulations passed, orbit %.3f..%.3f m, approach min %.3f m\n",min_inner,worst_outer,closest_approach);
    assert(closest_approach > .05f);
    for (int c=VISION_ELEMENT_GREEN;c<=VISION_ELEMENT_YELLOW;++c)
        for (int j=-1;j<=1;++j) for (int delay=1;delay<=3;++delay)
            run(c,24,14,j*.065f,.02f*delay,0,1);
    puts("18 standstill launches without road or Sudoku passed (70 ms frames)");
    return 0;
}
