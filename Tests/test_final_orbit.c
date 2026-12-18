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
    cmd = Track_Step(&r,NULL,0,0,.005f,0,0,1,405);
    assert(r.orbit.stage == ORBIT_ABORT && !cmd.rpm[0] && !cmd.rpm[1]);
    armed(&r);
    r.orbit.stage = ORBIT_CIRCLE;
    r.orbit.y = r.orbit.radius = .24f;
    for (i=1;i<180;++i) Track_Step(&r,NULL,0,0,.005f,1.2f,1,0,i*5);
    assert(r.orbit.stage == ORBIT_ABORT && fabsf(r.orbit.angle) < .001f);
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

static float worst_outer, min_inner = 1.f, closest_approach=1.f;
static void run(int color, int radius, int frame_ticks, float lateral, float tau, int bias)
{
    TrackState r;
    CarVisionObservation o = post(color);
    float x=0,y=0,a=0,v=.45f,w=0;
    float start=0, angle=0, prev=0;
    int stop_ticks=0, seen=0;
    armed(&r);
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
        if (r.orbit.stage == ORBIT_APPROACH)
            closest_approach=fminf(closest_approach,hypotf(fmaxf(0,fabsf(u)-.20f),fmaxf(0,fabsf(z)-.10f)));
        if (r.orbit.stage==ORBIT_HOLD && isStill) ++stop_ticks;
        if (r.orbit.stage==ORBIT_ALIGN) assert(stop_ticks>=65);
        if (r.orbit.stage>=ORBIT_CIRCLE && r.orbit.stage<=ORBIT_DONE) {
            if (!seen) { start=bearing; seen=1; prev=start; }
            angle+=atan2f(sinf(bearing-prev),cosf(bearing-prev)); prev=bearing;
        }
        if (r.orbit.stage>=ORBIT_HOLD && r.orbit.stage<=ORBIT_DONE) {
            const float outer=hypotf(fabsf(u)+TRACK_ZEBRA_FRONT_M,fabsf(z)+.10f);
            const float inner=hypotf(fmaxf(0,fabsf(u)-TRACK_ZEBRA_FRONT_M),fmaxf(0,fabsf(z)-.10f));
            worst_outer=fmaxf(outer,worst_outer); min_inner=fminf(inner,min_inner);
            assert(inner>.05f);
            assert(outer<=.45f);
        }
        if (r.orbit.stage==ORBIT_ABORT) {
            fprintf(stderr,"abort i=%d R=%d d=%f angle=%f yaw=%f\n",i,radius,hypotf(u,z),angle,a);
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
    for (int a=0;a<4;++a) for(int b=0;b<4;++b) for(int c=0;c<4;++c)
        if(a!=b && a!=c && b!=c) for(int cm=15;cm<=65;cm+=5) task_sequence(cm,a,b,c);
    puts("264 Sudoku order/distance cases passed");
    for (int c=VISION_ELEMENT_GREEN;c<=VISION_ELEMENT_YELLOW;++c)
        for (int r=21;r<=28;++r) for(int frame=4;frame<=10;frame+=3)
            for (int j=-1;j<=1;++j) for(int delay=1;delay<=3;++delay)
                run(c,r,frame,j*.065f,.02f*delay,0);
    for (int c=VISION_ELEMENT_GREEN;c<=VISION_ELEMENT_YELLOW;++c)
        for (int bias=-1;bias<=1;bias+=2) for(int frame=4;frame<=10;frame+=3)
            for (int j=-1;j<=1;++j) for(int delay=1;delay<=3;++delay)
                run(c,24,frame,j*.065f,.02f*delay,bias);
    printf("540 simulations passed, orbit %.3f..%.3f m, approach min %.3f m\n",min_inner,worst_outer,closest_approach);
    assert(closest_approach > .05f);
    return 0;
}
