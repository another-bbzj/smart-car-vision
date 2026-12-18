#include "Pid_Storage.h"
#include "Proto_Bluetooth.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 一条 v7 记录固定写 32 个字（128 字节双块），最后写 commit；预算恰好等于字数时整条记录有效。 */
#define RECORD_WORDS 32

/* Two tiny NOR sectors (256 B each = 2 x 128 B v7 records) force rollover quickly. Bits can only change 1 -> 0. */
typedef struct {
    uint32_t mem[2][64];
    int budget, writes, erases, read_fail, erase_fail;
} Flash;
static int rd(void *ctx, unsigned bank, uint32_t off, uint32_t w[16]) {
    Flash *f=ctx; assert(bank<2 && off+64<=256 && off%64==0);
    if(f->read_fail) return 0;
    memcpy(w,&f->mem[bank][off/4],64); return 1;
}
static int erase(void *ctx, unsigned bank) {
    Flash *f=ctx; assert(bank<2); ++f->erases;
    if(f->erase_fail) { memset(&f->mem[bank][0],0xff,8U*sizeof(f->mem[bank][0])); return 0; }
    memset(f->mem[bank],0xff,256); return 1;
}
static int prog(void *ctx,unsigned bank,uint32_t off,uint32_t w) {
    Flash *f=ctx; uint32_t *p; assert(bank<2 && off<256 && off%4==0);
    p=&f->mem[bank][off/4]; assert((*p&w)==w);
    if(f->budget==0) { *p &= w|0x55555555U; return 0; }
    if(f->budget>0) --f->budget;
    *p &= w; ++f->writes; return 1;
}
static void reset(Flash *f) { memset(f,0,sizeof *f); memset(f->mem,0xff,sizeof f->mem); f->budget=-1; }
/* 与 Pid_Storage.c 相同的 IEEE CRC32，用来手工构造 v1 记录。 */
static uint32_t record_crc(const uint32_t *w) {
    uint32_t c=0xffffffffU; unsigned i,b,bit;
    for(i=0;i<14;i++) for(b=0;b<4;b++) {
        c ^= (w[i]>>(b*8))&255U;
        for(bit=0;bit<8;bit++) c=(c>>1)^((c&1U)?0xedb88320U:0U);
    }
    return ~c;
}
int main(void) {
    Flash f, baseline;
    CarParamsIO io={&f,256,rd,erase,prog};
    CarParams a, b, got;
    Car_Core car;
    int writes, erases, cut;
    CarParams_InitDefaults(&a);
    {
        assert(a.lap.lap1_ring_rpm == 450U && a.lap.lap2_ring_rpm == 420U);
        const int values[] = {250, 450, 1000};
        unsigned i;
        for (i = 0; i < 3; ++i) {
            int first = values[i], second = values[(i + 1) % 3];
            reset(&f);
            b = a;
            assert(CarParams_WriteIndex(&b, 38U, first));
            assert(CarParams_WriteIndex(&b, 53U, second));
            assert(CarParams_Save(&io, &b) == PARAMS_SAVED);
            assert(f.mem[0][1] == 17U);
            assert((f.mem[0][2] & 0xFFFFU) == 1U);
            assert(((f.mem[0][12] >> 12) & 63U) == (unsigned)first / 50U);
            assert(((f.mem[0][21] >> 12) & 63U) == (unsigned)second / 50U);
            assert(CarParams_Load(&io, &got) == 1);
            assert(CarParams_ReadIndex(&got, 38U) == first);
            assert(CarParams_ReadIndex(&got, 53U) == second);
            assert(got.lap.yellow_offset_cm == TRACK_YELLOW_OFFSET_DEFAULT_CM);
            assert(got.lap.gap_out_accel_x100 == TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
            assert(got.lap.ring_out_accel_x100 == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
            assert(got.lap.sudoku_entry_back_cm == TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM);
            assert(CarParams_Equal(&got, &b));
        }
    }
    a.gain[0][0]=1.25f; a.gain[0][1]=0.12f; a.gain[0][2]=0.03f;
    a.gain[1][0]=2.5f;  a.gain[1][1]=0.23f; a.gain[1][2]=0.04f;
    a.speed_pid[0][0]=1.25f; a.speed_pid[0][1]=0.12f; a.speed_pid[0][2]=0.03f;
    a.speed_pid[1][0]=1.25f; a.speed_pid[1][1]=0.12f; a.speed_pid[1][2]=0.03f;
    a.speed_pid[2][0]=1.25f; a.speed_pid[2][1]=0.12f; a.speed_pid[2][2]=0.03f;
    a.speed_pid[3][0]=1.25f; a.speed_pid[3][1]=0.12f; a.speed_pid[3][2]=0.03f;
    b=a; got=a;
    reset(&f);
    assert(CarParams_Load(&io,&got)==0 && CarParams_Equal(&got,&a));
    for(cut=0;cut<RECORD_WORDS;cut++) {
        reset(&f); f.budget=cut;
        assert(CarParams_Save(&io,&a)==PARAMS_ERROR);
        assert(CarParams_Load(&io,&got)==0); /* First save interrupted: retain defaults. */
    }
    reset(&f);
    assert(CarParams_Save(&io,&a)==PARAMS_SAVED);
    Car_Init(&car);
    assert(CarParams_Load(&io,&got)==1 && CarParams_Apply(&car,&got));
    CarParams_Capture(&car,&got);
    assert(CarParams_Equal(&a,&got));
    writes=f.writes; erases=f.erases;
    assert(CarParams_Save(&io,&a)==PARAMS_UNCHANGED && f.writes==writes && f.erases==erases);
    b.gain[1][2]=0.75f;
    baseline=f;
    for(cut=0;cut<=RECORD_WORDS;cut++) {
        f=baseline; f.budget=cut;
        (void)CarParams_Save(&io,&b);
        assert(CarParams_Load(&io,&got)==1);
        assert(CarParams_Equal(&got,cut<RECORD_WORDS ? &a : &b));
        f.budget=-1;
        assert(CarParams_Save(&io,&b)!=PARAMS_ERROR);
        assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&b));
    }
    f=baseline;
    assert(CarParams_Save(&io,&b)==PARAMS_SAVED);
    f.mem[0][32+4] ^= 1U; /* Bad CRC on 2nd v7 record: recover preceding complete record. */
    assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&a));
    reset(&f);
    for(cut=0;cut<4;cut++) { a.gain[0][0]=(float)cut; assert(CarParams_Save(&io,&a)==PARAMS_SAVED); }
    baseline=f; b=a; b.gain[1][0]=9;
    for(cut=0;cut<=RECORD_WORDS;cut++) {
        f=baseline; f.budget=cut;
        (void)CarParams_Save(&io,&b); /* Full sectors: erase only the old bank. */
        assert(CarParams_Load(&io,&got)==1);
        assert(CarParams_Equal(&got,cut<RECORD_WORDS ? &a : &b));
    }
    f=baseline; f.erase_fail=1;
    assert(CarParams_Save(&io,&b)==PARAMS_ERROR);
    assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&a));
    f=baseline; writes=f.writes;
    b.gain[0][0]=NAN; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    b.gain[0][0]=-1; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    b.gain[0][0]=INFINITY; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    b.gain[0][0]=1.0f; b.gain[0][1]=656; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    assert(f.writes==writes);
    Car_Init(&car); CarParams_Capture(&car,&got);
    assert(!CarParams_Apply(&car,&b));
    b=a; car.state=CAR_RUN; assert(!CarParams_Apply(&car,&b));
    f.read_fail=1; assert(CarParams_Load(&io,&got)==-1);
    assert(CarParams_Save(&io,&a)==PARAMS_ERROR);

    /* v5 记录必须完整往返角速度Kp/Ki/Kd、转向限幅、开关、全部 TrackNavParams 与分圈/数独配置。 */
    reset(&f);
    a.curve.curve_limit_milli=12500U; a.curve.omega_limit_milli=6500U;
    a.curve_enable=0U; a.yaw_enable=0U;
    a.yaw_kp=12.35f; a.yaw_ki=4.25f;
    a.nav.stanley_enable=0U; a.nav.vision_lag_ms=25U; a.nav.gyro_kd_x100=2400U;
    a.nav.k_psi_x100=620U; a.nav.k_y_x100=310U; a.nav.ff_gain_x100=90U;
    a.nav.vis_alpha_x100=35U; a.nav.v0_x100=30U; a.nav.ay_max_x100=1050U;
    a.nav.heading_kp_x100=400U; a.nav.gentle_speed_x100=100U; a.nav.sharp_speed_x100=70U;
    a.nav.gentle_thresh_x100=60U; a.nav.sharp_thresh_x100=150U;
    a.nav.curve_slow_enable=0U; a.nav.err_slow_pct=30U; a.nav.curve_min_outer_rpm=450U;
    a.nav.pure_stanley_enable=1U;
    a.lap.lap1_rpm=360U; a.lap.lap1_lookahead_px=145U;
    a.lap.lap1_ring_rpm=240U; a.lap.lap1_ring_lookahead_px=90U;
    a.lap.lap2_rpm=280U; a.lap.lap2_lookahead_px=115U;
    a.lap.lap2_ring_rpm=195U; a.lap.lap2_ring_lookahead_px=85U;
    a.lap.sudoku_rpm=110U; a.lap.sudoku_lookahead_px=95U;
    assert(CarParams_Save(&io,&a)==PARAMS_SAVED);
    assert(CarParams_Save(&io,&a)==PARAMS_UNCHANGED);
    assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&a));
    assert(got.curve.curve_limit_milli==12500U && got.curve.omega_limit_milli==6500U);
    assert(got.curve_enable==0U && got.yaw_enable==0U);
    assert(fabsf(got.yaw_kp-12.35f)<0.005f && fabsf(got.yaw_ki-4.25f)<0.005f);
    assert(got.nav.curve_slow_enable==0U && got.nav.err_slow_pct==30U && got.nav.curve_min_outer_rpm==450U);
    assert(got.nav.gentle_thresh_x100==60U && got.nav.sharp_thresh_x100==150U);
    assert(got.nav.pure_stanley_enable==1U);
    assert(memcmp(&got.nav,&a.nav,sizeof a.nav)==0);
    assert(memcmp(&got.lap,&a.lap,sizeof a.lap)==0);
    Car_Init(&car);
    assert(CarParams_Apply(&car,&got));
    assert(car.yaw_configured==1U && car.yaw_enable==0U &&
           fabsf(car.yaw_kp-12.35f)<0.005f && fabsf(car.yaw_ki-4.25f)<0.005f);
    {
        CarParams bad=a;
        bad.yaw_kp=-1.0f; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.yaw_ki=501.0f; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.ay_max_x100=920U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.ay_max_x100=520U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.gentle_speed_x100=10U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.sharp_speed_x100=301U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.gentle_thresh_x100=5U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.sharp_thresh_x100=305U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.gentle_thresh_x100=150U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID); /* 需缓弯<急弯 */
        bad=a; bad.nav.gentle_thresh_x100=62U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID); /* 0.05 步进 */
        bad=a; bad.nav.err_slow_pct=50U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.curve_min_outer_rpm=15U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.pure_stanley_enable=2U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.lap1_lookahead_px=0U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.lap1_lookahead_px=TRACK_LOOKAHEAD_MAX_PX + 1U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.sudoku_rpm=10U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.sudoku_entry_back_cm=3U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.sudoku_entry_back_cm=105U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
    }
    /* 去限幅后的宽范围预瞄（1..500 px）、无上限速度环/角度环/角速度环 Kp 以及
     * v7 全四态独立速度环/转向限幅、一二圈独立常态 PID/导航、一二圈独立环岛 PID 完整往返。 */
    {
        CarParams wide=a;
        wide.gain[0][0]=1200.5f;
        wide.gain[1][0]=1200.5f;
        wide.speed_pid[0][0]=1200.5f; wide.speed_pid[0][1]=0.95f; wide.speed_pid[0][2]=0.05f;
        wide.speed_pid[1][0]=320.25f; wide.speed_pid[1][1]=1.40f; wide.speed_pid[1][2]=0.15f;
        wide.speed_pid[2][0]=450.5f;  wide.speed_pid[2][1]=1.10f; wide.speed_pid[2][2]=0.20f;
        wide.speed_pid[3][0]=88.75f;  wide.speed_pid[3][1]=2.35f; wide.speed_pid[3][2]=0.30f;
        wide.curve.curve_limit_milli=12500U; wide.curve.omega_limit_milli=6500U;
        wide.curve_slot[0]=wide.curve;
        wide.curve_slot[1].curve_limit_milli=15500U; wide.curve_slot[1].omega_limit_milli=8200U;
        wide.curve_slot[2].curve_limit_milli=11000U; wide.curve_slot[2].omega_limit_milli=7400U;
        wide.curve_slot[3].curve_limit_milli=19000U; wide.curve_slot[3].omega_limit_milli=9800U;
        wide.yaw_kp=185.25f;
        wide.yaw_enable_lap2=0U;
        wide.yaw_kp_lap2=275.50f;
        wide.yaw_ki_lap2=6.75f;
        wide.nav.k_psi_x100=12000U;      /* 120.00 */
        wide.nav.heading_kp_x100=8500U;  /* 85.00 */
        wide.nav_lap2.stanley_enable=1U;
        wide.nav_lap2.vision_lag_ms=18U;
        wide.nav_lap2.gyro_kd_x100=3100U;
        wide.nav_lap2.k_psi_x100=9400U;
        wide.nav_lap2.heading_kp_x100=6200U;
        wide.nav_lap2.k_y_x100=420U;
        wide.nav_lap2.ff_gain_x100=115U;
        wide.nav_lap2.vis_alpha_x100=55U;
        wide.nav_lap2.v0_x100=20U;
        wide.nav_lap2.ay_max_x100=1250U;
        wide.nav_lap2.gentle_speed_x100=90U;
        wide.nav_lap2.sharp_speed_x100=60U;
        wide.nav_lap2.gentle_thresh_x100=85U;
        wide.nav_lap2.sharp_thresh_x100=190U;
        wide.nav_lap2.curve_slow_enable=1U;
        wide.nav_lap2.curve_min_outer_rpm=600U;
        wide.nav_lap2.err_slow_pct=60U;
        wide.nav_lap2.pure_stanley_enable=0U;
        wide.ring_lap[0].yaw_kp_x100=4125U;   /* 41.25 */
        wide.ring_lap[0].yaw_ki_x100=135U;    /* 1.35 */
        wide.ring_lap[0].gyro_kd_x100=1850U;  /* 18.50 */
        wide.ring_lap[0].k_psi_x100=6850U;    /* 68.50 */
        wide.ring_lap[0].k_y_x100=410U;       /* 4.10 */
        wide.ring_lap[1].yaw_kp_x100=52000U;  /* 520.00 (uncapped) */
        wide.ring_lap[1].yaw_ki_x100=285U;    /* 2.85 */
        wide.ring_lap[1].gyro_kd_x100=2900U;  /* 29.00 */
        wide.ring_lap[1].k_psi_x100=14500U;   /* 145.00 */
        wide.ring_lap[1].k_y_x100=720U;       /* 7.20 */
        wide.lap.lap1_lookahead_px=320U;
        wide.lap.lap1_ring_lookahead_px=20U;
        wide.lap.lap2_lookahead_px=450U;
        wide.lap.lap2_ring_lookahead_px=500U;
        wide.lap.sudoku_lookahead_px=5U;
        wide.lap.yellow_rpm=145U;
        wide.lap.yellow_offset_cm=31U;
        wide.lap.gap_out_accel_x100=120U;
        wide.lap.ring_out_accel_x100=150U;
        wide.lap.sudoku_entry_back_cm=75U;
        assert(CarParams_Save(&io,&wide)==PARAMS_SAVED);
        assert(CarParams_Save(&io,&wide)==PARAMS_UNCHANGED);
        assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&wide));
        assert(got.lap.yellow_rpm==145U && got.lap.yellow_offset_cm==31U && got.lap.gap_out_accel_x100==120U && got.lap.ring_out_accel_x100==150U);
        assert(got.lap.sudoku_entry_back_cm==75U);
        assert(fabsf(got.gain[0][0]-1200.5f)<0.15f && fabsf(got.gain[1][0]-1200.5f)<0.15f);
        assert(fabsf(got.speed_pid[1][0]-320.25f)<0.02f && fabsf(got.speed_pid[1][1]-1.40f)<0.01f && fabsf(got.speed_pid[1][2]-0.15f)<0.01f);
        assert(fabsf(got.speed_pid[2][0]-450.5f)<0.15f && fabsf(got.speed_pid[2][1]-1.10f)<0.01f && fabsf(got.speed_pid[2][2]-0.20f)<0.01f);
        assert(fabsf(got.speed_pid[3][0]-88.75f)<0.02f && fabsf(got.speed_pid[3][1]-2.35f)<0.01f && fabsf(got.speed_pid[3][2]-0.30f)<0.01f);
        assert(got.curve_slot[1].curve_limit_milli==15500U && got.curve_slot[1].omega_limit_milli==8200U);
        assert(got.curve_slot[2].curve_limit_milli==11000U && got.curve_slot[2].omega_limit_milli==7400U);
        assert(got.curve_slot[3].curve_limit_milli==19000U && got.curve_slot[3].omega_limit_milli==9800U);
        assert(fabsf(got.yaw_kp-185.25f)<0.02f);
        assert(got.yaw_enable_lap2==0U && fabsf(got.yaw_kp_lap2-275.50f)<0.02f && fabsf(got.yaw_ki_lap2-6.75f)<0.01f);
        assert(got.nav.k_psi_x100==12000U && got.nav.heading_kp_x100==8500U);
        assert(memcmp(&got.nav_lap2,&wide.nav_lap2,sizeof wide.nav_lap2)==0);
        assert(got.ring_lap[0].yaw_kp_x100==4125U && got.ring_lap[0].yaw_ki_x100==135U &&
               got.ring_lap[0].gyro_kd_x100==1850U && got.ring_lap[0].k_psi_x100==6850U &&
               got.ring_lap[0].k_y_x100==410U);
        assert(got.ring_lap[1].yaw_kp_x100==52000U && got.ring_lap[1].yaw_ki_x100==285U &&
               got.ring_lap[1].gyro_kd_x100==2900U && got.ring_lap[1].k_psi_x100==14500U &&
               got.ring_lap[1].k_y_x100==720U);
        assert(memcmp(&got.lap,&wide.lap,sizeof wide.lap)==0);
        Car_Init(&car);
        assert(CarParams_Apply(&car,&got));
        assert(fabsf(car.pid_speed[0].kp-1200.5f)<0.15f && fabsf(car.yaw_kp-185.25f)<0.02f);
    }
    a.curve_enable=1U; a.yaw_enable=1U;
    a.yaw_kp=TRACK_YAW_KP; a.yaw_ki=TRACK_YAW_KI;
    Track_NavDefaults(&a.nav);
    Track_LapDefaults(&a.lap);

    /* v6 旧记录（64 字节单块，count=10 + yellow_rpm）仍可无损加载，二圈与四态无缝继承，再次保存自动升迁至 v7 128 字节。 */
    {
        uint32_t r[16]; unsigned i;
        memset(r, 0xff, sizeof r);
        r[0] = 0x50494431U; r[1] = 6U; r[2] = 96U;
        r[3] = 10U | (((uint32_t)((150U - TRACK_MIN_RPM) / 5U) + 1U) << 8);
        r[4] = 1500U | (120U << 16);   /* L: Kp=15.00, Ki=1.20 */
        r[5] = 25U   | (1500U << 16);  /* L Kd=0.25, R Kp=15.00 */
        r[6] = 120U  | (25U << 16);    /* R Ki=1.20, Kd=0.25 */
        r[7] = ((300U - TRACK_MIN_RPM) / 5U) | (150U << 8) | (((220U - TRACK_MIN_RPM) / 5U) << 17) | ((90U & 0x7FU) << 25);
        r[8] = ((260U - TRACK_MIN_RPM) / 5U) | (120U << 8) | (((190U - TRACK_MIN_RPM) / 5U) << 17) | ((80U & 0x7FU) << 25);
        r[9] = ((100U - TRACK_MIN_RPM) / 5U) | (100U << 8) | (9U << 21) | (20U << 26); /* vis_alpha=45, ff_gain=100 */
        r[10] = 1400U | (350U << 16);  /* yaw_kp=14.00, yaw_ki=3.50 */
        r[11] = 40U | (55U << 11) | (15U << 22) | (1U << 30) | (1U << 31); /* Kpsi=4.00, hdg=5.50, Kd=15.00, yaw_en=1, stanley=1 */
        r[12] = 20U | (5U << 7) | (18U << 12) | (28U << 18) | (5U << 27);  /* lag=20, v0=0.25, ay=1.80, Ky=2.80, min_v=0.45 */
        r[13] = 140U | (75U << 8) | (45U << 16) | (20U << 23);             /* kappa=14.0, omega=7.5, decel=4.5, accel=2.0 */
        r[14] = record_crc(r); r[15] = 0x434F4D54U;
        reset(&f);
        for (i = 0U; i < 16U; ++i) f.mem[0][i] = r[i];
        assert(CarParams_Load(&io, &got) == 1);
        assert(got.lap.yellow_rpm == 150U && got.lap.lap1_ring_rpm == 220U && got.lap.lap2_ring_rpm == 190U);
        assert(got.lap.yellow_offset_cm == TRACK_YELLOW_OFFSET_DEFAULT_CM);
        assert(got.lap.gap_out_accel_x100 == TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
        assert(got.lap.ring_out_accel_x100 == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
        assert(got.lap.sudoku_entry_back_cm == TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM);
        assert(fabsf(got.gain[0][0] - 15.0f) < 0.01f && fabsf(got.speed_pid[2][0] - 15.0f) < 0.01f);
        assert(fabsf(got.yaw_kp - 14.0f) < 0.01f && fabsf(got.yaw_kp_lap2 - 14.0f) < 0.01f);
        assert(got.curve_slot[3].curve_limit_milli == 14000U && got.curve_slot[3].omega_limit_milli == 7500U);
        /* 在保留 64 字节旧 v6 记录之后追加保存 v7 128 字节记录（off=64..191），序号递增至 97。 */
        got.ring_lap[1].yaw_kp_x100 = 3300U;
        assert(CarParams_Save(&io, &got) == PARAMS_SAVED);
        assert(CarParams_Load(&io, &b) == 1 && b.ring_lap[1].yaw_kp_x100 == 3300U && CarParams_Equal(&b, &got));
        /* v7 gap_rpm 掉电保存往返验证（0=随圈速 与 235 rpm）。 */
        assert(b.lap.gap_rpm == 0U);
        got.lap.gap_rpm = 235U;
        assert(!CarParams_Equal(&b, &got));
        assert(CarParams_Save(&io, &got) == PARAMS_SAVED);
        assert(CarParams_Load(&io, &b) == 1 && b.lap.gap_rpm == 235U && CarParams_Equal(&b, &got));
        got.lap.gap_rpm = 0U;
        assert(CarParams_Save(&io, &got) == PARAMS_SAVED);
        assert(CarParams_Load(&io, &b) == 1 && b.lap.gap_rpm == 0U && CarParams_Equal(&b, &got));
        /* v7 扩展：外轮增速/内轮减速差速系数 + 常态/环岛大范围 Kd（最高 10000.00）掉电往返。 */
        got.lap.diff_out_pct = 46U;
        got.lap.diff_in_pct  = 154U;
        got.nav.gyro_kd_x100 = 250000U;        /* 2500.00 */
        got.nav_lap2.gyro_kd_x100 = 1000000U;  /* 10000.00 */
        got.ring_lap[0].gyro_kd_x100 = 350000U;/* 3500.00 */
        got.ring_lap[1].gyro_kd_x100 = 1000000U;/* 10000.00 */
        assert(!CarParams_Equal(&b, &got));
        assert(CarParams_Save(&io, &got) == PARAMS_SAVED);
        assert(CarParams_Load(&io, &b) == 1 && CarParams_Equal(&b, &got));
        assert(b.lap.diff_out_pct == 46U && b.lap.diff_in_pct == 154U);
        assert(b.nav.gyro_kd_x100 == 250000U && b.nav_lap2.gyro_kd_x100 == 1000000U);
        assert(b.ring_lap[0].gyro_kd_x100 == 350000U && b.ring_lap[1].gyro_kd_x100 == 1000000U);
    }

    /* v3 记录（count=10）仍可加载：旧开关/限幅生效，新增角速度与导航字段回退默认。 */
    {
        uint32_t r[16]; unsigned i;
        CarParams old; TrackCurveParams def; TrackNavParams def_nav;
        memset(&old,0,sizeof old);
        Track_CurveDefaults(&def);
        Track_NavDefaults(&def_nav);
        old.gain[0][0]=1.1f;
        memset(r,0xff,sizeof r);
        r[0]=0x50494431U; r[1]=3U; r[2]=97U; r[3]=10U;
        memcpy(r+4,old.gain,sizeof old.gain);
        r[10]=(uint32_t)def.tau_straight_ms | ((uint32_t)def.tau_medium_ms<<16);
        r[11]=(uint32_t)def.tau_sharp_ms | ((uint32_t)def.kappa1_milli<<16);
        r[12]=(uint32_t)def.kappa2_milli | ((uint32_t)def.rate_milli<<16);
        r[13]=(125U<<8) | (65U<<16); /* curve_enable=0, yaw_enable=0, 12.5/m, 6.5 rad/s */
        r[14]=record_crc(r); r[15]=0x434F4D54U;
        reset(&f);
        for(i=0;i<16;i++) f.mem[0][i]=r[i];
        assert(CarParams_Load(&io,&got)==1);
        assert(got.curve_enable==0U && got.yaw_enable==0U);
        assert(got.curve.curve_limit_milli==12500U && got.curve.omega_limit_milli==6500U);
        assert(fabsf(got.yaw_kp-TRACK_YAW_KP)<0.001f && fabsf(got.yaw_ki-TRACK_YAW_KI)<0.001f);
        assert(memcmp(&got.nav,&def_nav,sizeof def_nav)==0);
    }

    /* v2 记录（count=9）仍可加载：曲率参数生效，开关和限幅回退默认。 */
    {
        uint32_t r[16]; unsigned i;
        CarParams old; TrackCurveParams def;
        memset(&old,0,sizeof old);
        Track_CurveDefaults(&def);
        old.gain[0][1]=0.4f;
        memset(r,0xff,sizeof r);
        r[0]=0x50494431U; r[1]=2U; r[2]=98U; r[3]=9U;
        memcpy(r+4,old.gain,sizeof old.gain);
        r[10]=(uint32_t)def.tau_straight_ms | ((uint32_t)def.tau_medium_ms<<16);
        r[11]=(uint32_t)def.tau_sharp_ms | ((uint32_t)def.kappa1_milli<<16);
        r[12]=(uint32_t)def.kappa2_milli | ((uint32_t)def.rate_milli<<16);
        r[13]=0xffffffffU;
        r[14]=record_crc(r); r[15]=0x434F4D54U;
        reset(&f);
        for(i=0;i<16;i++) f.mem[0][i]=r[i];
        assert(CarParams_Load(&io,&got)==1);
        assert(got.gain[0][1]==0.4f);
        assert(memcmp(&got.curve,&def,sizeof def)==0);
        assert(got.curve_enable==1U && got.yaw_enable==1U);
    }

    /* v1 记录（count=6）仍可加载：增益生效，曲率参数回退默认。 */
    {
        uint32_t r[16]; unsigned i;
        CarParams old; TrackCurveParams def;
        memset(&old,0,sizeof old);
        Track_CurveDefaults(&def);
        old.gain[0][0]=1.5f; old.gain[1][2]=0.25f;
        memset(r,0xff,sizeof r);
        r[0]=0x50494431U; r[1]=1U; r[2]=99U; r[3]=6U;
        memcpy(r+4,old.gain,sizeof old.gain);
        r[14]=record_crc(r); r[15]=0x434F4D54U;
        reset(&f);
        for(i=0;i<16;i++) f.mem[0][i]=r[i];
        assert(CarParams_Load(&io,&got)==1);
        assert(got.gain[0][0]==1.5f && got.gain[1][2]==0.25f);
        assert(memcmp(&got.curve,&def,sizeof def)==0);
        assert(got.curve_enable==1U && got.yaw_enable==1U);
    }
    /* 蓝牙逐项索引：默认值读取、写入边界、legacy 同步与 Flash v7 扩展项。 */
    {
        CarParams idx;
        CarParams_InitDefaults(&idx);
        assert(CarParams_ReadIndex(&idx, 0U) == (int32_t)idx.lap.lap1_rpm);
        assert(CarParams_ReadIndex(&idx, 10U) == (int32_t)idx.lap.yellow_rpm);
        assert(CarParams_ReadIndex(&idx, 79U) == (int32_t)idx.lap.gap_rpm);
        assert(CarParams_ReadIndex(&idx, 80U) == (int32_t)idx.lap.diff_out_pct);
        assert(CarParams_ReadIndex(&idx, 81U) == (int32_t)idx.lap.diff_in_pct);
        assert(CarParams_ReadIndex(&idx, 89U) == (int32_t)TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
        assert(CarParams_ReadIndex(&idx, 90U) == (int32_t)TRACK_RING_OUT_ACCEL_DEFAULT_X100);
        assert(CarParams_ReadIndex(&idx, 91U) == (int32_t)TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM);

        /* 速度 PID 槽0 写入同步 legacy gain；槽1 不影响 legacy。 */
        assert(CarParams_WriteIndex(&idx, 11U, 125));
        assert(idx.speed_pid[0][0] == 1.25f && idx.gain[0][0] == 1.25f && idx.gain[1][0] == 1.25f);
        assert(CarParams_ReadIndex(&idx, 11U) == 125);
        assert(CarParams_WriteIndex(&idx, 14U, 200));
        assert(idx.speed_pid[1][0] == 2.0f && idx.gain[0][0] == 1.25f);

        /* 陀螺 Kd 上限提升到 10000.00（×100 编码）。 */
        assert(CarParams_WriteIndex(&idx, 26U, 1000000));
        assert(idx.nav.gyro_kd_x100 == 1000000U);
        assert(!CarParams_WriteIndex(&idx, 26U, 1000001));

        /* 差速扩展项：两侧不能同时为 0。 */
        assert(CarParams_WriteIndex(&idx, 80U, 0));
        assert(!CarParams_WriteIndex(&idx, 81U, 0));
        assert(CarParams_WriteIndex(&idx, 81U, 150));
        assert(CarParams_WriteIndex(&idx, 80U, 100));
        assert(CarParams_WriteIndex(&idx, 81U, 0));
        assert(!CarParams_WriteIndex(&idx, 80U, 201));

        /* gap_rpm：0=随圈速，否则 20..900。 */
        assert(CarParams_WriteIndex(&idx, 79U, 0));
        assert(!CarParams_WriteIndex(&idx, 79U, 10));
        assert(CarParams_WriteIndex(&idx, 79U, 240));
        assert(!CarParams_WriteIndex(&idx, 79U, 901));
        /* 侧向加速度上限（导航子项7，一圈索引38/二圈索引53）：2.50..25.00，步进0.50。 */
        assert(CarParams_ReadIndex(&idx, 38U) == (int32_t)(TRACK_LAT_ACCEL_DEFAULT_MPS2 * 100.0f + 0.5f));
        assert(CarParams_WriteIndex(&idx, 38U, 1350));
        assert(idx.nav.ay_max_x100 == 1350U && CarParams_ReadIndex(&idx, 38U) == 1350);
        assert(CarParams_WriteIndex(&idx, 53U, 600));
        assert(idx.nav_lap2.ay_max_x100 == 600U && CarParams_ReadIndex(&idx, 53U) == 600);
        assert(!CarParams_WriteIndex(&idx, 38U, 200));
        assert(!CarParams_WriteIndex(&idx, 38U, 2550));
        assert(!CarParams_WriteIndex(&idx, 38U, 525));

        /* 曲率阈值索引 84-87：0.05 步进、缓弯<急弯，越界与跨越拒绝。 */
        assert(CarParams_ReadIndex(&idx, 84U) == (int32_t)TRACK_BAND_GENTLE_DEFAULT_X100);
        assert(CarParams_ReadIndex(&idx, 85U) == (int32_t)TRACK_BAND_SHARP_DEFAULT_X100);
        assert(CarParams_ReadIndex(&idx, 86U) == (int32_t)TRACK_BAND_GENTLE_DEFAULT_X100);
        assert(CarParams_ReadIndex(&idx, 87U) == (int32_t)TRACK_BAND_SHARP_DEFAULT_X100);
        assert(CarParams_WriteIndex(&idx, 84U, 60));
        assert(CarParams_WriteIndex(&idx, 85U, 150));
        assert(idx.nav.gentle_thresh_x100 == 60U && idx.nav.sharp_thresh_x100 == 150U);
        assert(CarParams_WriteIndex(&idx, 86U, 75));
        assert(CarParams_WriteIndex(&idx, 87U, 200));
        assert(idx.nav_lap2.gentle_thresh_x100 == 75U && idx.nav_lap2.sharp_thresh_x100 == 200U);
        assert(!CarParams_WriteIndex(&idx, 84U, 0));
        assert(!CarParams_WriteIndex(&idx, 84U, 62));
        assert(!CarParams_WriteIndex(&idx, 85U, 55)); /* 不能 <= 缓弯 */
        assert(!CarParams_WriteIndex(&idx, 87U, 70)); /* 不能 <= 二圈缓弯 */
        /* 黄障偏移索引 88：默认 23 cm，范围 15..35 cm。 */
        assert(CarParams_ReadIndex(&idx, 88U) == (int32_t)TRACK_YELLOW_OFFSET_DEFAULT_CM);
        assert(CarParams_WriteIndex(&idx, 88U, 15));
        assert(idx.lap.yellow_offset_cm == 15U && CarParams_ReadIndex(&idx, 88U) == 15);
        assert(CarParams_WriteIndex(&idx, 88U, 35));
        assert(idx.lap.yellow_offset_cm == 35U);
        assert(!CarParams_WriteIndex(&idx, 88U, 14));
        assert(!CarParams_WriteIndex(&idx, 88U, 36));
        assert(!CarParams_WriteIndex(&idx, 88U, 0));
        /* 出断加速上限索引 89：0.20..2.00 m/s² ×100，步进 10。 */
        assert(CarParams_WriteIndex(&idx, 89U, 20));
        assert(idx.lap.gap_out_accel_x100 == 20U && CarParams_ReadIndex(&idx, 89U) == 20);
        assert(CarParams_WriteIndex(&idx, 89U, 200));
        assert(idx.lap.gap_out_accel_x100 == 200U);
        assert(!CarParams_WriteIndex(&idx, 89U, 19));
        assert(!CarParams_WriteIndex(&idx, 89U, 205));
        assert(!CarParams_WriteIndex(&idx, 89U, 65));
        assert(!CarParams_WriteIndex(&idx, 89U, 0));
        /* 出环加速上限索引 90：同样 0.20..2.00 m/s² ×100，步进 10。 */
        assert(CarParams_WriteIndex(&idx, 90U, 20));
        assert(idx.lap.ring_out_accel_x100 == 20U && CarParams_ReadIndex(&idx, 90U) == 20);
        assert(CarParams_WriteIndex(&idx, 90U, 200));
        assert(idx.lap.ring_out_accel_x100 == 200U);
        assert(!CarParams_WriteIndex(&idx, 90U, 19));
        assert(!CarParams_WriteIndex(&idx, 90U, 205));
        assert(!CarParams_WriteIndex(&idx, 90U, 65));
        assert(!CarParams_WriteIndex(&idx, 90U, 0));
        /* 数独初退距离索引 91：0..100 cm 步进 5，0 合法表示不后退。 */
        assert(CarParams_WriteIndex(&idx, 91U, 0));
        assert(idx.lap.sudoku_entry_back_cm == 0U && CarParams_ReadIndex(&idx, 91U) == 0);
        assert(CarParams_WriteIndex(&idx, 91U, 100));
        assert(idx.lap.sudoku_entry_back_cm == 100U);
        assert(!CarParams_WriteIndex(&idx, 91U, 105));
        assert(!CarParams_WriteIndex(&idx, 91U, 3));
        assert(!CarParams_WriteIndex(&idx, 91U, -5));
    }

    puts("PASS PID reboot, both wheels, switches/limits, unchanged, corrupt records, interrupted writes/erase, rollover, v1/v2/v3 records and BT index read/write");
    return 0;
}
