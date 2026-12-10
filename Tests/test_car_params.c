#include "Pid_Storage.h"
#include "Proto_Bluetooth.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 一条记录固定写 16 个字，最后写 commit；预算恰好等于字数时整条记录有效。 */
#define RECORD_WORDS 16

/* Two tiny NOR sectors force rollover quickly. Bits can only change 1 -> 0. */
typedef struct {
    uint32_t mem[2][32];
    int budget, writes, erases, read_fail, erase_fail;
} Flash;
static int rd(void *ctx, unsigned bank, uint32_t off, uint32_t w[16]) {
    Flash *f=ctx; assert(bank<2 && off+64<=128 && off%64==0);
    if(f->read_fail) return 0;
    memcpy(w,&f->mem[bank][off/4],64); return 1;
}
static int erase(void *ctx, unsigned bank) {
    Flash *f=ctx; assert(bank<2); ++f->erases;
    if(f->erase_fail) { memset(&f->mem[bank][0],0xff,8U*sizeof(f->mem[bank][0])); return 0; }
    memset(f->mem[bank],0xff,128); return 1;
}
static int prog(void *ctx,unsigned bank,uint32_t off,uint32_t w) {
    Flash *f=ctx; uint32_t *p; assert(bank<2 && off<128 && off%4==0);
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
    CarParamsIO io={&f,128,rd,erase,prog};
    CarParams a={{{1.25f,0.12f,0.03f},{2.5f,0.23f,0.04f}},
                 {80U,40U,20U,500U,1500U,30000U,TRACK_CURVE_LIMIT_MILLI,TRACK_YAW_COMMAND_LIMIT_MILLI},
                 1U, 1U, TRACK_YAW_KP, TRACK_YAW_KI, {0}, {0}}, b, got;
    Car_Core car;
    int writes, erases, cut;
    Track_NavDefaults(&a.nav);
    Track_LapDefaults(&a.lap);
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
    f.mem[0][16+4] ^= 1U; /* Bad CRC: recover preceding complete record. */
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
    a.nav.vis_alpha_x100=35U; a.nav.v0_x100=30U; a.nav.ay_max_x100=180U;
    a.nav.heading_kp_x100=400U; a.nav.decel_x100=550U; a.nav.accel_x100=150U;
    a.nav.curve_slow_enable=0U; a.nav.err_slow_pct=30U; a.nav.curve_min_v_x100=45U;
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
    assert(got.nav.curve_slow_enable==0U && got.nav.err_slow_pct==30U && got.nav.curve_min_v_x100==45U);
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
        bad=a; bad.nav.ay_max_x100=900U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.err_slow_pct=50U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.curve_min_v_x100=15U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.nav.pure_stanley_enable=2U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.lap1_lookahead_px=0U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.lap1_lookahead_px=TRACK_LOOKAHEAD_MAX_PX + 1U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
        bad=a; bad.lap.sudoku_rpm=10U; assert(CarParams_Save(&io,&bad)==PARAMS_INVALID);
    }
    /* 去限幅后的宽范围预瞄（1..500 px）与无上限速度环/角度环/角速度环 Kp 必须完整往返 Flash v6。 */
    {
        CarParams wide=a;
        wide.gain[0][0]=1200.5f;
        wide.gain[1][0]=1200.5f;
        wide.yaw_kp=185.25f;
        wide.nav.k_psi_x100=12000U;      /* 120.00 */
        wide.nav.heading_kp_x100=8500U;  /* 85.00 */
        wide.lap.lap1_lookahead_px=320U;
        wide.lap.lap1_ring_lookahead_px=20U;
        wide.lap.lap2_lookahead_px=450U;
        wide.lap.lap2_ring_lookahead_px=500U;
        wide.lap.sudoku_lookahead_px=5U;
        wide.lap.yellow_rpm=145U;
        assert(CarParams_Save(&io,&wide)==PARAMS_SAVED);
        assert(CarParams_Save(&io,&wide)==PARAMS_UNCHANGED);
        assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&wide));
        assert(got.lap.yellow_rpm==145U);
        assert(fabsf(got.gain[0][0]-1200.5f)<0.15f && fabsf(got.gain[1][0]-1200.5f)<0.15f);
        assert(fabsf(got.yaw_kp-185.25f)<0.02f);
        assert(got.nav.k_psi_x100==12000U && got.nav.heading_kp_x100==8500U);
        assert(memcmp(&got.lap,&wide.lap,sizeof wide.lap)==0);
        Car_Init(&car);
        assert(CarParams_Apply(&car,&got));
        assert(fabsf(car.pid_speed[0].kp-1200.5f)<0.15f && fabsf(car.yaw_kp-185.25f)<0.02f);
    }
    a.curve_enable=1U; a.yaw_enable=1U;
    a.yaw_kp=TRACK_YAW_KP; a.yaw_ki=TRACK_YAW_KI;
    Track_NavDefaults(&a.nav);
    Track_LapDefaults(&a.lap);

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
        memset(f.mem[0],0xff,sizeof f.mem[0]);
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
        memset(f.mem[0],0xff,sizeof f.mem[0]);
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
        memset(f.mem[0],0xff,sizeof f.mem[0]);
        for(i=0;i<16;i++) f.mem[0][i]=r[i];
        assert(CarParams_Load(&io,&got)==1);
        assert(got.gain[0][0]==1.5f && got.gain[1][2]==0.25f);
        assert(memcmp(&got.curve,&def,sizeof def)==0);
        assert(got.curve_enable==1U && got.yaw_enable==1U);
    }
    puts("PASS PID reboot, both wheels, switches/limits, unchanged, corrupt records, interrupted writes/erase, rollover and v1/v2/v3 records");
    return 0;
}
