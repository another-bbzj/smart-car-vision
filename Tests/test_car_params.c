#include "Pid_Storage.h"
#include "Proto_Bluetooth.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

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
    if(f->erase_fail) { memset(f->mem[bank],0xff,32); return 0; }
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
                 {80U,40U,20U,500U,1500U,30000U}}, b=a, got=a;
    Car_Core car;
    int writes, erases, cut;
    reset(&f);
    assert(CarParams_Load(&io,&got)==0 && CarParams_Equal(&got,&a));
    for(cut=0;cut<15;cut++) {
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
    for(cut=0;cut<16;cut++) {
        f=baseline; f.budget=cut;
        (void)CarParams_Save(&io,&b);
        assert(CarParams_Load(&io,&got)==1);
        assert(CarParams_Equal(&got,cut<15 ? &a : &b));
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
    for(cut=0;cut<16;cut++) {
        f=baseline; f.budget=cut;
        (void)CarParams_Save(&io,&b); /* Full sectors: erase only the old bank. */
        assert(CarParams_Load(&io,&got)==1);
        assert(CarParams_Equal(&got,cut<15 ? &a : &b));
    }
    f=baseline; f.erase_fail=1;
    assert(CarParams_Save(&io,&b)==PARAMS_ERROR);
    assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&a));
    f=baseline; writes=f.writes;
    b.gain[0][0]=NAN; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    b.gain[0][0]=-1; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    b.gain[0][0]=INFINITY; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    b.gain[0][0]=656; assert(CarParams_Save(&io,&b)==PARAMS_INVALID);
    assert(f.writes==writes);
    Car_Init(&car); CarParams_Capture(&car,&got);
    assert(!CarParams_Apply(&car,&b));
    b=a; car.state=CAR_RUN; assert(!CarParams_Apply(&car,&b));
    f.read_fail=1; assert(CarParams_Load(&io,&got)==-1);
    assert(CarParams_Save(&io,&a)==PARAMS_ERROR);

    /* v2 记录必须完整往返曲率滤波参数。 */
    reset(&f);
    a.curve.tau_medium_ms=55U; a.curve.tau_sharp_ms=25U;
    a.curve.kappa1_milli=600U; a.curve.kappa2_milli=1800U; a.curve.rate_milli=40000U;
    assert(CarParams_Save(&io,&a)==PARAMS_SAVED);
    assert(CarParams_Load(&io,&got)==1 && CarParams_Equal(&got,&a));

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
    }
    puts("PASS PID reboot, both wheels, unchanged, corrupt records, interrupted writes/erase, rollover and v1/v2 records");
    return 0;
}
