#include "Proto_Vision.h"
#include "Proto_VisionStatus.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* 主机测试只编译 Tools/check_car.ps1 列出的源文件；把纯编码器直接包含进来，
 * 让 STATUS 黄金向量在现有视觉测试里执行，不改变测试构建脚本。 */
#include "Proto_VisionStatus.c"

static unsigned make_frame_v(uint8_t version, uint8_t *f, uint8_t type, uint16_t seq,
                             uint32_t session, uint16_t age, const uint8_t *data, unsigned len)
{
    unsigned i; uint16_t crc=0xffff;
    f[0]=0xa5;f[1]=0x5a;f[2]=version;f[3]=type;f[4]=0;f[5]=(uint8_t)len;
    f[6]=(uint8_t)(seq>>8);f[7]=(uint8_t)seq;
    f[8]=(uint8_t)(session>>24);f[9]=(uint8_t)(session>>16);
    f[10]=(uint8_t)(session>>8);f[11]=(uint8_t)session;
    f[12]=(uint8_t)(age>>8);f[13]=(uint8_t)age;
    if(len)memcpy(f+14,data,len);
    for(i=2;i<14+len;i++)crc=CarVision_Crc16(crc,f[i]);
    f[14+len]=(uint8_t)(crc>>8);f[15+len]=(uint8_t)crc;
    return len+16;
}
static unsigned make_frame(uint8_t *f, uint8_t type, uint16_t seq, uint32_t session,
                           uint16_t age, const uint8_t *data, unsigned len)
{
    return make_frame_v(1,f,type,seq,session,age,data,len);
}
static void feed(CarVision *v, const uint8_t *f, unsigned n, uint32_t t, uint8_t stopped)
{unsigned i;for(i=0;i<n;i++)CarVision_Feed(v,f[i],t,stopped);}

static void test_hello_recovery(void)
{
    const uint32_t session = 123;
    const uint8_t data[16] = {0,0,0,0,0,0,0,0,0,0,0,255,0,0,0,0};
    const uint8_t cells[10] = {0,1,2,3,4,5,6,1,2,3};
    uint8_t hello[VIS_MAX_FRAME], track[VIS_MAX_FRAME], tile[VIS_MAX_FRAME];
    unsigned hello_len = make_frame(hello,0,0,session,0,NULL,0);
    unsigned track_len = make_frame(track,1,45,session,0,data,sizeof data);
    unsigned tile_len = make_frame(tile,2,46,session,0,cells,sizeof cells);
    CarVision vision;
    CarVisionObservation observation;
    CarVisionTile saved_tile;

    CarVision_Init(&vision);
    feed(&vision,hello,hello_len,100,1);
    feed(&vision,track,track_len,120,1);
    feed(&vision,tile,tile_len,130,1);
    feed(&vision,hello,hello_len,140,1);
    feed(&vision,hello,hello_len,150,0);
    assert(vision.accepted_frames == 3 && vision.rejected_frames == 0);
    assert(vision.last_sequence == 46 && CarVision_GetObservation(&vision,150,&observation));
    assert(observation.received_ms == 120 && CarVision_GetTile(&vision,0,150,&saved_tile));

    /* The sender keeps its session and sequence when only the STM32 resets. */
    CarVision_Init(&vision);
    feed(&vision,track,track_len,200,1);
    assert(!CarVision_GetObservation(&vision,200,&observation));
    feed(&vision,hello,hello_len,210,0);
    assert(!vision.session_valid);
    feed(&vision,hello,hello_len,220,1);
    feed(&vision,track,track_len,230,1);
    assert(CarVision_GetObservation(&vision,230,&observation));
    assert(observation.session == session && observation.sequence == 45);
}

static void test_link_alive(void)
{
    const uint8_t data[16] = {0};
    const uint8_t camera[1] = {1};
    uint8_t hello[VIS_MAX_FRAME], status[VIS_MAX_FRAME], track[VIS_MAX_FRAME];
    CarVision v;
    unsigned n;

    CarVision_Init(&v);
    assert(!CarVision_LinkAlive(&v, 0U));

    /* HELLO 也是合法帧：即使还没收到状态/道路帧，也能证明香橙派在线。 */
    n = make_frame(hello,0,0,42,0,NULL,0);
    feed(&v,hello,n,100U,1);
    assert(CarVision_LinkAlive(&v,100U));
    assert(CarVision_LinkAlive(&v,100U+VIS_LINK_TIMEOUT_MS));
    assert(!CarVision_LinkAlive(&v,101U+VIS_LINK_TIMEOUT_MS));

    /* 状态帧不要求比赛会话，同样刷新链路时间戳。 */
    n = make_frame(status,3,0,42,0,camera,1);
    feed(&v,status,n,3000U,0);
    assert(CarVision_LinkAlive(&v,3000U));
    assert(!CarVision_LinkAlive(&v,3001U+VIS_LINK_TIMEOUT_MS));

    /* 会话不符被业务层拒绝，但 CRC 正确仍证明链路在线。 */
    n = make_frame(track,1,9,43,0,data,16);
    feed(&v,track,n,5000U,0);
    assert(CarVision_LinkAlive(&v,5000U));

    /* 单次串口异常只丢半帧；链路保留到 1.5 s 超时才判离线。 */
    CarVision_Invalidate(&v);
    assert(CarVision_LinkAlive(&v,5000U));
    assert(!CarVision_LinkAlive(&v,5001U+VIS_LINK_TIMEOUT_MS));
    n = make_frame(status,3,0,42,0,camera,1);
    feed(&v,status,n,5100U,0);
    assert(CarVision_LinkAlive(&v,5100U));
}

static void test_hello_golden(void)
{
    static const uint8_t golden[16] = {
        0xA5,0x5A,0x01,0x00,0x00,0x00,0x00,0x00,
        0x11,0x22,0x33,0x44,0x00,0x00,0xE2,0xC7
    };
    uint8_t f[VIS_MAX_FRAME];
    unsigned n = make_frame(f, 0, 0, 0x11223344U, 0, NULL, 0);

    assert(n == sizeof golden);
    assert(memcmp(f, golden, sizeof golden) == 0);
}

static void test_tile_age_exempt(void)
{
    /* TYPE=2 不受 200 ms 年龄限制；TYPE=1 仍然受限制。 */
    const uint32_t session = 123;
    const uint8_t cells[10] = {0,1,2,3,4,5,6,1,2,3};
    const uint8_t data[16] = {0};
    uint8_t hello[VIS_MAX_FRAME], tile[VIS_MAX_FRAME], track[VIS_MAX_FRAME];
    CarVision v;
    CarVisionTile saved;
    CarVisionObservation obs;
    unsigned n;

    CarVision_Init(&v);
    n = make_frame(hello,0,0,session,0,NULL,0); feed(&v,hello,n,10,1);
    n = make_frame(tile,2,1,session,500,cells,sizeof cells); feed(&v,tile,n,20,1);
    assert(CarVision_GetTile(&v,0,20,&saved));
    assert(saved.cells[0] == 1 && saved.cells[8] == 3);
    n = make_frame(track,1,2,session,500,data,sizeof data); feed(&v,track,n,30,1);
    assert(v.last_reject == VISION_REJECT_AGE);
    assert(!CarVision_GetObservation(&v,30,&obs));
}

static void test_status_golden(void)
{
    /* STATUS v4 黄金向量：50 B，v3 在 36..41，v4 预瞄/活跃标志在 42..47，CRC 覆盖 2..47。 */
    static const uint8_t golden1[VISION_STATUS_FRAME_SIZE] = {
        0x5A,0xA5,0x04,0x01,0x00,0x28,0x12,0x34,
        0x00,0x00,0x03,0x00,0x11,0x22,0x33,0x44,
        0x00,0x00,0x00,0x64,0x00,0x00,0x00,0x05,
        0x00,0x00,0x00,0x02,0x00,0x20,0x00,0x00,
        0xAB,0xCD,0x05,0xDC,0x00,0x00,0x00,0x00,
        0x00,0x00,0x82,0x5F,0x78,0x5A,0x64,0x00,
        0x22,0x90
    };
    static const uint8_t golden2[VISION_STATUS_FRAME_SIZE] = {
        0x5A,0xA5,0x04,0x01,0x00,0x28,0x00,0x01,
        0x01,0x00,0x20,0x03,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x07,
        0x00,0x00,0x00,0x00,0xFF,0xFF,0x00,0x00,
        0x00,0x10,0xFF,0x06,0x02,0x05,0x00,0x00,
        0xD4,0x31,0x87,0x5F,0x73,0x55,0x5A,0x01,
        0x44,0x89
    };
    VisionStatus s;
    uint8_t out[VISION_STATUS_FRAME_SIZE];

    memset(&s, 0, sizeof s);
    s.seq = 0x1234;
    s.state = 0;
    s.fault = 0;
    s.flags = VISION_STATUS_FLAG_ALLOW_HELLO | VISION_STATUS_FLAG_SESSION_VALID;
    s.reject = VISION_REJECT_NONE;
    s.bound_session = 0x11223344U;
    s.accepted = 100U;
    s.rejected = 5U;
    s.bad = 2U;
    s.obs_age_ms = 32U;
    s.uptime_ms = 0x0000ABCDU;
    s.speed_mmps = 1500;
    s.lap1_lookahead_px = 130U;
    s.lap1_ring_lookahead_px = 95U;
    s.lap2_lookahead_px = 120U;
    s.lap2_ring_lookahead_px = 90U;
    s.sudoku_lookahead_px = 100U;
    s.active_flags = 0U;
    assert(VisionStatus_Encode(&s, out) == VISION_STATUS_FRAME_SIZE);
    assert(memcmp(out, golden1, sizeof golden1) == 0);

    memset(&s, 0, sizeof s);
    s.seq = 1U;
    s.state = 1U;
    s.flags = VISION_STATUS_FLAG_AUTONOMOUS;
    s.reject = VISION_REJECT_SESSION;
    s.rejected = 7U;
    s.obs_age_ms = 0xFFFFU;
    s.uptime_ms = 0x10U;
    s.speed_mmps = -250;
    s.lap = 2U;
    s.tile_mask = 5U;
    s.odom_mm = 54321;
    s.lap1_lookahead_px = 135U;
    s.lap1_ring_lookahead_px = 95U;
    s.lap2_lookahead_px = 115U;
    s.lap2_ring_lookahead_px = 85U;
    s.sudoku_lookahead_px = 90U;
    s.active_flags = VISION_STATUS_ACTIVE_SUDOKU;
    assert(VisionStatus_Encode(&s, out) == VISION_STATUS_FRAME_SIZE);
    assert(memcmp(out, golden2, sizeof golden2) == 0);

    /* 去限幅 9 位编码验证：>255 px 的预瞄将 bit8 打包进 out[47] 的 bit2..6，整帧仍为 50 B。 */
    s.lap1_lookahead_px = 320U;      /* 256 + 64 (0x40), bit2=1 */
    s.lap1_ring_lookahead_px = 20U;  /* 0x14, bit3=0 */
    s.lap2_lookahead_px = 450U;      /* 256 + 194 (0xC2), bit4=1 */
    s.lap2_ring_lookahead_px = 500U; /* 256 + 244 (0xF4), bit5=1 */
    s.sudoku_lookahead_px = 300U;    /* 256 + 44 (0x2C), bit6=1 */
    s.active_flags = VISION_STATUS_ACTIVE_SUDOKU | VISION_STATUS_ACTIVE_RING;
    assert(VisionStatus_Encode(&s, out) == VISION_STATUS_FRAME_SIZE);
    assert(out[42] == 64U && out[43] == 20U && out[44] == 194U && out[45] == 244U && out[46] == 44U);
    assert(out[47] == (uint8_t)(0x03U | (1U << 2) | (1U << 4) | (1U << 5) | (1U << 6)));

    /* STATUS v5 黄金向量（62 B，ver=5，len=52，CRC 覆盖 2..59）：与 C++ test_vision_link.cpp 逐字节一致。 */
    {
        static const uint8_t golden_v5_1[VISION_STATUS_V5_FRAME_SIZE] = {
            0x5A,0xA5,0x05,0x01,0x00,0x34,0x00,0x42,0x01,0x00,0x72,0x00,
            0x11,0x22,0x33,0x44,0x00,0x00,0x00,0xFA,0x00,0x00,0x00,0x03,
            0x00,0x00,0x00,0x01,0x00,0x1C,0x00,0x01,0x23,0x45,0x04,0x9C,
            0x01,0x03,0x00,0x00,0x30,0x39,0x82,0x5F,0x78,0x5A,0x64,0x02,
            0xFF,0xFF,0xEE,0x29,0x04,0xE2,0x0F,0x03,0x05,0x14,0x04,0xB0,
            0xF0,0xA5
        };
        static const uint8_t golden_v5_2[VISION_STATUS_V5_FRAME_SIZE] = {
            0x5A,0xA5,0x05,0x01,0x00,0x34,0xFF,0xFF,0x00,0x00,0x01,0x00,
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
            0x00,0x00,0x00,0x00,0xFF,0xFF,0x00,0x00,0x00,0x80,0x00,0x00,
            0x02,0x0F,0xFF,0xFF,0xFE,0x0C,0x2C,0x5F,0x78,0x5A,0x64,0x05,
            0x00,0x00,0x00,0x00,0x00,0x00,0x04,0x07,0xFC,0xAE,0xFF,0x9C,
            0xB9,0x84
        };
        uint8_t out5[VISION_STATUS_V5_FRAME_SIZE];
        uint16_t crc;
        unsigned k;

        /* 向量 1：负航向 (-4567 mrad)、正角速度 (+1250 mrad/s)、全有效+PWM饱和、epoch=3。 */
        memset(&s, 0, sizeof s);
        s.seq = 0x0042U;
        s.state = 1U;
        s.fault = 0U;
        s.flags = 0x72U;
        s.reject = 0U;
        s.bound_session = 0x11223344U;
        s.accepted = 250U;
        s.rejected = 3U;
        s.bad = 1U;
        s.obs_age_ms = 28U;
        s.uptime_ms = 0x00012345U;
        s.speed_mmps = 1180;
        s.lap = 1U;
        s.tile_mask = 0x03U;
        s.odom_mm = 12345;
        s.lap1_lookahead_px = 130U;
        s.lap1_ring_lookahead_px = 95U;
        s.lap2_lookahead_px = 120U;
        s.lap2_ring_lookahead_px = 90U;
        s.sudoku_lookahead_px = 100U;
        s.active_flags = VISION_STATUS_ACTIVE_RING;
        s.yaw_mrad = -4567;
        s.gyro_mrad_s = 1250;
        s.motion_flags = (uint8_t)(VISION_STATUS_MOTION_YAW_VALID | VISION_STATUS_MOTION_GYRO_FRESH |
                                   VISION_STATUS_MOTION_ODOM_VALID | VISION_STATUS_MOTION_PWM_SAT | 0xF0U);
        s.motion_epoch = 3U;
        s.omega_ref_mrad_s = 1300;
        s.speed_cmd_mmps = 1200;
        assert(VisionStatus_EncodeV5(&s, out5) == VISION_STATUS_V5_FRAME_SIZE);
        assert(memcmp(out5, golden_v5_1, sizeof golden_v5_1) == 0);
        /* 验证 CRC 翻转必被检测 */
        out5[60] ^= 0x01U;
        crc = 0xFFFFU;
        for (k = 2U; k < 60U; ++k) crc = CarVision_Crc16(crc, out5[k]);
        assert(crc != (uint16_t)(((uint16_t)out5[60] << 8) | out5[61]));

        /* 向量 2：失效传感器（仅 odom 有效，yaw/gyro 清零且无效）、seq=0xFFFF、负目标速。 */
        memset(&s, 0, sizeof s);
        s.seq = 0xFFFFU;
        s.state = 0U;
        s.flags = VISION_STATUS_FLAG_ALLOW_HELLO;
        s.obs_age_ms = 0xFFFFU;
        s.uptime_ms = 0x00000080U;
        s.lap = 2U;
        s.tile_mask = 0x0FU;
        s.odom_mm = -500;
        s.lap1_lookahead_px = 300U;
        s.lap1_ring_lookahead_px = 95U;
        s.lap2_lookahead_px = 120U;
        s.lap2_ring_lookahead_px = 90U;
        s.sudoku_lookahead_px = 100U;
        s.active_flags = VISION_STATUS_ACTIVE_SUDOKU;
        s.yaw_mrad = 0;
        s.gyro_mrad_s = 0;
        s.motion_flags = VISION_STATUS_MOTION_ODOM_VALID;
        s.motion_epoch = 7U;
        s.omega_ref_mrad_s = -850;
        s.speed_cmd_mmps = -100;
        assert(VisionStatus_EncodeV5(&s, out5) == VISION_STATUS_V5_FRAME_SIZE);
        assert(memcmp(out5, golden_v5_2, sizeof golden_v5_2) == 0);
        for (unsigned task = 8; task <= 11; ++task) {
            s.motion_flags = (uint8_t)((task << 4) | VISION_STATUS_MOTION_ODOM_VALID);
            assert(VisionStatus_EncodeV5(&s,out5)==62 && out5[54]==s.motion_flags);
        }
        s.motion_flags=VISION_STATUS_FIND_POST;
        assert(VisionStatus_EncodeV5(&s,out5)==62 && out5[54]==0x40);
        s.motion_flags = VISION_STATUS_ORBIT_TEST | VISION_STATUS_MOTION_GYRO_FRESH |
                         VISION_STATUS_MOTION_YAW_VALID | VISION_STATUS_MOTION_ODOM_VALID;
        s.tile_mask = 0U;
        assert(VisionStatus_EncodeV5(&s,out5)==62 && out5[54]==0x57 && out5[37]==0);
        assert(VisionStatus_EncodeV5(NULL, out5) == 0U);
        assert(VisionStatus_EncodeV5(&s, NULL) == 0U);

        /* 数独无解重扫扩展位：tile_mask 高 4 位（sudoku_epoch）与 active_flags bit7（SUDOKU_PAUSE）互不干扰预瞄 bit8。 */
        s.tile_mask = (uint8_t)(0x0AU | (5U << 4));
        s.active_flags = (uint8_t)(VISION_STATUS_ACTIVE_SUDOKU | VISION_STATUS_ACTIVE_SUDOKU_PAUSE);
        s.lap1_lookahead_px = 300U;
        s.sudoku_lookahead_px = 280U;
        assert(VisionStatus_EncodeV5(&s, out5) == VISION_STATUS_V5_FRAME_SIZE);
        assert(out5[37] == 0x5AU);
        assert((out5[47] & 0x83U) == (VISION_STATUS_ACTIVE_SUDOKU | VISION_STATUS_ACTIVE_SUDOKU_PAUSE));
        assert(((out5[47] >> 2) & 1U) == 1U && ((out5[47] >> 6) & 1U) == 1U);
        /* STATUS flags bit7：发车控制页/比赛请求香橙派开相机。 */
        s.flags = (uint8_t)(VISION_STATUS_FLAG_ALLOW_HELLO | VISION_STATUS_FLAG_VISION_REQUEST);
        assert(VisionStatus_EncodeV5(&s, out5) == VISION_STATUS_V5_FRAME_SIZE);
        assert(out5[10] == (uint8_t)(VISION_STATUS_FLAG_ALLOW_HELLO | VISION_STATUS_FLAG_VISION_REQUEST));
        crc = 0xFFFFU;
        for (k = 2U; k < 60U; ++k) crc = CarVision_Crc16(crc, out5[k]);
        assert(crc == (uint16_t)(((uint16_t)out5[60] << 8) | out5[61]));
    }
}

/* TYPE=1 v2：bit5=TrackCurvatureValid，trackCurvature 占用原 v1 保留的偏移 14。 */
static void test_track_curvature_v2(void)
{
    const uint32_t session = 77;
    uint8_t data[16] = {0};
    uint8_t f[VIS_MAX_FRAME];
    CarVision v;
    CarVisionObservation o;
    unsigned n;

    CarVision_Init(&v);
    n = make_frame(f,0,0,session,0,NULL,0); feed(&v,f,n,10,1);

    /* v1 只允许 0..31；bit5 在 v1 里是非法位。 */
    data[1]=VISION_TRACK_CURVATURE_VALID;
    n = make_frame_v(1,f,1,1,session,0,data,16); feed(&v,f,n,20,0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);

    /* v2：同时置曲率有效与赛道曲率有效，解析偏移 14 的 int16。 */
    data[0]=0; data[1]=VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    data[8]=0x0B; data[9]=0xB8;   /* curvature = 3000 -> 3.000 /m */
    data[14]=0xF8; data[15]=0x30; /* trackCurvature = -2000 -> -2.000 /m */
    n = make_frame_v(2,f,1,2,session,0,data,16); feed(&v,f,n,30,0);
    assert(CarVision_GetObservation(&v,30,&o));
    assert(o.valid_mask == 36U);
    assert(o.track_curvature_inv_m < -1.999f && o.track_curvature_inv_m > -2.001f);

    /* bit5 未置位：字段即使非 0 也不参与业务，观测里按 0 处理。 */
    data[1]=VISION_CURVATURE_VALID;
    n = make_frame_v(2,f,1,3,session,0,data,16); feed(&v,f,n,40,0);
    assert(CarVision_GetObservation(&v,40,&o));
    assert(o.track_curvature_inv_m == 0.0f);

    /* v2 允许到 flags=63；bit6 以上仍拒绝。 */
    data[1]=63U;
    n = make_frame_v(2,f,1,4,session,0,data,16); feed(&v,f,n,50,0);
    assert(CarVision_GetObservation(&v,50,&o));
    data[1]=64U;
    n = make_frame_v(2,f,1,5,session,0,data,16); feed(&v,f,n,60,0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);

    /* trackCurvature 超出 ±20000 拒绝（20001 = 0x4E21）。 */
    data[1]=VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    data[14]=0x4E; data[15]=0x21;
    n = make_frame_v(2,f,1,6,session,0,data,16); feed(&v,f,n,70,0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);

    /* 单边估计必须同时置曲率有效位。 */
    data[0]=0; data[1]=VISION_CURVATURE_ESTIMATED;
    n = make_frame_v(2,f,1,7,session,0,data,16); feed(&v,f,n,80,0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);

    /* 斑马线元素码 VISION_ELEMENT_ZEBRA(9) 被接收；越界元素码 10 拒绝。 */
    data[0]=0; data[1]=VISION_CURVATURE_VALID;
    data[10]=VISION_ELEMENT_ZEBRA; data[11]=255U;
    data[14]=0; data[15]=0;
    n = make_frame_v(2,f,1,8,session,0,data,16); feed(&v,f,n,90,0);
    assert(CarVision_GetObservation(&v,90,&o) && o.element == VISION_ELEMENT_ZEBRA);
    data[10]=10U;
    n = make_frame_v(2,f,1,9,session,0,data,16); feed(&v,f,n,100,0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);
}

static void test_last_reject(void)
{
    const uint8_t data[16] = {0};
    uint8_t f[VIS_MAX_FRAME];
    CarVision v;
    unsigned n;

    CarVision_Init(&v);

    /* 版本/会话为 0 -> 1 */
    n = make_frame(f, 1, 1, 0, 0, data, 16);
    feed(&v, f, n, 10U, 1);
    assert(v.last_reject == VISION_REJECT_VERSION);

    /* HELLO 不被允许 -> 2 */
    n = make_frame(f, 0, 0, 42, 0, NULL, 0);
    feed(&v, f, n, 20U, 0);
    assert(v.last_reject == VISION_REJECT_HELLO);

    /* 绑定后会话不匹配 -> 3；绑定成功本身必须清除旧拒绝 */
    feed(&v, f, n, 30U, 1);
    assert(v.session_valid && v.session == 42U);
    assert(v.last_reject == VISION_REJECT_NONE);
    n = make_frame(f, 1, 1, 43, 0, data, 16);
    feed(&v, f, n, 40U, 1);
    assert(v.last_reject == VISION_REJECT_SESSION);

    /* 年龄超限 -> 4 */
    n = make_frame(f, 1, 2, 42, 201, data, 16);
    feed(&v, f, n, 50U, 1);
    assert(v.last_reject == VISION_REJECT_AGE);

    /* 有效 TYPE=1 清除 -> 0 */
    n = make_frame(f, 1, 3, 42, 0, data, 16);
    feed(&v, f, n, 60U, 1);
    assert(v.last_reject == VISION_REJECT_NONE);

    /* 序号重复 -> 5 */
    feed(&v, f, n, 70U, 1);
    assert(v.last_reject == VISION_REJECT_SEQUENCE);

    /* 字段非法 -> 6 */
    {
        uint8_t bad[16] = {0};
        bad[0] = 0U;
        bad[1] = 32U;                 /* flags=32 超出协议范围 */
        n = make_frame(f, 1, 4, 42, 0, bad, 16);
        feed(&v, f, n, 80U, 1);
        assert(v.last_reject == VISION_REJECT_PAYLOAD);
    }

    /* 未知类型 -> 7 */
    n = make_frame(f, 9, 5, 42, 0, data, 16);
    feed(&v, f, n, 90U, 1);
    assert(v.last_reject == VISION_REJECT_TYPE_LENGTH);

    /* 数独块非法 -> 8 */
    {
        uint8_t cells[10] = {0,1,2,3,4,5,6,1,2,7};
        n = make_frame(f, 2, 6, 42, 0, cells, 10);
        feed(&v, f, n, 100U, 1);
        assert(v.last_reject == VISION_REJECT_TILE);
    }
}

/* TYPE=1 v3：bit6=FarCurvatureValid，远端预瞄曲率占用偏移 16（16B 帧禁止 bit6）。 */
static void test_far_curvature_v3(void)
{
    const uint32_t session = 88;
    uint8_t data[18] = {0};
    uint8_t f[VIS_MAX_FRAME];
    CarVision v;
    CarVisionObservation o;
    unsigned n;

    CarVision_Init(&v);
    n = make_frame(f, 0, 0, session, 0, NULL, 0); feed(&v, f, n, 10, 1);

    /* v1/v2 的 16B 载荷不允许 bit6。 */
    data[1] = VISION_CURVATURE_VALID | VISION_FAR_CURVATURE_VALID;
    n = make_frame_v(2, f, 1, 1, session, 0, data, 16); feed(&v, f, n, 20, 0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);

    /* v3：近端 1.5 /m、赛道 0.8 /m、远端 3.0 /m。 */
    data[0] = 0; data[1] = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID |
                           VISION_FAR_CURVATURE_VALID;
    data[8] = 0x05; data[9] = 0xDC;
    data[14] = 0x03; data[15] = 0x20;
    data[16] = 0x0B; data[17] = 0xB8;
    n = make_frame_v(3, f, 1, 2, session, 0, data, 18); feed(&v, f, n, 30, 0);
    assert(CarVision_GetObservation(&v, 30, &o));
    assert(o.valid_mask == (VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID |
                            VISION_FAR_CURVATURE_VALID));
    assert(o.far_curvature_inv_m > 2.999f && o.far_curvature_inv_m < 3.001f);

    /* bit6 未置位时远端字段必须为 0。 */
    data[1] = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    n = make_frame_v(3, f, 1, 3, session, 0, data, 18); feed(&v, f, n, 40, 0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);

    data[16] = 0; data[17] = 0;
    n = make_frame_v(3, f, 1, 4, session, 0, data, 18); feed(&v, f, n, 50, 0);
    assert(CarVision_GetObservation(&v, 50, &o));
    assert(o.far_curvature_inv_m == 0.0f);

    /* 远端曲率越界拒绝（20001 = 0x4E21）。 */
    data[1] = VISION_CURVATURE_VALID | VISION_FAR_CURVATURE_VALID;
    data[16] = 0x4E; data[17] = 0x21;
    n = make_frame_v(3, f, 1, 5, session, 0, data, 18); feed(&v, f, n, 60, 0);
    assert(v.last_reject == VISION_REJECT_PAYLOAD);
}

int main(void)
{
    CarVision v; CarVisionObservation o; CarVisionTile tile;
    test_hello_recovery();
    test_link_alive();
    test_hello_golden();
    test_status_golden();
    test_tile_age_exempt();
    test_track_curvature_v2();
    test_far_curvature_v3();
    test_last_reject();
    uint8_t f[64],data[16]={0,15,3,132,0,50,0,100,0,20,6,255,0,80,0,0};
    unsigned n; uint16_t crc=0xffff; const uint8_t *s=(const uint8_t *)"123456789";
    while(*s)crc=CarVision_Crc16(crc,*s++);
    assert(crc==0x29b1);
    CarVision_Init(&v);
    n=make_frame(f,1,1,123,0,data,16);feed(&v,f,n,10,1);
    assert(!CarVision_GetObservation(&v,10,&o)); /* Explicit HELLO required. */
    n=make_frame(f,0,0,123,0,0,0);feed(&v,f,n,20,0);
    assert(!v.session_valid); /* No session takeover while driving. */
    feed(&v,f,n,20,1);assert(v.session_valid);
    n=make_frame(f,1,65535,123,30,data,16);feed(&v,f,n,100,0);
    assert(CarVision_GetObservation(&v,100,&o));
    assert(o.lateral_m>0.049f && o.lateral_m<0.051f && o.element==6);
    assert(!CarVision_GetObservation(&v,271,&o)); /* 30ms processing + 171ms transport age. */
    n=make_frame(f,1,0,123,0,data,16);feed(&v,f,n,280,0); /* Sequence wrap. */
    assert(CarVision_GetObservation(&v,280,&o) && o.sequence==0);
    feed(&v,f,n,350,0);assert(CarVision_GetObservation(&v,450,&o));
    assert(!CarVision_GetObservation(&v,481,&o)); /* Duplicate does not refresh age. */
    n=make_frame(f,1,65534,123,0,data,16);feed(&v,f,n,490,0);
    assert(!CarVision_GetObservation(&v,490,&o)); /* Old frame rejected. */
    n=make_frame(f,1,1,123,0,data,16);f[n-1]^=1;feed(&v,f,n,500,0);
    assert(v.bad_frames>0 && !CarVision_GetObservation(&v,500,&o));
    n=make_frame(f,1,1,123,0,data,16);feed(&v,f,9,510,0);
    feed(&v,f,n,600,0);assert(CarVision_GetObservation(&v,600,&o)); /* Fragment timeout. */
    data[0]=0;data[1]=0;
    n=make_frame(f,1,2,123,0,data,16);feed(&v,f,n,650,0);
    assert(CarVision_GetObservation(&v,650,&o) && o.valid_mask==0); /* Alive, no detection. */
    data[2]=0xff;data[3]=0xff;
    n=make_frame(f,1,3,123,0,data,16);feed(&v,f,n,660,0);
    assert(CarVision_GetObservation(&v,660,&o) && o.sequence==2); /* Invalid confidence ignored. */
    n=make_frame(f,0,0,456,0,0,0);feed(&v,f,n,700,0);
    assert(v.session==123);
    feed(&v,f,n,700,1);assert(v.session==456 && !CarVision_GetObservation(&v,700,&o));
    {uint8_t cells[10]={2,1,2,3,4,5,6,0,0,0};
     n=make_frame(f,2,1,456,0,cells,10);feed(&v,f,n,710,0);
     assert(CarVision_GetTile(&v,2,710,&tile) && tile.cells[5]==6);}
    {
        uint8_t cells[10]={0,1,0,3,0,5,0,2,0,1};
        unsigned i;
        for (i=0;i<4;++i) {
            cells[0]=(uint8_t)(3-i);
            n=make_frame(f,2,(uint16_t)(2+i),456,10,cells,10);
            feed(&v,f,n,720+i,0);
        }
        for (i=0;i<4;++i) assert(CarVision_GetTile(&v,(uint8_t)i,730,&tile));
        cells[0]=0; cells[1]=7;
        n=make_frame(f,2,6,456,0,cells,10);feed(&v,f,n,740,0);
        assert(v.last_sequence==5 && CarVision_GetTile(&v,0,740,&tile) && tile.cells[0]==1);
        cells[1]=2; cells[0]=4;
        n=make_frame(f,2,6,456,0,cells,10);feed(&v,f,n,740,0);
        assert(v.last_sequence==5);
        cells[0]=0;
        n=make_frame(f,2,6,456,0,cells,10);f[n-1]^=1;feed(&v,f,n,740,0);
        assert(v.last_sequence==5 && v.tiles[0].cells[0]==1);
        n=make_frame(f,2,5,456,0,cells,10);feed(&v,f,n,740,0);
        assert(v.tiles[0].cells[0]==1);
        CarVision_Invalidate(&v);
        assert(CarVision_GetTile(&v,0,750,&tile) && tile.cells[0]==1);
        n=make_frame(f,0,0,456,0,0,0);feed(&v,f,n,750,1);
        assert(CarVision_GetTile(&v,0,750,&tile));
        n=make_frame(f,0,0,789,0,0,0);feed(&v,f,n,760,1);
        for (i=0;i<4;++i) assert(!CarVision_GetTile(&v,(uint8_t)i,760,&tile));
    }
    data[2]=0;data[3]=0;
    n=make_frame(f,1,2,789,0,data,16);feed(&v,f,n,0xfffffff0U,0);
    assert(CarVision_GetObservation(&v,0x10U,&o));
    assert(!CarVision_GetObservation(&v,0x100U,&o));
    CarVision_Invalidate(&v);assert(!CarVision_GetObservation(&v,0x100U,&o));

    /* A diagnostic sender can report camera failure without claiming a race session. */
    data[0] = 0;
    n = make_frame(f,3,0,456,0,data,1);
    feed(&v,f,n,0xfffffff0U,0);
    assert(CarVision_GetCameraStatus(&v,0x10U) == VISION_CAMERA_NO_FRAME);
    assert(v.session==789 && v.last_sequence==2 && !CarVision_GetObservation(&v,0x10U,&o));
    data[0] = 1;
    n = make_frame(f,3,0,456,0,data,1);
    feed(&v,f,n,100U,0);
    assert(CarVision_GetCameraStatus(&v,100U) == VISION_CAMERA_STREAMING);
    f[n-1] ^= 1;
    feed(&v,f,n,1000U,0);
    assert(CarVision_GetCameraStatus(&v,1101U) == VISION_CAMERA_UNKNOWN);
    CarVision_Invalidate(&v);
    /* 单次串口异常不清相机状态；超过 1 s 没新状态帧才变 UNKNOWN。 */
    assert(CarVision_GetCameraStatus(&v,100U) == VISION_CAMERA_STREAMING);
    assert(CarVision_GetCameraStatus(&v,1101U) == VISION_CAMERA_UNKNOWN);

    /* Estimated curvature can steer, but cannot launch or rejoin on its own. */
    data[0] = 0;
    data[1] = VISION_CURVATURE_ESTIMATED;
    n = make_frame(f,1,3,789,0,data,16);
    feed(&v,f,n,2000U,0);
    assert(!CarVision_GetObservation(&v,2000U,&o));
    data[1] |= VISION_CURVATURE_VALID;
    n = make_frame(f,1,3,789,0,data,16);
    feed(&v,f,n,2005U,0);
    assert(CarVision_GetObservation(&v,2005U,&o) && o.valid_mask == data[1]);

    /* A stopped race closes locally; the unchanged sender can start a clean round. */
    {
        uint8_t cells[10] = {0,1,2,3,4,5,6,1,2,3};
        n=make_frame(f,2,4,789,0,cells,10); feed(&v,f,n,2100,1);
        assert(CarVision_GetTile(&v,0,2100,&tile));
        CarVision_CloseRaceSession(&v);
        assert(!v.session_valid && !CarVision_GetObservation(&v,2100,&o));
        assert(!CarVision_GetTile(&v,0,2100,&tile));
        n=make_frame(f,0,0,789,0,NULL,0); feed(&v,f,n,2110,0);
        assert(!v.session_valid);
        feed(&v,f,n,2120,1);
        assert(v.session_valid && !CarVision_GetObservation(&v,2120,&o));
        n=make_frame(f,1,3,789,0,data,16); feed(&v,f,n,2130,1);
        assert(!CarVision_GetObservation(&v,2130,&o));
        n=make_frame(f,1,5,789,0,data,16); feed(&v,f,n,2140,1);
        assert(CarVision_GetObservation(&v,2140,&o) && o.sequence==5);
        assert(!CarVision_GetTile(&v,0,2140,&tile));
    }
    puts("vision interface: all checks passed");
    return 0;
}
