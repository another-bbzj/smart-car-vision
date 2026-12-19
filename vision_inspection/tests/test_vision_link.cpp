#include "vision_link.hpp"
#include "final_task.hpp"
#include "frame_freshness.hpp"
#include <limits>
#include <iostream>
#include <stdexcept>

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

int main() {
    try {
        const char* test = "123456789";
        check(vision_link::crc16(reinterpret_cast<const std::uint8_t*>(test), 9) == 0x29b1,
              "CRC-16/CCITT-FALSE standard check vector matches 0x29B1");
        check(vision_link::checkFreshness(199.1).send && vision_link::checkFreshness(199.1).ageMs == 200,
              "age is rounded upward without understating fractional milliseconds");
        check(vision_link::checkFreshness(200).send && !vision_link::checkFreshness(200.1).send &&
              !vision_link::checkFreshness(10000).send, "stale frames are dropped rather than clamped to 200ms");
        check(!vision_link::checkFreshness(-1).send &&
              !vision_link::checkFreshness(std::numeric_limits<double>::quiet_NaN()).send,
              "invalid frame ages rejected");
        vision_link::TrackObservation o;
        const std::vector<std::uint8_t> expected = {
            0xa5,0x5a,0x01,0x01,0x00,0x10,0x00,0x01,0x00,0x00,0x00,0x7b,0x00,0x00,
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xff,0x00,0x00,
            0x00,0x00,0xca,0xa0
        };
        const auto frame = vision_link::encodeTrack(1, 123, 0, o);
        check(frame == expected && frame.size() == vision_link::kTrackFrameSize,
              "empty TYPE=1 frame matches repository Python reference vector");
        const auto hello = vision_link::encodeHello(123);
        const std::vector<std::uint8_t> expectedHello = {
            0xa5,0x5a,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x7b,0x00,0x00,0xaf,0x75
        };
        check(hello == expectedHello, "HELLO frame matches expected v1 layout and CRC");
        // 冻结契约里的 HELLO 黄金向量（session=0x11223344，CRC=0xE2C7）。
        // 这条向量是两侧对齐基准，锁在这里防止以后改字段顺序或 CRC 覆盖范围。
        const std::vector<std::uint8_t> frozenHello = {
            0xa5,0x5a,0x01,0x00,0x00,0x00,0x00,0x00,0x11,0x22,0x33,0x44,0x00,0x00,0xe2,0xc7
        };
        check(vision_link::encodeHello(0x11223344u) == frozenHello,
              "HELLO matches the frozen golden vector (session 0x11223344, CRC 0xE2C7)");
        // 冻结回传向量：逐字节保留原文，不能用本地 CRC 重写尾部。
        using namespace vision_link;
        const std::array<std::uint8_t, 36> status1 = {
            0x5a,0xa5,0x01,0x01,0x00,0x1a,0x12,0x34,0x00,0x00,0x03,0x00,0x11,0x22,0x33,0x44,
            0x00,0x00,0x00,0x64,0x00,0x00,0x00,0x05,0x00,0x00,0x00,0x02,0x00,0x20,0x00,0x00,
            0xab,0xcd,0x31,0xd2
        };
        const std::array<std::uint8_t, 36> status2 = {
            0x5a,0xa5,0x01,0x01,0x00,0x1a,0x00,0x01,0x01,0x00,0x20,0x03,0x00,0x00,0x00,0x00,
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x07,0x00,0x00,0x00,0x00,0xff,0xff,0x00,0x00,
            0x00,0x10,0x7c,0xb6
        };
        F407Status s;
        check(decodeStatus(status1.data(), status1.size(), s) && s.seq == 0x1234 &&
              s.state == F407State::Stop && s.fault == 0 && s.flags == 3 && s.reject == Reject::None &&
              s.boundSession == 0x11223344 && s.accepted == 100 && s.rejected == 5 && s.bad == 2 &&
              s.obsAgeMs == 32 && s.uptimeMs == 0xabcd, "STATUS golden #1: all fields and CRC");
        check(decodeStatus(status2.data(), status2.size(), s) && s.seq == 1 &&
              s.state == F407State::Run && s.fault == 0 && s.flags == 0x20 && s.reject == Reject::SessionMismatch &&
              s.boundSession == 0 && s.accepted == 0 && s.rejected == 7 && s.bad == 0 &&
              s.obsAgeMs == kNoObservation && s.uptimeMs == 16, "STATUS golden #2: all fields and CRC");
        for (const int offset : {2, 3, 5, 34}) {
            auto broken = status1;
            broken[offset] ^= 1;
            if (offset != 34) {
                const auto crc = crc16(broken.data() + 2, 32);
                broken[34] = static_cast<std::uint8_t>(crc >> 8); broken[35] = static_cast<std::uint8_t>(crc);
            }
            check(!decodeStatus(broken.data(), broken.size(), s) && s.seq == 1 && s.rejected == 7,
                  "invalid STATUS does not overwrite last good snapshot");
        }
        check(!decodeStatus(status1.data(), 35, s) && s.seq == 1, "truncated STATUS rejected");
        // 实机抓到的 STATUS v2：38 字节、version=2、载荷 28、速度在偏移 34。
        // 旧解析器只认 v1（36 B），会把这类帧全部丢掉，导致永远不握手。
        const std::array<std::uint8_t, 38> statusV2 = {
            0x5a,0xa5,0x02,0x01,0x00,0x1c,0x22,0x9d,0x00,0x05,0x01,0x00,0x00,0x00,0x00,0x00,
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xff,0xff,0x00,0x0d,
            0x86,0x39,0x00,0x00,0xbd,0xd6
        };
        check(decodeStatus(statusV2.data(), statusV2.size(), s) && s.hasSpeed && s.speedMmps == 0 &&
              s.seq == 0x229d && s.state == F407State::Stop && s.flags == 1 && s.uptimeMs == 0x0d8639u,
              "STATUS v2 (38 bytes, version 2) is decoded instead of being dropped");
        check(decodeStatus(statusV2.data(), 36, s) == false, "v2 frame truncated to 36 bytes is rejected");
        auto v1Again = status1;
        check(decodeStatus(v1Again.data(), v1Again.size(), s) && !s.hasSpeed,
              "v1 STATUS still decodes for bench comparison");
        // STATUS v3：44 字节、version=3、载荷 34；lap/tile_mask/odom_mm 在偏移 36..41。
        const std::array<std::uint8_t, 44> statusV3 = {
            0x5a,0xa5,0x03,0x01,0x00,0x22,0x01,0x02,0x01,0x00,0x22,0x00,
            0x55,0x66,0x77,0x88,0x00,0x00,0x00,0x0a,0x00,0x00,0x00,0x02,
            0x00,0x00,0x00,0x01,0x00,0x14,0x12,0x34,0x56,0x78,0x04,0xd2,
            0x02,0x05,0x00,0x00,0xd4,0x31,0xd1,0x7d
        };
        check(decodeStatus(statusV3.data(), statusV3.size(), s) && s.hasV3 && s.hasSpeed && !s.hasV4 &&
              s.lap == 2 && s.tileMask == 5 && s.odomMm == 54321 && s.speedMmps == 1234,
              "STATUS v3 (44 bytes) carries lap/tile_mask/odom");
        check(decodeStatus(statusV3.data(), 43, s) == false, "v3 frame truncated to 43 bytes is rejected");
        // STATUS v4：50 字节、version=4、载荷 40；一/二圈普通预瞄、环岛预瞄、数独预瞄与活跃区位图在 42..47。
        const std::array<std::uint8_t, 50> statusV4 = {
            0x5A,0xA5,0x04,0x01,0x00,0x28,0x00,0x01,0x01,0x00,0x20,0x03,
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x07,
            0x00,0x00,0x00,0x00,0xFF,0xFF,0x00,0x00,0x00,0x10,0xFF,0x06,
            0x02,0x05,0x00,0x00,0xD4,0x31,0x87,0x5F,0x73,0x55,0x5A,0x01,
            0x44,0x89
        };
        check(decodeStatus(statusV4.data(), statusV4.size(), s) && s.hasV4 && s.hasV3 && s.hasSpeed &&
              s.lap == 2 && s.tileMask == 5 && s.odomMm == 54321 && s.speedMmps == -250 &&
              s.lap1LookaheadPx == 135 && s.lap1RingLookaheadPx == 95 &&
              s.lap2LookaheadPx == 115 && s.lap2RingLookaheadPx == 85 &&
              s.sudokuLookaheadPx == 90 && s.activeFlags == ActiveSudokuZone,
              "STATUS v4 (50 bytes) carries lap1/lap2/ring/sudoku lookaheads and active flags");
        // STATUS v4 9 位去限幅编码（支持 0..511 px，高位打包在偏移 47 bit2..6，不改变 50 B 帧长）
        {
            auto wideV4 = statusV4;
            wideV4[42] = 64;   // 320 & 0xFF
            wideV4[43] = 20;   // 20
            wideV4[44] = 194;  // 450 & 0xFF
            wideV4[45] = 244;  // 500 & 0xFF
            wideV4[46] = 44;   // 300 & 0xFF
            wideV4[47] = static_cast<std::uint8_t>(0x03u | (1u << 2) | (1u << 4) | (1u << 5) | (1u << 6));
            const std::uint16_t wideCrc = crc16(wideV4.data() + 2, 46);
            wideV4[48] = static_cast<std::uint8_t>(wideCrc >> 8);
            wideV4[49] = static_cast<std::uint8_t>(wideCrc & 0xff);
            check(decodeStatus(wideV4.data(), wideV4.size(), s) && s.hasV4 &&
                  s.lap1LookaheadPx == 320 && s.lap1RingLookaheadPx == 20 &&
                  s.lap2LookaheadPx == 450 && s.lap2RingLookaheadPx == 500 &&
                  s.sudokuLookaheadPx == 300 && s.activeFlags == (ActiveSudokuZone | ActiveRing),
                  "STATUS v4 9-bit unclamped lookaheads (>255 px and <50 px) decode losslessly");
        }
        check(decodeStatus(statusV4.data(), 49, s) == false, "v4 frame truncated to 49 bytes is rejected");
        // STATUS v5 黄金向量（62 字节）：与 Tests/test_car_vision.c 逐字节一致，覆盖负航向、正角速度、无效传感器与 CRC 错误。
        {
            const std::array<std::uint8_t, 62> statusV5_1 = {
                0x5A,0xA5,0x05,0x01,0x00,0x34,0x00,0x42,0x01,0x00,0x72,0x00,
                0x11,0x22,0x33,0x44,0x00,0x00,0x00,0xFA,0x00,0x00,0x00,0x03,
                0x00,0x00,0x00,0x01,0x00,0x1C,0x00,0x01,0x23,0x45,0x04,0x9C,
                0x01,0x03,0x00,0x00,0x30,0x39,0x82,0x5F,0x78,0x5A,0x64,0x02,
                0xFF,0xFF,0xEE,0x29,0x04,0xE2,0x0F,0x03,0x05,0x14,0x04,0xB0,
                0xF0,0xA5
            };
            const std::array<std::uint8_t, 62> statusV5_2 = {
                0x5A,0xA5,0x05,0x01,0x00,0x34,0xFF,0xFF,0x00,0x00,0x01,0x00,
                0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
                0x00,0x00,0x00,0x00,0xFF,0xFF,0x00,0x00,0x00,0x80,0x00,0x00,
                0x02,0x0F,0xFF,0xFF,0xFE,0x0C,0x2C,0x5F,0x78,0x5A,0x64,0x05,
                0x00,0x00,0x00,0x00,0x00,0x00,0x04,0x07,0xFC,0xAE,0xFF,0x9C,
                0xB9,0x84
            };
            check(decodeStatus(statusV5_1.data(), statusV5_1.size(), s) && s.hasV5 && s.hasV4 && s.hasV3 && s.hasSpeed &&
                  s.seq == 0x0042 && s.state == F407State::Run && s.boundSession == 0x11223344u &&
                  s.odomMm == 12345 && s.speedMmps == 1180 && s.activeFlags == ActiveRing &&
                  s.yawMrad == -4567 && s.gyroMradS == 1250 &&
                  s.motionFlags == (MotionYawValid | MotionGyroFresh | MotionOdomValid | MotionPwmSat) &&
                  s.motionEpoch == 3 && s.omegaRefMradS == 1300 && s.speedCmdMmps == 1200,
                  "STATUS v5 golden #1: negative yaw, positive gyro, all motion flags & CRC match C encoder");
            check(decodeStatus(statusV5_2.data(), statusV5_2.size(), s) && s.hasV5 &&
                  s.seq == 0xFFFF && s.odomMm == -500 && s.lap1LookaheadPx == 300 &&
                  s.yawMrad == 0 && s.gyroMradS == 0 && s.motionFlags == MotionOdomValid &&
                  !(s.motionFlags & MotionYawValid) && !(s.motionFlags & MotionGyroFresh) &&
                  s.motionEpoch == 7 && s.omegaRefMradS == -850 && s.speedCmdMmps == -100,
                  "STATUS v5 golden #2: invalid yaw/gyro flags, negative odom & speed_cmd match C encoder");
            // CRC 错误不得覆盖上一份合法快照
            auto badCrc = statusV5_1;
            badCrc[61] ^= 0xFF;
            check(!decodeStatus(badCrc.data(), badCrc.size(), s) && s.seq == 0xFFFF && s.motionEpoch == 7,
                  "STATUS v5 bad CRC rejected without overwriting snapshot");
            // 未定义的高半字节仍需拒绝。
            auto badFlags = statusV5_1;
            badFlags[54] |= 0x10;
            const auto c = crc16(badFlags.data() + 2, 58);
            badFlags[60] = static_cast<std::uint8_t>(c >> 8);
            badFlags[61] = static_cast<std::uint8_t>(c & 0xff);
            check(!decodeStatus(badFlags.data(), badFlags.size(), s) && s.seq == 0xFFFF,
                  "STATUS v5 nonzero reserved motion_flags rejected");
            check(!decodeStatus(statusV5_1.data(), 61, s), "STATUS v5 truncated to 61 bytes rejected");
            {
                auto f = statusV5_1;
                f[8] = 1; f[10] |= Autonomous; f[36] = 2; f[37] = 0; f[54] = 0x5f;
                const auto crc = crc16(f.data()+2,58);
                f[60] = crc >> 8; f[61] = crc & 255;
                F407Status a;
                check(decodeStatus(f.data(),f.size(),a) && a.motionFlags == 0x5f && !a.tileMask &&
                      final_task::debugPostRequested(a,160) && !final_task::debugPostRequested(a,161) &&
                      !final_task::findingPost(a,10) && final_task::captureTile(a,10) == -1,
                      "debug post request preserves motion bits and requires no fake solved board");
                a.motionFlags = 0x47;
                check(!final_task::debugPostRequested(a,0) && !final_task::findingPost(a,0),
                      "race post request still requires all tiles");
                a.motionFlags = 0x50; a.lap = 1;
                check(!final_task::debugPostRequested(a,0), "lap one rejects debug request");
                a.lap = 2; a.flags &= ~Autonomous;
                check(!final_task::debugPostRequested(a,0), "manual mode rejects debug request");
                a.flags |= Autonomous; a.state = F407State::Stop;
                check(!final_task::debugPostRequested(a,0), "STOP rejects debug request");
            }
            for (int tile=0;tile<4;++tile) {
                auto f = statusV5_1;
                f[8]=1; f[10]|=Autonomous; f[36]=2; f[37]=0; f[47]|=ActiveSudokuZone;
                f[34]=f[35]=f[52]=f[53]=f[58]=f[59]=0;
                f[54]=0x87 | (tile<<4);
                const auto crc = crc16(f.data()+2,58);
                f[60]=crc>>8; f[61]=crc&255;
                F407Status a;
                check(decodeStatus(f.data(),f.size(),a) && final_task::captureTile(a,20)==tile &&
                      final_task::captureTile(a,101)==-1, "fresh stopped target only");
                a.speedMmps=100;
                check(final_task::captureTile(a,10)==-1,"moving frame cannot vote");
                a.speedMmps=0; a.tileMask=15;
                check(final_task::captureTile(a,10)==-1,"acked tile cannot vote");
                a.motionFlags=0x47;
                check(final_task::findingPost(a,30) && !final_task::findingPost(a,200),"post request freshness");
            }
            for (auto color:{Element::GreenObstacle,Element::YellowObstacle}) {
                TrackObservation p;
                p.element=color; p.validMask=LateralValid|CurvatureValid;
                final_task::postPosition(p,510,210);
                check(p.tagId==255,"adjacent lane post rejected");
                final_task::postPosition(p,510,-42);
                check(p.tagId==7 && p.distanceMm==510 && p.lateralMm==42 &&
                    p.validMask==(DistanceValid|CurvatureValid),"post center and control remain distinct");
            }
            // 数独无解重扫扩展位：tile_mask 高 4 位 sudokuEpoch + active_flags bit7 ActiveSudokuPause
            auto pauseV5 = statusV5_2;
            pauseV5[37] = static_cast<std::uint8_t>(0x0Au | (5u << 4));
            pauseV5[46] = 24; // 280 & 0xFF
            pauseV5[47] = static_cast<std::uint8_t>(ActiveSudokuZone | ActiveSudokuPause | (1u << 2) | (1u << 6));
            const auto pc = crc16(pauseV5.data() + 2, 58);
            pauseV5[60] = static_cast<std::uint8_t>(pc >> 8);
            pauseV5[61] = static_cast<std::uint8_t>(pc & 0xff);
            check(decodeStatus(pauseV5.data(), pauseV5.size(), s) && s.hasV5 &&
                  s.tileMask == 0x0Au && s.sudokuEpoch == 5u &&
                  s.lap1LookaheadPx == 300 && s.sudokuLookaheadPx == 280 &&
                  s.activeFlags == (ActiveSudokuZone | ActiveSudokuPause),
                  "STATUS v5 decodes sudokuEpoch (tile_mask hi4) and ActiveSudokuPause (active_flags bit7) without disturbing 9-bit lookaheads");
            // flags bit7 VisionRequest：F407 请求香橙派开相机/视觉；必须可被图像端接受。
            auto visionReqV5 = statusV5_1;
            visionReqV5[10] = static_cast<std::uint8_t>(visionReqV5[10] | VisionRequest);
            const auto rc = crc16(visionReqV5.data() + 2, 58);
            visionReqV5[60] = static_cast<std::uint8_t>(rc >> 8);
            visionReqV5[61] = static_cast<std::uint8_t>(rc & 0xff);
            check(decodeStatus(visionReqV5.data(), visionReqV5.size(), s) && s.hasV5 &&
                  (s.flags & VisionRequest) != 0 && (s.flags & AllowHello) == 0 &&
                  s.state == F407State::Run,
                  "STATUS v5 flags bit7 VisionRequest accepted without disturbing other flags");
        }
        for (bool streaming : {false, true}) {
            const auto camera = encodeCameraStatus(0x11223344, streaming);
            check(camera.size() == 17 && camera[0] == 0xa5 && camera[1] == 0x5a && camera[2] == 1 &&
                  camera[3] == 3 && readU16(camera.data() + 4) == 1 && readU16(camera.data() + 6) == 0 &&
                  readU32(camera.data() + 8) == 0x11223344 && readU16(camera.data() + 12) == 0 &&
                  camera[14] == streaming && crc16(camera.data() + 2, 13) == readU16(camera.data() + 15),
                  "17-byte CAMERA_STATUS carries 0/1 with independent sequence and CRC");
        }
        o.element = vision_link::Element::RedObstacle;
        o.confidence = 875;
        const auto red = vision_link::encodeTrack(7, 0x12345678, 30, o);
        check(red.size() == 32 && red[2] == 1 && red[3] == 1 && red[24] == 6 && red[25] == 255,
              "red obstacle maps to element 6 with unknown tag id");
        bool rejected = false;
        try { auto invalid = o; invalid.reserved = 1; (void)vision_link::encodeTrack(1, 1, 0, invalid); }
        catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "nonzero reserved field rejected");
        rejected = false;
        try { (void)vision_link::encodeTrack(1, 1, 201, o); }
        catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "processing age above 200 ms rejected");
        // 数独块不受 200 ms 年龄限制：慢识别时仍然必须能发出去。
        const std::array<std::uint8_t, 9> cells = {1,2,3,4,5,6,1,2,3};
        bool tileAgeOk = true;
        try {
            const auto tile = vision_link::encodeTile(3, 1, 500, 1, cells);
            tileAgeOk = (tile.size() == vision_link::kTileFrameSize);
        } catch (const std::invalid_argument&) { tileAgeOk = false; }
        check(tileAgeOk, "TYPE=2 tile is not rejected by processing age");
        rejected = false;
        try { (void)vision_link::encodeHello(0); }
        catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "zero session rejected");
        check(vision_link::obstacleElement(1) == vision_link::Element::GreenObstacle &&
              vision_link::obstacleElement(2) == vision_link::Element::YellowObstacle &&
              vision_link::obstacleElement(3) == vision_link::Element::RedObstacle,
              "detector color ids map to F407 elements 4/5/6");

        // TYPE=1 v2: bit5 (TrackCurvatureValid) emits version=2 with trackCurvatureMilli at offset 28..29.
        {
            TrackObservation v2obs;
            v2obs.validMask = LateralValid | HeadingValid | CurvatureValid | TrackCurvatureValid;
            v2obs.confidence = 1000;
            v2obs.lateralMm = 125;
            v2obs.headingMrad = -350;
            v2obs.curvatureMilli = 2400;
            v2obs.trackCurvatureMilli = -3100;
            const auto v2frame = encodeTrack(9, 0x11223344u, 20, v2obs);
            check(v2frame.size() == kTrackFrameSize && v2frame[2] == kVersionV2 && v2frame[3] == kTypeTrack &&
                  readU16(v2frame.data() + 14) == (LateralValid | HeadingValid | CurvatureValid | TrackCurvatureValid) &&
                  static_cast<std::int16_t>(readU16(v2frame.data() + 18)) == 125 &&
                  static_cast<std::int16_t>(readU16(v2frame.data() + 20)) == -350 &&
                  static_cast<std::int16_t>(readU16(v2frame.data() + 28)) == -3100 &&
                  crc16(v2frame.data() + 2, 28) == readU16(v2frame.data() + 30),
                  "TYPE=1 v2 encodes bit5 trackCurvatureMilli at offset 28..29 with version=2 and CRC");

            bool badBit7 = false;
            try { auto bad = v2obs; bad.validMask |= (1u << 7); (void)encodeTrack(10, 1, 0, bad); }
            catch (const std::invalid_argument&) { badBit7 = true; }
            check(badBit7, "undefined valid_mask bit7 rejected");

            // TYPE=1 v3: bit6 (FarCurvatureValid) emits version=3, payload 18, farCurvature at offset 30..31.
            {
                TrackObservation v3obs;
                v3obs.validMask = LateralValid | HeadingValid | CurvatureValid |
                                  TrackCurvatureValid | FarCurvatureValid;
                v3obs.confidence = 900;
                v3obs.curvatureMilli = 1500;
                v3obs.trackCurvatureMilli = 800;
                v3obs.farCurvatureMilli = 3000;
                const auto v3frame = encodeTrack(11, 0x55667788u, 10, v3obs);
                check(v3frame.size() == kTrackV3FrameSize && v3frame[2] == kVersionV3 &&
                      v3frame[3] == kTypeTrack &&
                      readU16(v3frame.data() + 4) == kTrackV3PayloadSize &&
                      static_cast<std::int16_t>(readU16(v3frame.data() + 28)) == 800 &&
                      static_cast<std::int16_t>(readU16(v3frame.data() + 30)) == 3000 &&
                      crc16(v3frame.data() + 2, 30) == readU16(v3frame.data() + 32),
                      "TYPE=1 v3 encodes farCurvatureMilli at offset 30..31 with version=3 and CRC");
                bool farWithoutBit = false;
                try { auto bad = v2obs; bad.farCurvatureMilli = 100; (void)encodeTrack(12, 1, 0, bad); }
                catch (const std::invalid_argument&) { farWithoutBit = true; }
                check(farWithoutBit, "farCurvatureMilli without bit6 rejected");
            }

            bool badTrackK = false;
            try { auto bad = v2obs; bad.trackCurvatureMilli = 20001; (void)encodeTrack(10, 1, 0, bad); }
            catch (const std::invalid_argument&) { badTrackK = true; }
            check(badTrackK, "out-of-range v2 trackCurvatureMilli rejected");

            bool v1WithTrackK = false;
            try { auto bad = o; bad.trackCurvatureMilli = 100; (void)encodeTrack(10, 1, 0, bad); }
            catch (const std::invalid_argument&) { v1WithTrackK = true; }
            check(v1WithTrackK, "v1 frame without bit5 rejects nonzero trackCurvatureMilli");
        }
        std::cout << "All vision link tests passed. UART hardware remains untested.\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
