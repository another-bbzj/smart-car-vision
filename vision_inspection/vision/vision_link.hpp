#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace vision_link {

constexpr std::uint8_t kVersion = 1;
constexpr std::uint8_t kVersionV2 = 2;
constexpr std::uint8_t kVersionV3 = 3;
constexpr std::uint8_t kTypeHello = 0;
constexpr std::uint8_t kTypeTrack = 1;
constexpr std::uint8_t kTypeSudokuTile = 2;
// 冻结 v1：两种方向的帧头和长度独立，不能套用 TRACK 的偏移解析 STATUS。
constexpr std::uint8_t kTypeCameraStatus = 3, kTypeStatus = 0x01;
constexpr std::uint8_t kPiSync0 = 0xa5, kPiSync1 = 0x5a;
constexpr std::uint8_t kStatusSync0 = 0x5a, kStatusSync1 = 0xa5;
constexpr std::size_t kHelloFrameSize = 16, kTileFrameSize = 26;
constexpr std::size_t kCameraPayloadSize = 1, kCameraFrameSize = 17;
constexpr std::size_t kStatusPayloadSize = 26, kStatusFrameSize = 36;
// STATUS v2：载荷追加 speed_mmps（偏移 34），整帧 38 字节，CRC 覆盖 2..35。
// STATUS v3：再追加 lap(36) / tile_mask(37) / odom_mm(38..41)，整帧 44 字节。
// STATUS v4：再追加 1/2圈普通预瞄、1/2圈环岛预瞄、数独预瞄与活跃区位图(42..47)，整帧 50 字节。
// STATUS v5：再追加 yaw_mrad(48..51)、gyro_mrad_s(52..53)、motion_flags(54)、motion_epoch(55)、
//           omega_ref_mrad_s(56..57)、speed_cmd_mmps(58..59)，载荷 52 B，整帧 62 字节，CRC 覆盖 2..59。
// F407 默认发出 v5（可用 VISION_STATUS_USE_V5=0 回退 v4）；v1/v2/v3/v4 保留供台架与旧固件兼容。
constexpr std::uint8_t kStatusVersionV1 = 1, kStatusVersionV2 = 2, kStatusVersionV3 = 3,
                       kStatusVersionV4 = 4, kStatusVersionV5 = 5;
constexpr std::size_t kStatusV2PayloadSize = 28, kStatusV2FrameSize = 38;
constexpr std::size_t kStatusV3PayloadSize = 34, kStatusV3FrameSize = 44;
constexpr std::size_t kStatusV4PayloadSize = 40, kStatusV4FrameSize = 50;
constexpr std::size_t kStatusV5PayloadSize = 52, kStatusV5FrameSize = 62;
constexpr unsigned kStatusPeriodMs = 100, kStatusRacePeriodMs = 20, kStatusChangeMinMs = 20;
constexpr unsigned kHelloRetryMs = 300, kCameraStatusPeriodMs = 250;
constexpr unsigned kLinkTimeoutMs = 1500, kStatusOfflineMs = 1000, kMaxObservationAgeMs = 200;
constexpr std::uint16_t kNoObservation = 0xffff;

enum class F407State : std::uint8_t { Stop = 0, Run = 1, Fault = 2 };
enum StatusFlag : std::uint8_t {
    AllowHello = 1, SessionValid = 2, FinishPending = 4, UartFault = 8,
    ObsFresh = 16, Autonomous = 32, VisionLinkAlive = 64, VisionRequest = 128
};
enum StatusActiveFlag : std::uint8_t {
    ActiveSudokuZone = 1, ActiveRing = 2, ActiveSudokuPause = 1u << 7
};
enum StatusMotionFlag : std::uint8_t {
    MotionYawValid = 1u << 0,
    MotionGyroFresh = 1u << 1,
    MotionOdomValid = 1u << 2,
    MotionPwmSat = 1u << 3,
    MotionDebugPost = 0x50  // 高半字节任务码，低半字节仍为运动标志
};
enum class Reject : std::uint8_t {
    None = 0, VersionOrSession = 1, HelloDenied = 2, SessionMismatch = 3,
    Age = 4, Sequence = 5, Field = 6, TypeOrLength = 7, Tile = 8
};
struct F407Status {
    std::uint16_t seq = 0;
    F407State state = F407State::Stop;
    std::uint8_t fault = 0, flags = 0;
    Reject reject = Reject::None;
    std::uint32_t boundSession = 0, accepted = 0, rejected = 0, bad = 0;
    std::uint16_t obsAgeMs = kNoObservation;
    std::uint32_t uptimeMs = 0;
    std::int16_t speedMmps = 0; // v2 才有；前进为正，mm/s
    bool hasSpeed = false;      // 该帧是否带 speed_mmps（v2/v3）
    // v3 才有：圈数、已收到数独块位图（低 4 位）与无解重扫纪元（高 4 位）、编码器累计前进里程。
    std::uint8_t lap = 0;
    std::uint8_t tileMask = 0;
    std::uint8_t sudokuEpoch = 0;
    std::int32_t odomMm = 0;
    bool hasV3 = false;
    // v4 才有：F407 屏幕可调的一/二圈普通预瞄、环岛预瞄、数独预瞄（px，9 位 0..511）及活跃区位图。
    std::uint16_t lap1LookaheadPx = 0;
    std::uint16_t lap1RingLookaheadPx = 0;
    std::uint16_t lap2LookaheadPx = 0;
    std::uint16_t lap2RingLookaheadPx = 0;
    std::uint16_t sudokuLookaheadPx = 0;
    std::uint8_t activeFlags = 0;
    bool hasV4 = false;
    // v5 才有：底盘真实累计航向、实测角速度、运动有效位、重置纪元与诊断指令。
    std::int32_t yawMrad = 0;
    std::int16_t gyroMradS = 0;
    std::uint8_t motionFlags = 0;
    std::uint8_t motionEpoch = 0;
    std::int16_t omegaRefMradS = 0;
    std::int16_t speedCmdMmps = 0;
    bool hasV5 = false;
};
constexpr std::size_t kTrackPayloadSize = 16;
constexpr std::size_t kTrackV3PayloadSize = 18; // v3 追加远端预瞄曲率
constexpr std::size_t kTilePayloadSize = 10;
constexpr std::size_t kTrackFrameSize = 32; // 2 sync + 12 header + 16 payload + 2 CRC
constexpr std::size_t kTrackV3FrameSize = 34; // 2 sync + 12 header + 18 payload + 2 CRC

enum class Element : std::uint8_t {
    None = 0, Ring = 1, Cross = 2, Gap = 3,
    GreenObstacle = 4, YellowObstacle = 5, RedObstacle = 6,
    FinishCandidate = 7, Tag = 8, Zebra = 9
};

enum ValidMask : std::uint16_t {
    LateralValid = 1u << 0,
    HeadingValid = 1u << 1,
    CurvatureValid = 1u << 2,
    DistanceValid = 1u << 3,
    // 单边补线估计的曲率；必须与 CurvatureValid 同时置位。
    // 控制端只把它当降级曲率使用：不刷新丢线计时、不用于发车或确认断路接回。
    EstimatedCurvature = 1u << 4,
    // 赛道本体局部曲率（TYPE=1 v2，bit5），用于前馈与惯导切向转角扣除。
    TrackCurvatureValid = 1u << 5,
    // 远端预瞄曲率（TYPE=1 v3，bit6）：+90/+165 px 的同向曲率峰值，
    // 只用于入弯前提前降速，不参与转向几何。
    FarCurvatureValid = 1u << 6
};

// Fields use the units/ranges defined by the control repository's TYPE=1 contract.
struct TrackObservation {
    std::uint16_t validMask = 0;
    std::uint16_t confidence = 0;       // 0..1000
    std::int16_t lateralMm = 0;         // -1000..1000, left positive
    std::int16_t headingMrad = 0;       // -3142..3142, CCW positive
    std::int16_t curvatureMilli = 0;    // -20000..20000, 0.001 / m
    Element element = Element::None;
    std::uint8_t tagId = 255;
    std::uint16_t distanceMm = 0;       // 0..65535; only meaningful with DistanceValid
    std::int16_t trackCurvatureMilli = 0; // v2 offset 14; -20000..20000, 0.001 / m (left positive)
    std::int16_t farCurvatureMilli = 0;   // v3 offset 16; -20000..20000, 0.001 / m (right positive)
    std::uint16_t reserved = 0;         // Protocol requires zero for v1.
};

inline void appendU16(std::vector<std::uint8_t>& out, std::uint16_t value) {
    out.push_back(static_cast<std::uint8_t>(value >> 8));
    out.push_back(static_cast<std::uint8_t>(value & 0xff));
}
inline void appendI16(std::vector<std::uint8_t>& out, std::int16_t value) {
    appendU16(out, static_cast<std::uint16_t>(value));
}
inline void appendU32(std::vector<std::uint8_t>& out, std::uint32_t value) {
    out.push_back(static_cast<std::uint8_t>(value >> 24));
    out.push_back(static_cast<std::uint8_t>(value >> 16));
    out.push_back(static_cast<std::uint8_t>(value >> 8));
    out.push_back(static_cast<std::uint8_t>(value));
}

// CRC-16/CCITT-FALSE, matches the F407 receiver and Python reference encoder.
inline std::uint16_t crc16(const std::uint8_t* data, std::size_t size) {
    std::uint16_t crc = 0xffff;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= static_cast<std::uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<std::uint16_t>(crc << 1);
    }
    return crc;
}

inline std::uint16_t readU16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>((p[0] << 8) | p[1]);
}
inline std::uint32_t readU32(const std::uint8_t* p) {
    return (static_cast<std::uint32_t>(readU16(p)) << 16) | readU16(p + 2);
}

// 必须先验证整帧，再发布新状态；失败不修改调用方的上一份快照。
// 同时接受 v1（36 B）、v2（38 B）、v3（44 B）、v4（50 B）和 v5（62 B）；公共字段偏移相同。
inline bool decodeStatus(const std::uint8_t* data, std::size_t size, F407Status& out) {
    if (!data || size < 6 || data[0] != kStatusSync0 || data[1] != kStatusSync1 ||
        data[3] != kTypeStatus) return false;
    std::size_t frameSize = 0, payloadSize = 0, crcAt = 0;
    if (data[2] == kStatusVersionV1) { frameSize = kStatusFrameSize; payloadSize = kStatusPayloadSize; crcAt = 34; }
    else if (data[2] == kStatusVersionV2) { frameSize = kStatusV2FrameSize; payloadSize = kStatusV2PayloadSize; crcAt = 36; }
    else if (data[2] == kStatusVersionV3) { frameSize = kStatusV3FrameSize; payloadSize = kStatusV3PayloadSize; crcAt = 42; }
    else if (data[2] == kStatusVersionV4) { frameSize = kStatusV4FrameSize; payloadSize = kStatusV4PayloadSize; crcAt = 48; }
    else if (data[2] == kStatusVersionV5) { frameSize = kStatusV5FrameSize; payloadSize = kStatusV5PayloadSize; crcAt = 60; }
    else return false;
    if (size != frameSize || readU16(data + 4) != payloadSize ||
        crc16(data + 2, crcAt - 2) != readU16(data + crcAt) || data[8] > 2 || data[11] > 8 ||
        (!(data[10] & SessionValid) && readU32(data + 12) != 0)) return false;
    const bool v2 = (size >= kStatusV2FrameSize && data[2] >= kStatusVersionV2);
    const bool v3 = (size >= kStatusV3FrameSize && data[2] >= kStatusVersionV3);
    const bool v4 = (size >= kStatusV4FrameSize && data[2] >= kStatusVersionV4);
    const bool v5 = (size >= kStatusV5FrameSize && data[2] >= kStatusVersionV5);
    // v5 高半字节只接受普通、正式/空场找桩和四个停拍请求。
    if (v5 && (data[54] & 0xF0u) != 0u && (data[54] & 0xF0u) != 0x40u &&
        (data[54] & 0xF0u) != MotionDebugPost && (data[54] & 0xC0u) != 0x80u) return false;
    F407Status parsed{};
    parsed.seq = readU16(data + 6);
    parsed.state = static_cast<F407State>(data[8]);
    parsed.fault = data[9];
    parsed.flags = data[10];
    parsed.reject = static_cast<Reject>(data[11]);
    parsed.boundSession = readU32(data + 12);
    parsed.accepted = readU32(data + 16);
    parsed.rejected = readU32(data + 20);
    parsed.bad = readU32(data + 24);
    parsed.obsAgeMs = readU16(data + 28);
    parsed.uptimeMs = readU32(data + 30);
    parsed.hasSpeed = v2;
    parsed.hasV3 = v3;
    parsed.hasV4 = v4;
    parsed.hasV5 = v5;
    if (v2) {
        parsed.speedMmps = static_cast<std::int16_t>(readU16(data + 34));
    }
    if (v3) {
        parsed.lap = data[36];
        parsed.tileMask = static_cast<std::uint8_t>(data[37] & 0x0Fu);
        parsed.sudokuEpoch = static_cast<std::uint8_t>((data[37] >> 4) & 0x0Fu);
        parsed.odomMm = static_cast<std::int32_t>(readU32(data + 38));
    }
    if (v4) {
        const std::uint8_t af = data[47];
        parsed.lap1LookaheadPx = static_cast<std::uint16_t>(data[42] | (((af >> 2) & 1u) << 8));
        parsed.lap1RingLookaheadPx = static_cast<std::uint16_t>(data[43] | (((af >> 3) & 1u) << 8));
        parsed.lap2LookaheadPx = static_cast<std::uint16_t>(data[44] | (((af >> 4) & 1u) << 8));
        parsed.lap2RingLookaheadPx = static_cast<std::uint16_t>(data[45] | (((af >> 5) & 1u) << 8));
        parsed.sudokuLookaheadPx = static_cast<std::uint16_t>(data[46] | (((af >> 6) & 1u) << 8));
        parsed.activeFlags = static_cast<std::uint8_t>(af & 0x83u);
    }
    if (v5) {
        parsed.yawMrad = static_cast<std::int32_t>(readU32(data + 48));
        parsed.gyroMradS = static_cast<std::int16_t>(readU16(data + 52));
        parsed.motionFlags = data[54];
        parsed.motionEpoch = data[55];
        parsed.omegaRefMradS = static_cast<std::int16_t>(readU16(data + 56));
        parsed.speedCmdMmps = static_cast<std::int16_t>(readU16(data + 58));
    }
    out = parsed;
    return true;
}

// 相机状态独立于业务序号，帧头偏移 6 的 SEQ 和偏移 12 的 AGE 均为 0。
inline std::vector<std::uint8_t> encodeCameraStatus(std::uint32_t session, bool streaming) {
    if (session == 0) throw std::invalid_argument("Vision session must be nonzero");
    std::vector<std::uint8_t> out{kPiSync0, kPiSync1, kVersion, kTypeCameraStatus};
    out.reserve(kCameraFrameSize);
    appendU16(out, kCameraPayloadSize);
    appendU16(out, 0);
    appendU32(out, session);
    appendU16(out, 0);
    out.push_back(streaming ? 1 : 0);
    appendU16(out, crc16(out.data() + 2, out.size() - 2));
    return out;
}

inline void validate(const TrackObservation& o) {
    // bit0..6 已定义；bit4 是单边估计，必须与曲率有效位同时置位；
    // bit5 触发 v2 编码，bit6 触发 v3 编码。
    const bool hasTrackCurvature = (o.validMask & TrackCurvatureValid) != 0;
    const bool hasFarCurvature = (o.validMask & FarCurvatureValid) != 0;
    if (o.validMask > 127 ||
        ((o.validMask & EstimatedCurvature) && !(o.validMask & CurvatureValid)) ||
        o.confidence > 1000 ||
        o.lateralMm < -1000 || o.lateralMm > 1000 ||
        o.headingMrad < -3142 || o.headingMrad > 3142 ||
        o.curvatureMilli < -20000 || o.curvatureMilli > 20000 ||
        static_cast<std::uint8_t>(o.element) > 9 ||
        (o.tagId > 7 && o.tagId != 255) ||
        o.reserved != 0 ||
        (!hasTrackCurvature && o.trackCurvatureMilli != 0) ||
        (hasTrackCurvature && (o.trackCurvatureMilli < -20000 || o.trackCurvatureMilli > 20000)) ||
        (!hasFarCurvature && o.farCurvatureMilli != 0) ||
        (hasFarCurvature && (o.farCurvatureMilli < -20000 || o.farCurvatureMilli > 20000)))
        throw std::invalid_argument("TYPE=1 observation outside protocol range");
}

// Encode a TYPE=1 frame. The sequence belongs to all business messages in one session.
inline std::vector<std::uint8_t> encodeTrack(std::uint16_t sequence, std::uint32_t session,
                                             std::uint16_t processingAgeMs,
                                             const TrackObservation& o) {
    validate(o);
    if (session == 0 || processingAgeMs > 200)
        throw std::invalid_argument("Invalid vision session or processing age");
    const bool v2 = (o.validMask & TrackCurvatureValid) != 0;
    const bool v3 = (o.validMask & FarCurvatureValid) != 0;
    std::vector<std::uint8_t> out;
    out.reserve(v3 ? kTrackV3FrameSize : kTrackFrameSize);
    out.push_back(0xa5); out.push_back(0x5a);
    out.push_back(v3 ? kVersionV3 : (v2 ? kVersionV2 : kVersion)); out.push_back(kTypeTrack);
    appendU16(out, static_cast<std::uint16_t>(v3 ? kTrackV3PayloadSize : kTrackPayloadSize));
    appendU16(out, sequence);
    appendU32(out, session);
    appendU16(out, processingAgeMs);
    appendU16(out, o.validMask);
    appendU16(out, o.confidence);
    appendI16(out, o.lateralMm);
    appendI16(out, o.headingMrad);
    appendI16(out, o.curvatureMilli);
    out.push_back(static_cast<std::uint8_t>(o.element));
    out.push_back(o.tagId);
    appendU16(out, o.distanceMm);
    if (v2 || v3) appendI16(out, o.trackCurvatureMilli);
    else appendU16(out, o.reserved);
    if (v3) appendI16(out, o.farCurvatureMilli);
    appendU16(out, crc16(out.data() + 2, out.size() - 2));
    return out;
}

// HELLO declares a new nonzero sender session. Only call while the F407 car is STOPPED.
inline std::vector<std::uint8_t> encodeHello(std::uint32_t session) {
    if (session == 0) throw std::invalid_argument("Vision session must be nonzero");
    std::vector<std::uint8_t> out;
    out.reserve(16);
    out.push_back(0xa5); out.push_back(0x5a);
    out.push_back(kVersion); out.push_back(kTypeHello);
    appendU16(out, 0);
    appendU16(out, 0); // HELLO sequence is defined as zero.
    appendU32(out, session);
    appendU16(out, 0); // HELLO age is defined as zero.
    appendU16(out, crc16(out.data() + 2, out.size() - 2));
    return out;
}

// Encode TYPE=2: tile index 0..3 followed by nine row-major cells 0..6.
inline std::vector<std::uint8_t> encodeTile(std::uint16_t sequence, std::uint32_t session,
                                             std::uint16_t processingAgeMs, std::uint8_t tileIndex,
                                             const std::array<std::uint8_t, 9>& cells) {
    // 数独块不是时敏数据：TYPE=2 不再受 200 ms 处理年龄限制。
    // processingAgeMs 仍写入线上 AGE 字段供诊断，但 F407 不会因此拒收。
    if (session == 0 || tileIndex > 3)
        throw std::invalid_argument("Invalid TYPE=2 session or tile index");
    for (const auto cell : cells) if (cell > 6) throw std::invalid_argument("TYPE=2 cell outside 0..6");
    std::vector<std::uint8_t> out;
    out.reserve(26);
    out.push_back(0xa5); out.push_back(0x5a); out.push_back(kVersion); out.push_back(kTypeSudokuTile);
    appendU16(out, static_cast<std::uint16_t>(kTilePayloadSize));
    appendU16(out, sequence); appendU32(out, session); appendU16(out, processingAgeMs);
    out.push_back(tileIndex); for (const auto cell : cells) out.push_back(cell);
    appendU16(out, crc16(out.data() + 2, out.size() - 2));
    return out;
}

inline Element obstacleElement(std::uint8_t color) {
    switch (color) {
    case 1: return Element::GreenObstacle;
    case 2: return Element::YellowObstacle;
    case 3: return Element::RedObstacle;
    default: return Element::None;
    }
}

inline std::uint16_t confidencePermille(double confidence) {
    if (!std::isfinite(confidence)) return 0;
    return static_cast<std::uint16_t>(std::clamp(std::lround(confidence * 1000.0), 0l, 1000l));
}

} // namespace vision_link
