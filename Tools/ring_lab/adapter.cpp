/*
 * Tools/ring_lab/adapter.cpp
 *
 * Persistent binary-pipe vision adapter for Tools/ring_lab/run.py.
 * Runs the REAL project vision algorithm (img_handle.hpp + UndistInverseMapW/H
 * + vision_link::encodeTrack) with deterministic injected timestamps and zero
 * ground-truth leakage.
 */
#include <opencv2/opencv.hpp>
#include <zlib.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "img_handle.hpp"
#include "ring_motion.hpp"
#include "vision_link.hpp"

namespace {

enum CommandType : std::uint32_t {
    CMD_RESET = 1,
    CMD_FRAME = 2,
    CMD_OPEN_VIDEO = 3,
    CMD_CLOSE_VIDEO = 4,
    CMD_SAVE_LAST_PNG = 5,
    CMD_ENCODE_HELLO = 6,
    CMD_STATUS = 7,
    CMD_QUIT = 99
};

#pragma pack(push, 1)
struct ResetReq {
    float vehicle_x;
    float vehicle_y;
    float lookahead_px;
    float ring_lookahead_px;
    std::uint8_t enable_mpc;
    std::uint8_t single_edge_trusted;
    std::uint8_t single_edge_arc_extend;
    std::uint8_t publish_curvature;
    std::uint8_t publish_elements;
    std::uint8_t publish_pose;
    std::uint8_t allow_aligned_zero_exit;
    std::uint8_t render_diagnostics;
    float entry_lead_ms;
    float bezier_handle_ratio;
    float exit_handoff_m;
    float reserved_f;
};

struct FrameReq {
    std::int64_t image_us;
    float dt_sec;
    float speed_mps;
    float gyro_rad_s;
    float lookahead_px;
    float ring_lookahead_px;
    std::uint32_t session;
    std::uint16_t seq;
    std::uint16_t proc_age_ms;
    std::uint8_t speed_known;
    std::uint8_t gyro_valid;
    std::uint8_t record_video;
    std::uint8_t compressed;
};

struct FrameResp {
    std::uint8_t phase_before;
    std::uint8_t phase_after;
    std::int8_t ring_side;
    std::uint8_t measured;
    std::uint8_t seed_found;
    std::uint8_t single_edge;
    std::uint8_t mpc_active;
    std::uint8_t element;
    std::uint16_t valid_mask;
    std::int16_t wire_k_milli;
    std::uint16_t left_pts;
    std::uint16_t right_pts;
    float k_pp;
    float k_final;
    float memory_ms;
    float memory_m;
    float accum_yaw_deg;
    std::uint32_t wire_len;
    char route_source[32];
    char yaw_source[16];
    char reject_reason[32];
    std::uint8_t wire_bytes[48];
};
#pragma pack(pop)

bool readExact(void* dst, std::size_t n) {
    auto* p = static_cast<std::uint8_t*>(dst);
    while (n > 0) {
        const std::size_t got = std::fread(p, 1, n, stdin);
        if (got == 0) return false;
        p += got;
        n -= got;
    }
    return true;
}

bool writeExact(const void* src, std::size_t n) {
    return std::fwrite(src, 1, n, stdout) == n && std::fflush(stdout) == 0;
}

std::int8_t ringSideOf(bird::RingState st) {
    switch (st) {
    case bird::RingState::LeftBegin:
    case bird::RingState::LeftIn:
    case bird::RingState::LeftRunning:
    case bird::RingState::LeftOut:
    case bird::RingState::LeftEnd:
        return -1;
    case bird::RingState::RightBegin:
    case bird::RingState::RightIn:
    case bird::RingState::RightRunning:
    case bird::RingState::RightOut:
    case bird::RingState::RightEnd:
        return +1;
    default:
        return 0;
    }
}

void copyStr(char* dst, std::size_t cap, const std::string& s) {
    std::memset(dst, 0, cap);
    if (cap == 0) return;
    std::strncpy(dst, s.c_str(), cap - 1);
}

} // namespace

int main() {
    cv::setNumThreads(1);  // Cases are already parallelized by the Python pool.
    std::setvbuf(stdin, nullptr, _IOFBF, 1 << 20);
    std::setvbuf(stdout, nullptr, _IOFBF, 1 << 16);

    ProcessOptions baseOpts;
    baseOpts.mode = TrackMode::Hsv;
    baseOpts.renderDiagnostics = false;
    baseOpts.enableObstacle = false;
    baseOpts.enableZebra = false;
    baseOpts.crossFill = true;

    cv::VideoWriter rawWriter;
    cv::VideoWriter overlayWriter;
    cv::Mat lastRaw;
    cv::Mat lastOverlay;
    cv::Mat imgBuf(bird::kInputHeight, bird::kInputWidth, CV_8UC3);
    ring_motion::RingMotionBuffer motionBuf;
    bool hasPrevImgUs = false;
    std::int64_t prevImgUs = 0;
    vision_link::F407Status lastStatus{};
    bool hasLastStatus = false;

    std::uint32_t cmd = 0;
    while (readExact(&cmd, sizeof(cmd))) {
        if (cmd == CMD_QUIT) {
            std::uint32_t ok = 1;
            writeExact(&ok, sizeof(ok));
            break;
        } else if (cmd == CMD_RESET) {
            ResetReq req{};
            if (!readExact(&req, sizeof(req))) break;
            resetVisionState();
            motionBuf.reset();
            hasPrevImgUs = false;
            prevImgUs = 0;
            lastStatus = {};
            hasLastStatus = false;
            baseOpts = ProcessOptions{};
            baseOpts.mode = TrackMode::Hsv;
            baseOpts.renderDiagnostics = req.render_diagnostics != 0;
            baseOpts.vehiclePoint = {req.vehicle_x, req.vehicle_y};
            baseOpts.lookaheadPx = req.lookahead_px;
            baseOpts.ringLookaheadPx = req.ring_lookahead_px;
            baseOpts.ringEntryLeadMs = req.entry_lead_ms;
            baseOpts.ringBezierHandleRatio = req.bezier_handle_ratio;
            baseOpts.ringExitHandoffM = req.exit_handoff_m;
            baseOpts.enableMpc = req.enable_mpc != 0;
            baseOpts.singleEdgeTrusted = req.single_edge_trusted != 0;
            baseOpts.singleEdgePreview = req.single_edge_trusted != 0 || req.single_edge_arc_extend != 0;
            baseOpts.singleEdgeArcExtend = req.single_edge_arc_extend != 0;
            baseOpts.crossFill = true;
            baseOpts.enableObstacle = false;
            baseOpts.enableZebra = false;
            baseOpts.ringAllowAlignedZeroExit = req.allow_aligned_zero_exit != 0;
            baseOpts.curvature.enabled = req.publish_curvature != 0;
            baseOpts.curvature.publishElements = req.publish_elements != 0;
            baseOpts.curvature.publishPose = req.publish_pose != 0;
            baseOpts.curvature.publishSingleEdge = true;
            std::uint32_t ok = 1;
            if (!writeExact(&ok, sizeof(ok))) break;
        } else if (cmd == CMD_OPEN_VIDEO) {
            std::uint32_t rawLen = 0, ovLen = 0;
            float fps = 18.f;
            if (!readExact(&fps, sizeof(fps)) ||
                !readExact(&rawLen, sizeof(rawLen)) ||
                !readExact(&ovLen, sizeof(ovLen))) break;
            std::string rawPath(rawLen, '\0'), ovPath(ovLen, '\0');
            if (rawLen > 0 && !readExact(rawPath.data(), rawLen)) break;
            if (ovLen > 0 && !readExact(ovPath.data(), ovLen)) break;
            if (rawWriter.isOpened()) rawWriter.release();
            if (overlayWriter.isOpened()) overlayWriter.release();
            const int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
            if (!rawPath.empty()) {
                rawWriter.open(rawPath, fourcc, fps, cv::Size(bird::kInputWidth, bird::kInputHeight));
            }
            if (!ovPath.empty()) {
                overlayWriter.open(ovPath, fourcc, fps, cv::Size(bird::kInputWidth, bird::kInputHeight));
            }
            std::uint32_t ok = 1;
            if (!writeExact(&ok, sizeof(ok))) break;
        } else if (cmd == CMD_CLOSE_VIDEO) {
            if (rawWriter.isOpened()) rawWriter.release();
            if (overlayWriter.isOpened()) overlayWriter.release();
            std::uint32_t ok = 1;
            if (!writeExact(&ok, sizeof(ok))) break;
        } else if (cmd == CMD_SAVE_LAST_PNG) {
            std::uint32_t rawLen = 0, ovLen = 0;
            if (!readExact(&rawLen, sizeof(rawLen)) || !readExact(&ovLen, sizeof(ovLen))) break;
            std::string rawPath(rawLen, '\0'), ovPath(ovLen, '\0');
            if (rawLen > 0 && !readExact(rawPath.data(), rawLen)) break;
            if (ovLen > 0 && !readExact(ovPath.data(), ovLen)) break;
            if (!rawPath.empty() && !lastRaw.empty()) cv::imwrite(rawPath, lastRaw);
            if (!ovPath.empty() && !lastOverlay.empty()) cv::imwrite(ovPath, lastOverlay);
            std::uint32_t ok = 1;
            if (!writeExact(&ok, sizeof(ok))) break;
        } else if (cmd == CMD_ENCODE_HELLO) {
            std::uint32_t session = 0;
            if (!readExact(&session, sizeof(session))) break;
            const auto hello = vision_link::encodeHello(session);
            const std::uint32_t hlen = static_cast<std::uint32_t>(hello.size());
            if (!writeExact(&hlen, sizeof(hlen)) || !writeExact(hello.data(), hlen)) break;
        } else if (cmd == CMD_STATUS) {
            std::int64_t rxUs = 0;
            std::uint32_t slen = 0;
            if (!readExact(&rxUs, sizeof(rxUs)) || !readExact(&slen, sizeof(slen))) break;
            if (slen > 256) break;
            std::vector<std::uint8_t> sbuf(slen);
            if (slen > 0 && !readExact(sbuf.data(), slen)) break;
            vision_link::F407Status parsed{};
            std::uint32_t decoded = 0;
            if (vision_link::decodeStatus(sbuf.data(), sbuf.size(), parsed)) {
                motionBuf.push(parsed, rxUs);
                lastStatus = parsed;
                hasLastStatus = true;
                decoded = 1;
            }
            if (!writeExact(&decoded, sizeof(decoded))) break;
        } else if (cmd == CMD_FRAME) {
            FrameReq req{};
            if (!readExact(&req, sizeof(req))) break;
            const std::size_t imgBytes = static_cast<std::size_t>(bird::kInputWidth) * bird::kInputHeight * 3;
            if (req.compressed) {
                std::uint32_t len = 0;
                if (!readExact(&len, sizeof(len)) || !len || len > compressBound(imgBytes)) break;
                std::vector<unsigned char> packed(len);
                uLongf size = imgBytes;
                if (!readExact(packed.data(), len) ||
                    uncompress(imgBuf.data, &size, packed.data(), len) != Z_OK || size != imgBytes) break;
            } else if (!readExact(imgBuf.data, imgBytes)) break;

            ProcessOptions opts = baseOpts;
            opts.imageTimestampUs = req.image_us;
            opts.frameDtSec = req.dt_sec;
            if (!motionBuf.empty()) {
                if (hasPrevImgUs) {
                    opts.ringMotion = motionBuf.delta(prevImgUs, req.image_us);
                } else {
                    (void)motionBuf.delta(req.image_us, req.image_us);
                    opts.ringMotion = {};
                }
                if (opts.ringMotion.valid) {
                    opts.ringSpeedMps = opts.ringMotion.speedMps;
                    opts.ringSpeedKnown = true;
                    opts.gyroRateRadSec = opts.ringMotion.gyroRateRadSec;
                    opts.gyroRateValid = opts.ringMotion.gyroFresh;
                } else if (opts.ringMotion.source == ring_motion::MotionSource::Stale) {
                    opts.ringSpeedMps = 0.f;
                    opts.ringSpeedKnown = false;
                    opts.gyroRateRadSec = 0.f;
                    opts.gyroRateValid = false;
                } else {
                    opts.ringSpeedMps = req.speed_mps;
                    opts.ringSpeedKnown = req.speed_known != 0;
                    opts.gyroRateRadSec = req.gyro_rad_s;
                    opts.gyroRateValid = req.gyro_valid != 0;
                }
                if (hasLastStatus && lastStatus.hasV4) {
                    if (lastStatus.lap1LookaheadPx > 0) opts.lookaheadPx = static_cast<float>(lastStatus.lap1LookaheadPx);
                    if (lastStatus.lap1RingLookaheadPx > 0) opts.ringLookaheadPx = static_cast<float>(lastStatus.lap1RingLookaheadPx);
                }
            } else {
                opts.ringSpeedMps = req.speed_mps;
                opts.ringSpeedKnown = req.speed_known != 0;
                opts.gyroRateRadSec = req.gyro_rad_s;
                opts.gyroRateValid = req.gyro_valid != 0;
                if (req.lookahead_px > 0.f) opts.lookaheadPx = req.lookahead_px;
                if (req.ring_lookahead_px > 0.f) opts.ringLookaheadPx = req.ring_lookahead_px;
            }
            prevImgUs = req.image_us;
            hasPrevImgUs = true;
            opts.renderDiagnostics = baseOpts.renderDiagnostics || (req.record_video != 0) ||
                                     overlayWriter.isOpened();

            const FrameResult res = img_handle(imgBuf, false, opts);

            if (req.record_video || rawWriter.isOpened()) {
                lastRaw = imgBuf.clone();
                if (rawWriter.isOpened()) rawWriter.write(lastRaw);
            }
            if (req.record_video || overlayWriter.isOpened()) {
                lastOverlay = res.overlay.empty() ? imgBuf.clone() : res.overlay.clone();
                if (overlayWriter.isOpened()) overlayWriter.write(lastOverlay);
            }

            FrameResp resp{};
            resp.phase_before = static_cast<std::uint8_t>(res.ringBefore);
            resp.phase_after = static_cast<std::uint8_t>(res.ring);
            resp.ring_side = ringSideOf(res.ring);
            resp.measured = res.routeMeasured ? 1 : 0;
            resp.seed_found = res.seedFound ? 1 : 0;
            resp.single_edge = res.singleEdge ? 1 : 0;
            resp.mpc_active = res.mpcActive ? 1 : 0;
            resp.element = static_cast<std::uint8_t>(res.wireObservation.element);
            resp.valid_mask = res.wireObservation.validMask;
            resp.wire_k_milli = res.wireObservation.curvatureMilli;
            resp.left_pts = static_cast<std::uint16_t>(std::min<std::size_t>(res.leftPoints, 65535));
            resp.right_pts = static_cast<std::uint16_t>(std::min<std::size_t>(res.rightPoints, 65535));
            resp.k_pp = res.ppCurvatureRaw;
            resp.k_final = res.finalCurvature;
            resp.memory_ms = res.memoryAgeMs;
            resp.memory_m = res.memoryTravelM;
            resp.accum_yaw_deg = res.ringAccumYawDeg;
            copyStr(resp.route_source, sizeof(resp.route_source), res.selectedSide);
            copyStr(resp.yaw_source, sizeof(resp.yaw_source), res.ringYawSource);
            copyStr(resp.reject_reason, sizeof(resp.reject_reason), res.ringRejectReason);

            try {
                const std::uint16_t age = std::min<std::uint16_t>(req.proc_age_ms, 200);
                const auto wire = vision_link::encodeTrack(req.seq, req.session, age, res.wireObservation);
                resp.wire_len = static_cast<std::uint32_t>(std::min<std::size_t>(wire.size(), sizeof(resp.wire_bytes)));
                std::memcpy(resp.wire_bytes, wire.data(), resp.wire_len);
            } catch (...) {
                resp.wire_len = 0;
            }

            if (!writeExact(&resp, sizeof(resp))) break;
        } else {
            break;
        }
    }
    if (rawWriter.isOpened()) rawWriter.release();
    if (overlayWriter.isOpened()) overlayWriter.release();
    return 0;
}
