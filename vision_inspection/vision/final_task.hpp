#pragma once
#include "vision_link.hpp"
#include <cmath>
#include <algorithm>

namespace final_task {
// 只允许新鲜的、底盘已停稳且明确指定了块号的 STATUS 触发数字识别。
inline int captureTile(const vision_link::F407Status& s, std::uint64_t ageMs) {
    using namespace vision_link;
    if (!s.hasV5 || ageMs > 100 || s.lap < 2 || s.state != F407State::Run ||
        !(s.flags & Autonomous) || !(s.activeFlags & ActiveSudokuZone) ||
        (s.activeFlags & ActiveSudokuPause) || (s.motionFlags & 0xc0U) != 0x80U ||
        s.speedCmdMmps != 0 || std::abs(int(s.speedMmps)) > 15 ||
        std::abs(int(s.gyroMradS)) > 100) return -1;
    const int tile = (s.motionFlags >> 4) & 3;
    return (s.tileMask & (1U << tile)) ? -1 : tile;
}

inline bool findingPost(const vision_link::F407Status& s, std::uint64_t ageMs) {
    return s.hasV5 && ageMs <= 160 && s.lap >= 2 && (s.tileMask & 15U) == 15U &&
        s.state == vision_link::F407State::Run && (s.flags & vision_link::Autonomous) &&
        (s.motionFlags & 0xf0U) == 0x40U;
}

// 0x50 独立于正式赛的 0x40。即使请求过期，也不回退到道路/数独处理。
inline bool debugPostMode(const vision_link::F407Status& s) {
    return s.hasV5 && (s.motionFlags & 0xf0U) == vision_link::MotionDebugPost;
}
inline bool debugPostRequested(const vision_link::F407Status& s, std::uint64_t ageMs) {
    return debugPostMode(s) && ageMs <= 160 && s.lap == 2 &&
        s.state == vision_link::F407State::Run && (s.flags & vision_link::Autonomous);
}

// 只在新底盘明确请求找桩时使用，保留巡线曲率。右正图像坐标转为车体左正。
inline void postPosition(vision_link::TrackObservation& o, float forwardMm, float rightMm) {
    using namespace vision_link;
    if ((o.element != Element::YellowObstacle && o.element != Element::GreenObstacle) ||
        !std::isfinite(forwardMm) || !std::isfinite(rightMm) ||
        forwardMm < 100.f || forwardMm > 1500.f || std::abs(rightMm) > 180.f) return;
    o.validMask = (o.validMask & ~LateralValid) | DistanceValid;
    o.lateralMm = static_cast<std::int16_t>(std::lround(-rightMm));
    o.distanceMm = static_cast<std::uint16_t>(std::lround(forwardMm));
    o.tagId = 7; // 仅黄/绿元素，标识独立桩坐标，与 Tag 元素 ID 不混用。
}
}
