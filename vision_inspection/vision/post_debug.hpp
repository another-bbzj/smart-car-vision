#pragma once
#include "final_task.hpp"
#include "img_handle.hpp"

namespace final_task {

// 空场只允许一枚黄/绿圆盘。从原始 BGR 独立检测，不使用赛道种子、补线或上一帧路障。
class DebugPostDetector {
    obstacle::Config config_;
    obstacle::Stabilizer stabilizer_;
    std::uint64_t lastMs_ = 0;
    std::uint32_t session_ = 0;
    std::uint8_t epoch_ = 0;
public:
    DebugPostDetector() : config_([] {
        obstacle::Config c;
        c.maxMissedFrames = 0;    // 丢失后必须重新三帧确认
        c.maxAspectRatio = 4.;   // 远处平贴圆盘投影为扁椭圆
        return c;
    }()), stabilizer_(config_) {}

    void reset() { stabilizer_.reset(); }

    FrameResult process(const cv::Mat& image, const cv::Point2f& vehicle, bool render,
                        const vision_link::F407Status& status, std::uint64_t ageMs, std::uint64_t nowMs) {
        FrameResult out;
        out.selectedSide = "POST_DEBUG";
        if (!debugPostRequested(status, ageMs) || image.type() != CV_8UC3 ||
            image.cols != config::kInputWidth || image.rows != config::kInputHeight) {
            reset();
            return out;
        }
        if (nowMs - lastMs_ > 160 || session_ != status.boundSession || epoch_ != status.motionEpoch)
            reset();
        lastMs_ = nowMs;
        session_ = status.boundSession;
        epoch_ = status.motionEpoch;
        auto obs = obstacle::detect(image, config_, {}, render);
        out.overlay = obs.overlay;
        if (obs.candidates.size() != 1 || (obs.primary.color != obstacle::Color::Yellow &&
                                           obs.primary.color != obstacle::Color::Green &&
                                           obs.primary.color != obstacle::Color::Red)) {
            reset();
            return out;
        }
        // 用地面标定粗筛直径 10 cm 的盘，排除小色点、大色块与画面边缘截断。
        const auto& box = obs.primary.bbox;
        const int y = cvRound(obs.primary.center.y);
        const float widthMm = std::abs(UndistInverseMapW[y][box.br().x-1] -
                                       UndistInverseMapW[y][box.x]) * config::kMetersPerPixel * 1000.f;
        if (box.x <= 0 || box.y <= 0 || box.br().x >= image.cols || box.br().y >= image.rows ||
            !(widthMm >= 45.f && widthMm <= 165.f)) {
            reset();
            return out;
        }
        obstacle_nav::calibrateObstacles(obs, vehicle, nullptr, 0.f);
        const auto& post = obs.primary;
        vision_link::TrackObservation wire;
        wire.element = post.color == obstacle::Color::Yellow ? vision_link::Element::YellowObstacle
                     : post.color == obstacle::Color::Green ? vision_link::Element::GreenObstacle
                                                            : vision_link::Element::RedObstacle;
        // 盲盒桩位允许红/黄/绿任意颜色圆盘：与正常障碍同口径校验后直接输出 tag_id=7 坐标。
        if (post.distanceValid && std::isfinite(post.forwardDistanceMm) &&
            std::isfinite(post.lateralOffsetMm) && post.forwardDistanceMm >= 100.f &&
            post.forwardDistanceMm <= 1500.f && std::abs(post.lateralOffsetMm) <= 180.f) {
            wire.validMask = static_cast<std::uint16_t>(
                (wire.validMask & ~vision_link::LateralValid) | vision_link::DistanceValid);
            wire.lateralMm = static_cast<std::int16_t>(std::lround(-post.lateralOffsetMm));
            wire.distanceMm = static_cast<std::uint16_t>(std::lround(post.forwardDistanceMm));
            wire.tagId = 7;
        }
        if (!(wire.validMask & vision_link::DistanceValid)) {
            reset();
            return out;
        }
        wire.confidence = vision_link::confidencePermille(post.confidence);
        out.obstacles = stabilizer_.update(std::move(obs));
        if (out.obstacles.primary.stable) out.wireObservation = wire;
        return out;
    }
};
} // namespace final_task
