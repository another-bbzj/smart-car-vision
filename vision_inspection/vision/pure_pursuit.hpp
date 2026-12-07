#pragma once

#include <opencv2/core.hpp>
#include <cmath>

namespace control {

struct PurePursuitResult {
    bool valid = false;
    float lateralError = 0.f;       // 米，右侧为正
    float targetDistance = 0.f;     // 米，车辆到目标点的直线距离
    float curvature = 0.f;         // 1/米，右转为正
    float steeringDegrees = 0.f;   // 度，右转为正
};

// 控制量计算阶段：用车辆参考点到预瞄点的几何关系计算曲率和转角。
// 这里只返回数值，不发送舵机/电机命令；调用者仍须使用实车标定参数。
inline PurePursuitResult calculatePurePursuit(const cv::Point2f& vehicle,
    const cv::Point2f& target, float metersPerPixel, float wheelBaseMeters)
{
    PurePursuitResult result;

    if (!std::isfinite(metersPerPixel) || metersPerPixel <= 0.f ||
        !std::isfinite(wheelBaseMeters) || wheelBaseMeters <= 0.f) {
        return result;
    }

    // 鸟瞰坐标：x 向右，y 向下；车辆前方为图像上方。
    const float lateral = (target.x - vehicle.x) * metersPerPixel;
    const float forward = (vehicle.y - target.y) * metersPerPixel;
    const float distanceSquared = lateral * lateral + forward * forward;

    if (!std::isfinite(distanceSquared) || forward <= 0.f || distanceSquared <= 1e-8f) {
        return result;
    }

    result.lateralError = lateral;
    result.targetDistance = std::sqrt(distanceSquared);
    result.curvature = 2.f * lateral / distanceSquared;
    result.steeringDegrees = std::atan(wheelBaseMeters * result.curvature)
        * 180.f / static_cast<float>(CV_PI);
    result.valid = true;

    return result;
}

// 前馈曲率与 Pure Pursuit 曲率混合，含方向冲突保护：
// PP 已明确转向（|κ| >= 0.15 /m）且前方路径曲率符号相反时，仅采用 PP 避免反打。
inline float blendCurvature(float ppCurvature, float pathCurvature, float weight) {
    if (!std::isfinite(ppCurvature)) return 0.f;
    if (!std::isfinite(pathCurvature)) return ppCurvature;
    const float w = weight < 0.f ? 0.f : (weight > 1.f ? 1.f : weight);
    constexpr float kConflictThreshold = 0.15f;
    if (ppCurvature * pathCurvature < 0.f && std::abs(ppCurvature) >= kConflictThreshold) {
        return ppCurvature;
    }
    return w * pathCurvature + (1.f - w) * ppCurvature;
}

} // namespace control