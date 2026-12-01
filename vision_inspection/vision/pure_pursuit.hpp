#pragma once

#include <opencv2/core.hpp>
#include <algorithm>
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
    const cv::Point2f& target, float metersPerPixel, float wheelBaseMeters,
    float maxCurvatureInvM = 18.f)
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

    if (!std::isfinite(distanceSquared) || distanceSquared <= 1e-8f) {
        return result;
    }

    const float distance = std::sqrt(distanceSquared);
    float curvature = 0.f;
    if (forward > 0.f) {
        curvature = 2.f * lateral / distanceSquared;
    } else if (std::abs(lateral) > 1e-4f) {
        // U 型急弯目标点绕到侧后方（|alpha| >= 90 deg）：按 sin(alpha)=±1 连续饱和，避免断帧。
        curvature = (lateral > 0.f ? 2.f : -2.f) / distance;
        if (std::isfinite(maxCurvatureInvM) && maxCurvatureInvM > 0.f) {
            curvature = std::max(-maxCurvatureInvM, std::min(maxCurvatureInvM, curvature));
        }
    } else {
        return result;
    }

    result.lateralError = lateral;
    result.targetDistance = distance;
    result.curvature = curvature;
    result.steeringDegrees = std::atan(wheelBaseMeters * result.curvature)
        * 180.f / static_cast<float>(CV_PI);
    result.valid = true;

    return result;
}

} // namespace control