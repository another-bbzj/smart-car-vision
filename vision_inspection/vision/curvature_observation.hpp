#pragma once

#include "pure_pursuit.hpp"
#include "vision_link.hpp"
#include <cmath>

namespace vision_link {

// 曲率上报配置。默认关闭；只有确认鸟瞰尺度、车辆参考点和左右方向后才启用。
struct CurvatureOptions {
    bool enabled = false;
    // 允许把单边补线估计按 bit4 上报。控制端只把它当降级曲率：
    // 0.18 m/s 上限、不刷新丢线计时、不用于发车和确认断路接回。
    bool publishSingleEdge = false;
    // 允许环岛/十字等元素阶段继续上报曲率。默认关闭（保守策略）；
    // 现场测元素时用 --publish-elements 手动打开。
    bool publishElements = false;
    // 允许发布道路系横向偏差 (bit0) 与航向误差 (bit1)。
    bool publishPose = false;
    // 单独允许发布赛道几何曲率 (bit5, TYPE=1 v2)。MPC 模式下 bit0/bit1 会被关闭
    // 防止 F407 切回 LQR 位置环，但 bit5 仍应发布：F407 只用它做速度降档，
    // 不能用含横向纠偏分量的转向曲率 (bit2) 判断弯道，否则车一偏中线就误减速。
    bool publishTrackCurvature = false;
};

// 将 Pure Pursuit 的右转正曲率转换成 TYPE=1 的左转正、千分之一每米整数。
// 每次先清除旧曲率有效位，防止丢线后沿用旧结果。其他元素字段保持原值。
// ordinaryTrack=false 时不发布有效曲率：十字、环岛、断路尚需专门路线验证。
// estimated=true 表示这是单边补线估计，只有显式允许时才上报，并置 bit4。
// 返回 true 只表示输入通过软件门禁，不表示相机已经实车标定。
inline bool mapCurvature(const control::PurePursuitResult& pp, bool seedFound,
                         bool previewFound, bool ordinaryTrack, const CurvatureOptions& options,
                         TrackObservation& observation, bool estimated = false) {
    observation.validMask &= static_cast<std::uint16_t>(~(CurvatureValid | EstimatedCurvature));
    observation.curvatureMilli = 0;
    if (observation.element == Element::None) observation.confidence = 0;
    if (!options.enabled || !seedFound || !previewFound || !ordinaryTrack || !pp.valid ||
        (estimated && !options.publishSingleEdge) ||
        !std::isfinite(pp.curvature) || !std::isfinite(pp.targetDistance) || pp.targetDistance <= 0 ||
        !std::isfinite(pp.lateralError) || !std::isfinite(pp.steeringDegrees)) return false;
    const double value = -static_cast<double>(pp.curvature) * 1000.0;
    // 越界不裁剪：裁剪会改变目标路径，应交给控制端按无效观测处理。
    if (value < -20000.0 || value > 20000.0) return false;
    observation.curvatureMilli = static_cast<std::int16_t>(std::lround(value));
    observation.validMask |= CurvatureValid;
    if (estimated) {
        // 单边估计固定标记并按控制端约定使用 450，不冒充双边实测的 1000；
        // 有路障元素时保留检测置信度（不低于 450），避免单边帧压低路障识别分。
        observation.validMask |= EstimatedCurvature;
        if (observation.element == Element::None) observation.confidence = 450;
        else observation.confidence = std::max<std::uint16_t>(observation.confidence, 450);
        return true;
    }
    // v1 只有一个共用 confidence。无路障时 1000 表示门禁通过，而非统计概率；
    // 有路障时保留检测分数，避免覆盖颜色可信程度。
    if (observation.element == Element::None) observation.confidence = 1000;
    return true;
}

// 写入道路 Frenet 位姿误差（左正/逆时针正）与赛道本体曲率（右正转左正，TYPE=1 v2 bit5）。
// 每次先清除旧 bit0/bit1/bit5，仅在主曲率门禁通过且非单边估计时发布。
inline void mapRoadPose(bool poseValid, float lateralMeters, float headingRad,
                        float trackCurvatureInvM, bool trackCurvatureValid,
                        bool publishedCurvature, bool estimated,
                        const CurvatureOptions& options, TrackObservation& observation) {
    observation.validMask &= static_cast<std::uint16_t>(
        ~(LateralValid | HeadingValid | TrackCurvatureValid));
    observation.lateralMm = 0;
    observation.headingMrad = 0;
    observation.trackCurvatureMilli = 0;

    if (!options.enabled || !publishedCurvature || estimated) return;

    const bool wantTrackCurvature = options.publishPose || options.publishTrackCurvature;
    if (options.publishPose && poseValid && std::isfinite(lateralMeters) && std::isfinite(headingRad)) {
        const long latMm = std::lround(static_cast<double>(lateralMeters) * 1000.0);
        const long hdgMrad = std::lround(static_cast<double>(headingRad) * 1000.0);
        if (latMm >= -1000 && latMm <= 1000) {
            observation.lateralMm = static_cast<std::int16_t>(latMm);
            observation.validMask |= LateralValid;
        }
        if (hdgMrad >= -3142 && hdgMrad <= 3142) {
            observation.headingMrad = static_cast<std::int16_t>(hdgMrad);
            observation.validMask |= HeadingValid;
        }
    }

    if (wantTrackCurvature && trackCurvatureValid && std::isfinite(trackCurvatureInvM)) {
        const long tkMilli = std::lround(-static_cast<double>(trackCurvatureInvM) * 1000.0);
        if (tkMilli >= -20000 && tkMilli <= 20000) {
            observation.trackCurvatureMilli = static_cast<std::int16_t>(tkMilli);
            observation.validMask |= TrackCurvatureValid;
        }
    }
}

} // namespace vision_link
