#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include "bird_view.hpp"
#include "ring_geometry.hpp"
#include "track_config.hpp"

namespace virtual_edge {

enum class Kind { None = 0, Cross, RingIn, RingOut, YellowBypass, Corner };
enum class Phase { Idle = 0, Candidate, Committed, Tracking, Released };

inline const char* kindName(Kind k) {
    switch (k) {
    case Kind::Cross: return "CROSS";
    case Kind::Corner: return "CORNER";
    case Kind::RingIn: return "RING_IN";
    case Kind::RingOut: return "RING_OUT";
    case Kind::YellowBypass: return "YELLOW_BYPASS";
    default: return "NONE";
    }
}

inline const char* phaseName(Phase p) {
    switch (p) {
    case Phase::Candidate: return "CANDIDATE";
    case Phase::Committed: return "COMMITTED";
    case Phase::Tracking: return "TRACKING";
    case Phase::Released: return "RELEASED";
    default: return "IDLE";
    }
}

// 刚体 SE(2) 逆变换推进：
// 鸟瞰系与车体固连（车头朝 -y，右为 +x）。车辆在 dt 内前进 dsPx（像素）、右转 dthetaRad（弧度，
// 与 Pure Pursuit 右正曲率约定一致）时，固定在赛道上的点相对车体先绕 vehiclePoint 逆时针转 -dthetaRad，
// 再沿 +y 方向向车靠近 dsPx。
inline cv::Point2f propagatePointSE2(const cv::Point2f& pt, const cv::Point2f& vehiclePoint,
                                     float dsPx, float dthetaRad) {
    const float dx = pt.x - vehiclePoint.x;
    const float dy = pt.y - vehiclePoint.y;
    const float c = std::cos(-dthetaRad);
    const float s = std::sin(-dthetaRad);
    return {vehiclePoint.x + dx * c - dy * s,
            vehiclePoint.y + dx * s + dy * c + dsPx};
}

inline std::vector<cv::Point2f> propagatePolylineSE2(const std::vector<cv::Point2f>& src,
                                                     const cv::Point2f& vehiclePoint,
                                                     float dsPx, float dthetaRad) {
    std::vector<cv::Point2f> out;
    out.reserve(src.size());
    for (const auto& pt : src) {
        const cv::Point2f moved = propagatePointSE2(pt, vehiclePoint, dsPx, dthetaRad);
        // 裁剪已经完全滑到车尾后方的旧点，保持折线始终处于车辆前向视野内。
        if (moved.y <= vehiclePoint.y + 45.f && moved.y >= -260.f &&
            moved.x >= -260.f && moved.x <= static_cast<float>(bird::kWidth) + 260.f) {
            out.push_back(moved);
        }
    }
    return out;
}

// 环岛专用精确米制刚体运动学逆变换：
// 车体米制坐标系：x 向前、y 向右，转角 theta = dYawRightRad 右正。
// 车体沿常曲率圆弧走过 (dsM, theta) 的平移向量：
//   t = ds * (sin(theta)/theta, (1 - cos(theta))/theta)   (|theta| < 1e-4 时取泰勒极限)
// 赛道静态点在新车体坐标系下更新为：
//   p_new = R(-theta) * (p_old - t)
// 其中 R(-theta) 把车前点在右转 +theta 后转到车体左侧 (-y)。
inline cv::Point2f propagatePointKinematicMetric(const cv::Point2f& pt,
                                                 const cv::Point2f& vehiclePoint,
                                                 float dsM,
                                                 float dYawRightRad,
                                                 float metersPerPixel = config::kMetersPerPixel) {
    const double mpp = static_cast<double>(metersPerPixel);
    const double ox = (static_cast<double>(vehiclePoint.y) - static_cast<double>(pt.y)) * mpp; // x forward (m)
    const double oy = (static_cast<double>(pt.x) - static_cast<double>(vehiclePoint.x)) * mpp; // y right (m)
    const double ds = static_cast<double>(dsM);
    const double th = static_cast<double>(dYawRightRad);

    double tx = 0.0, ty = 0.0;
    if (std::abs(th) < 1e-4) {
        const double th2 = th * th;
        tx = ds * (1.0 - th2 / 6.0);
        ty = ds * (0.5 * th - (th * th2) / 24.0);
    } else {
        tx = ds * (std::sin(th) / th);
        ty = ds * ((1.0 - std::cos(th)) / th);
    }

    const double rx = ox - tx;
    const double ry = oy - ty;
    const double c = std::cos(th);
    const double s = std::sin(th);
    // R(-th) = [[cos(th), sin(th)], [-sin(th), cos(th)]] in (x=fwd, y=right)
    const double nx = c * rx + s * ry;
    const double ny = -s * rx + c * ry;
    return {static_cast<float>(static_cast<double>(vehiclePoint.x) + ny / mpp),
            static_cast<float>(static_cast<double>(vehiclePoint.y) - nx / mpp)};
}

inline std::vector<cv::Point2f> propagatePolylineKinematicMetric(const std::vector<cv::Point2f>& src,
                                                                 const cv::Point2f& vehiclePoint,
                                                                 float dsM,
                                                                 float dYawRightRad,
                                                                 float metersPerPixel = config::kMetersPerPixel) {
    std::vector<cv::Point2f> out;
    out.reserve(src.size());
    for (const auto& pt : src) {
        const cv::Point2f moved = propagatePointKinematicMetric(pt, vehiclePoint, dsM, dYawRightRad, metersPerPixel);
        if (moved.y <= vehiclePoint.y + 45.f && moved.y >= -260.f &&
            moved.x >= -260.f && moved.x <= static_cast<float>(bird::kWidth) + 260.f) {
            out.push_back(moved);
        }
    }
    return out;
}

// 在正式转入前保存同一组实测地标。预测只移动车体系坐标，不刷新观测时间。
struct RingApproachMemory {
    using Stamp = std::chrono::steady_clock::time_point;
    int side = 0;
    bool confirmed = false;
    Stamp seen{}, stepped{};
    float traveled = 0.f;
    cv::Point2f turn;
    ring_geo::RingIslandInfo island;
    ring_geo::RingUpperOuterInfo rim;

    void advance(Stamp now, const cv::Point2f& vehicle, float ds, float yaw, bool valid) {
        if (!side || now == stepped) return;
        if (!valid || now < stepped || now - stepped > std::chrono::milliseconds(100) ||
            now - seen > std::chrono::milliseconds(450) ||
            !std::isfinite(ds) || ds < -0.005f || ds > 0.25f ||
            !std::isfinite(yaw) || std::abs(yaw) > 0.5f || traveled + std::abs(ds) > 0.65f) {
            *this = {};
            return;
        }
        stepped = now;
        traveled += std::abs(ds);
        auto move = [&](cv::Point2f& p) { p = propagatePointKinematicMetric(p, vehicle, ds, yaw); };
        move(turn);
        move(island.center);
        move(rim.farCorner);
        for (auto& pt : rim.birdArc) move(pt);
        if (remaining(vehicle) < -0.08f || (rim.farCorner.y >= vehicle.y) ||
            side * (island.center.x - vehicle.x) <= 0.f) *this = {};
    }

    void observe(Stamp now, const cv::Point2f& vehicle, int direction,
                 const ring_geo::RingIslandInfo& circle, const ring_geo::RingUpperOuterInfo& upper,
                 bool pairedMouth) {
        if (!direction || !circle.valid || !upper.valid || upper.birdArc.size() < 6 ||
            !std::isfinite(circle.radius) || circle.radius < 60.f || circle.radius > 240.f ||
            direction * (circle.center.x - vehicle.x) <= 0.f ||
            upper.farCorner.y >= circle.center.y || (side && seen == now)) return;
        const bool consistent = side == direction && cv::norm(circle.center - island.center) < 42.f &&
            std::abs(circle.radius - island.radius) < 32.f &&
            cv::norm(upper.farCorner - rim.farCorner) < 65.f;
        if (side && !consistent && confirmed) {
            *this = {};
            return;
        }
        confirmed = consistent || pairedMouth;
        side = direction;
        stepped = seen = now;
        traveled = 0.f;
        // 起弯点与 UnifiedRingGuide 的距离定义一致，外角只是补线锚点，不能直接追它。
        turn = {circle.center.x - side * (circle.radius + config::kRoadHalfWidth),
                circle.center.y + 0.55f * circle.radius};
        island.valid = true;
        island.leftRing = direction < 0;
        island.center = circle.center;
        island.radius = circle.radius;
        rim = upper;
    }

    float remaining(const cv::Point2f& vehicle) const {
        return (vehicle.y - turn.y) * config::kMetersPerPixel;
    }

    bool reachable(const cv::Point2f& vehicle, float leadM) const {
        return confirmed && side && remaining(vehicle) >= -0.08f &&
            remaining(vehicle) <= std::clamp(leadM, 0.f, 0.14f) &&
            std::abs(turn.x - vehicle.x) < 0.85f * config::kRoadHalfWidth &&
            rim.farCorner.y < vehicle.y - 45.f;
    }
};

// 在按纵坐标有序（近到远）的折线上插值给定 y 对应的 x。
inline bool sampleXAtY(const std::vector<cv::Point2f>& line, float y, float& xOut) {
    if (line.size() < 2) return false;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const float y0 = line[i].y, y1 = line[i + 1].y;
        const float lo = std::min(y0, y1), hi = std::max(y0, y1);
        if (y >= lo && y <= hi && std::abs(y1 - y0) > 1e-3f) {
            const float alpha = (y - y0) / (y1 - y0);
            xOut = line[i].x + alpha * (line[i + 1].x - line[i].x);
            return true;
        }
    }
    return false;
}

// 距离加权 2-DoF 横向 + 小角度互补重锚（抗 120° 广角远端像素拉伸噪点）：
// 仅修正直边或可见外墙可观测的横向平移 dx 与微偏航 dtheta，绝不改动纵向进度 s（尊重孔径问题 C1）。
// 返回估算的原始横向 RMS 残差（像素）；若重叠点不足返回 -1。
inline float reanchorLateral2DoF(std::vector<cv::Point2f>& virtualEdge,
                                 const std::vector<cv::Point2f>& measuredEdge,
                                 const cv::Point2f& vehiclePoint,
                                 float& appliedDxOut,
                                 float& appliedDthetaOut,
                                 float gainK = 0.18f,
                                 float maxShiftPx = 3.0f,
                                 float maxRotRad = 0.025f) {
    appliedDxOut = 0.f;
    appliedDthetaOut = 0.f;
    if (virtualEdge.size() < 4 || measuredEdge.size() < 4) return -1.f;

    double sumW = 0.0, sumWR = 0.0, sumWY = 0.0, sumWR2 = 0.0;
    struct Sample { float y, r, w; };
    std::vector<Sample> samples;
    samples.reserve(measuredEdge.size());

    for (const auto& mp : measuredEdge) {
        float vx = 0.f;
        if (!sampleXAtY(virtualEdge, mp.y, vx)) continue;
        const float r = mp.x - vx;
        if (std::abs(r) > 32.f) continue; // 拒野值，防止角点张口/岔路把整条虚拟边拽歪
        const float fwdPx = std::max(0.f, vehiclePoint.y - mp.y);
        // 距离反比降权：近处 1 px ≈ 2.3 mm 权重高，远处 120° 畸变锯齿降权。
        const float w = 1.f / (1.f + (fwdPx / 180.f) * (fwdPx / 180.f));
        samples.push_back({mp.y, r, w});
        sumW += w;
        sumWR += w * r;
        sumWY += w * mp.y;
        sumWR2 += w * r * r;
    }
    if (samples.size() < 4 || sumW <= 1e-6) return -1.f;

    const float meanR = static_cast<float>(sumWR / sumW);
    const float meanY = static_cast<float>(sumWY / sumW);
    const float rmsR = static_cast<float>(std::sqrt(sumWR2 / sumW));

    double covYR = 0.0, varY = 0.0;
    for (const auto& s : samples) {
        const double dy = s.y - meanY;
        const double dr = s.r - meanR;
        covYR += s.w * dy * dr;
        varY += s.w * dy * dy;
    }
    float slopeDelta = 0.f;
    if (varY > 400.0) { // 至少约 20 px 纵向跨度才估计旋转，避免短段噪声
        slopeDelta = static_cast<float>(covYR / varY);
    }

    const float dxApply = std::clamp(gainK * meanR, -maxShiftPx, maxShiftPx);
    const float dthApply = std::clamp(gainK * slopeDelta, -maxRotRad, maxRotRad);
    appliedDxOut = dxApply;
    appliedDthetaOut = dthApply;

    for (auto& pt : virtualEdge) {
        pt.x += dxApply + dthApply * (pt.y - meanY);
    }
    return rmsR;
}

inline void applyLateralDelta(std::vector<cv::Point2f>& line, float dx, float dth, float refY) {
    if (std::abs(dx) < 1e-5f && std::abs(dth) < 1e-5f) return;
    for (auto& pt : line) pt.x += dx + dth * (pt.y - refY);
}

// 交接平滑混合：虚拟轨道释放回切实测中线时，在若干帧内按 y 匹配做线性插值过渡，消除曲率阶跃。
inline std::vector<cv::Point2f> blendCenterLines(const std::vector<cv::Point2f>& virtualCenter,
                                                 const std::vector<cv::Point2f>& measuredCenter,
                                                 float virtualWeight) {
    virtualWeight = std::clamp(virtualWeight, 0.f, 1.f);
    if (virtualWeight <= 0.01f || virtualCenter.size() < 3) return measuredCenter;
    if (measuredCenter.size() < 3) return virtualCenter;
    std::vector<cv::Point2f> out;
    out.reserve(measuredCenter.size());
    for (const auto& mp : measuredCenter) {
        float vx = 0.f;
        if (sampleXAtY(virtualCenter, mp.y, vx)) {
            out.emplace_back(mp.x * (1.f - virtualWeight) + vx * virtualWeight, mp.y);
        } else {
            out.push_back(mp);
        }
    }
    return out;
}

struct Snapshot {
    Kind kind = Kind::None;
    Phase phase = Phase::Idle;
    int side = 0;
    float traveledM = 0.f;
    float lateralResidualPx = 0.f;
    int missedFrames = 0;
    bool active() const { return phase == Phase::Committed || phase == Phase::Tracking; }
};

// 赛道系持久虚拟边线跟踪器（严格与 sampleL/sampleR 通道隔离）：
// 生命周期：Idle -> Candidate -> Committed -> Tracking -> Released/Idle
// 守卫：禁止单帧误提交（可配 confirmRequired），禁止单帧抖动致死（collisionStreak>=2 才安全撤销），
//      严格硬超时与弧长耗尽释放（防止错误提交锁死）。
class VirtualTrack {
public:
    void reset() {
        kind_ = Kind::None;
        phase_ = Phase::Idle;
        side_ = 0;
        virtualL_.clear();
        virtualR_.clear();
        virtualCenter_.clear();
        anchorA_ = {0.f, 0.f};
        anchorB_ = {0.f, 0.f};
        islandCenter_ = {0.f, 0.f};
        islandRadiusPx_ = 0.f;
        hasIslandCenter_ = false;
        traveledM_ = 0.f;
        lastCurvature_ = 0.f;
        lastReleasedCenter_.clear();
        lateralResidualPx_ = 0.f;
        confirmStreak_ = 0;
        missedFrames_ = 0;
        collisionStreak_ = 0;
        blendRemaining_ = 0;
        hasLastStep_ = false;
    }

    // 收到新一帧通过几何校验的补线时更新/提交；未达 confirmRequired 时停在 Candidate，不误提交。
    void observeMeasured(Kind kind, int side,
                         const std::vector<cv::Point2f>& vL,
                         const std::vector<cv::Point2f>& vR,
                         const std::vector<cv::Point2f>& vCenter,
                         const cv::Point2f& anchorA,
                         const cv::Point2f& anchorB,
                         float curvatureInvM,
                         std::chrono::steady_clock::time_point now,
                         int confirmRequired = 1) {
        if (vCenter.size() < 4 && vL.size() < 4 && vR.size() < 4) return;
        const bool sameTrack = (kind_ == kind && side_ == side && phase_ != Phase::Idle && phase_ != Phase::Released);
        if (!sameTrack) {
            kind_ = kind;
            side_ = side;
            confirmStreak_ = 1;
            committedAt_ = now;
        } else {
            ++confirmStreak_;
        }
        virtualL_ = vL;
        virtualR_ = vR;
        virtualCenter_ = vCenter;
        blendRemaining_ = 0;
        lastReleasedCenter_.clear();
        anchorA_ = anchorA;
        anchorB_ = anchorB;
        if (std::isfinite(curvatureInvM)) lastCurvature_ = std::clamp(curvatureInvM, -4.5f, 4.5f);
        lastMeasuredAt_ = now;
        lastStepAt_ = now;
        hasLastStep_ = true;
        traveledM_ = 0.f;
        missedFrames_ = 0;
        collisionStreak_ = 0;
        lateralResidualPx_ = 0.f;
        phase_ = (confirmStreak_ >= std::max(1, confirmRequired)) ? Phase::Committed : Phase::Candidate;
    }

    void setIslandEstimate(const cv::Point2f& center, float radiusPx) {
        if (std::isfinite(center.x) && std::isfinite(center.y) &&
            std::isfinite(radiusPx) && radiusPx >= 35.f && radiusPx <= 320.f) {
            islandCenter_ = center;
            islandRadiusPx_ = radiusPx;
            hasIslandCenter_ = true;
        }
    }

    // 环岛专用实测运动增量推进（绝不使用默认 0.55 m/s，绝不靠截断长 dt 续命，绝不重置最后实测时间/距离）：
    //   1) 先检查距离上次几何实测的时间/路程预算，任一耗尽立即释放；
    //   2) 用精确米制刚体运动学 p_new = R(-theta)*(p_old - t) 同步变换左右虚拟边、中心线、锚点与岛心；
    //   3) 若本帧有可见一致实测边线，做 2-DoF 横向重锚（不改动纵向进度与预算）；
    //   4) 图像缺失(roadMask.empty())与有效画面明确蓝区/撞岛分开处理，冲突立即撤销。
    bool stepMeasuredRing(Kind expectedKind, int expectedSide,
                          const cv::Point2f& vehiclePoint,
                          float dsM, float dYawRightRad, bool motionValid,
                          float maxCoastMs, float maxTravelM,
                          const cv::Mat& roadMask,
                          const cv::Mat& blueMask,
                          const ring_geo::RingIslandInfo& island,
                          float roadHalfWidth,
                          const std::vector<cv::Point2f>* reanchorRealL,
                          const std::vector<cv::Point2f>* reanchorRealR,
                          std::chrono::steady_clock::time_point now) {
        if (phase_ != Phase::Committed && phase_ != Phase::Tracking) return false;
        if (kind_ != expectedKind || (expectedSide != 0 && side_ != expectedSide)) return false;
        if (!motionValid || !std::isfinite(dsM) || !std::isfinite(dYawRightRad)) {
            releaseWithBlend();
            return false;
        }

        // 先检查时间/路程预算再变换，绝不通过截断长间隔续命。
        const double elapsedMs = std::chrono::duration<double, std::milli>(now - lastMeasuredAt_).count();
        const float stepAbsM = std::abs(dsM);
        if (elapsedMs < 0.0 || elapsedMs > static_cast<double>(maxCoastMs) ||
            (traveledM_ + stepAbsM) > maxTravelM) {
            releaseWithBlend();
            return false;
        }

        // 若单步转角过大，按子步分段变换以保持数值稳定（但不绕过上方失效检查）。
        const int subSteps = std::max(1, static_cast<int>(std::ceil(std::abs(dYawRightRad) / 0.15f)));
        const float subDs = dsM / static_cast<float>(subSteps);
        const float subTh = dYawRightRad / static_cast<float>(subSteps);
        for (int s = 0; s < subSteps; ++s) {
            virtualL_ = propagatePolylineKinematicMetric(virtualL_, vehiclePoint, subDs, subTh);
            virtualR_ = propagatePolylineKinematicMetric(virtualR_, vehiclePoint, subDs, subTh);
            virtualCenter_ = propagatePolylineKinematicMetric(virtualCenter_, vehiclePoint, subDs, subTh);
            anchorA_ = propagatePointKinematicMetric(anchorA_, vehiclePoint, subDs, subTh);
            anchorB_ = propagatePointKinematicMetric(anchorB_, vehiclePoint, subDs, subTh);
            if (hasIslandCenter_) {
                islandCenter_ = propagatePointKinematicMetric(islandCenter_, vehiclePoint, subDs, subTh);
            }
        }
        traveledM_ += stepAbsM;
        lastStepAt_ = now;
        hasLastStep_ = true;
        ++missedFrames_;

        // 若存在可见一致边线，仅做横向/微偏航重锚，绝不重置 lastMeasuredAt_ / traveledM_。
        float totalDx = 0.f, totalDth = 0.f, resSum = 0.f;
        int resCount = 0;
        if (reanchorRealL != nullptr && !reanchorRealL->empty() && !virtualL_.empty()) {
            float dx = 0.f, dth = 0.f;
            const float r = reanchorLateral2DoF(virtualL_, *reanchorRealL, vehiclePoint, dx, dth);
            if (r >= 0.f) { totalDx += dx; totalDth += dth; resSum += r; ++resCount; }
        }
        if (reanchorRealR != nullptr && !reanchorRealR->empty() && !virtualR_.empty()) {
            float dx = 0.f, dth = 0.f;
            const float r = reanchorLateral2DoF(virtualR_, *reanchorRealR, vehiclePoint, dx, dth);
            if (r >= 0.f) { totalDx += dx; totalDth += dth; resSum += r; ++resCount; }
        }
        if (resCount > 0) {
            const float avgDx = totalDx / static_cast<float>(resCount);
            const float avgDth = totalDth / static_cast<float>(resCount);
            lateralResidualPx_ = resSum / static_cast<float>(resCount);
            applyLateralDelta(virtualCenter_, avgDx, avgDth, vehiclePoint.y - 120.f);
            if (reanchorRealL == nullptr || reanchorRealL->empty())
                applyLateralDelta(virtualL_, avgDx, avgDth, vehiclePoint.y - 120.f);
            if (reanchorRealR == nullptr || reanchorRealR->empty())
                applyLateralDelta(virtualR_, avgDx, avgDth, vehiclePoint.y - 120.f);
        }

        if (virtualCenter_.size() < 4 && virtualL_.size() >= 4 && virtualR_.size() >= 4) {
            std::vector<cv::Point2f> mid;
            const std::size_t n = std::min(virtualL_.size(), virtualR_.size());
            mid.reserve(n);
            for (std::size_t i = 0; i < n; ++i) mid.push_back((virtualL_[i] + virtualR_[i]) * 0.5f);
            virtualCenter_ = std::move(mid);
        }
        if (virtualCenter_.size() < 4) {
            releaseWithBlend();
            return false;
        }

        // 有效图像下的安全校验：明确蓝区或内岛冲突立即拒绝。
        // 优先使用本帧实测岛，其次使用经实测运动同步变换的记忆岛心。
        ring_geo::RingIslandInfo checkIsland = island;
        if (!checkIsland.valid && hasIslandCenter_) {
            checkIsland.valid = true;
            checkIsland.center = islandCenter_;
            checkIsland.radius = islandRadiusPx_;
        }
        if (checkIsland.valid) {
            const float minClear = std::max(18.f, checkIsland.radius + 0.30f * roadHalfWidth);
            for (const auto& pt : virtualCenter_) {
                if (cv::norm(pt - checkIsland.center) < minClear) {
                    releaseWithBlend();
                    return false;
                }
            }
        }
        if (!roadMask.empty()) {
            std::vector<cv::Point2f> nearSpan;
            nearSpan.reserve(virtualCenter_.size());
            for (const auto& pt : virtualCenter_) {
                if (vehiclePoint.y - pt.y <= 175.f) nearSpan.push_back(pt);
            }
            if (nearSpan.size() >= 3) {
                int visPts = 0, explicitBlue = 0;
                for (const auto& pt : nearSpan) {
                    const cv::Point img = bird::transformBirdPointToImage(pt);
                    if (img.x >= 2 && img.x < roadMask.cols - 2 && img.y >= 14 && img.y < roadMask.rows - 2) {
                        ++visPts;
                        if (!blueMask.empty() &&
                            cv::countNonZero(blueMask(cv::Rect(img.x - 1, img.y - 1, 3, 3))) >= 6) {
                            ++explicitBlue;
                        }
                    }
                }
                const bool blueBlocked = (visPts >= 3 && explicitBlue * 3 > visPts);
                const bool maskUnsafe = !ring_geo::isPathCollisionFree(roadMask, nearSpan, checkIsland, roadHalfWidth);
                if (blueBlocked || maskUnsafe) {
                    if (blueBlocked || ++collisionStreak_ >= 2) {
                        releaseWithBlend();
                        return false;
                    }
                } else {
                    collisionStreak_ = 0;
                }
            }
        }

        phase_ = Phase::Tracking;
        return true;
    }

    // 当特征出画、遮挡或单帧丢检时，以真实车速 v 与曲率模型按 SE(2) 推进虚拟边线，
    // 并利用可见实测边线做 2-DoF 距离加权横向重锚，同时执行蓝区碰撞双帧安全撤销门禁。
    bool stepCoast(Kind expectedKind, int expectedSide,
                   const cv::Point2f& vehiclePoint,
                   float speedMps,
                   float dtSec,
                   float maxCoastMs,
                   float maxTravelM,
                   bool propagateRotation,
                   const cv::Mat& roadMask,
                   const ring_geo::RingIslandInfo& island,
                   float roadHalfWidth,
                   const std::vector<cv::Point2f>* reanchorRealL,
                   const std::vector<cv::Point2f>* reanchorRealR,
                   std::chrono::steady_clock::time_point now,
                   bool speedKnown = false) {
        if (phase_ != Phase::Committed && phase_ != Phase::Tracking) return false;
        if (kind_ != expectedKind || (expectedSide != 0 && side_ != expectedSide)) return false;

        const double elapsedMs = std::chrono::duration<double, std::milli>(now - lastMeasuredAt_).count();
        if (elapsedMs > static_cast<double>(maxCoastMs) || traveledM_ >= maxTravelM) {
            releaseWithBlend();
            return false;
        }

        // 计算物理推进量 ds = v * dt（单位：鸟瞰像素）与航向增量 dtheta = kappa * ds。
        // 若 F407 实测车速已知（speedKnown=true），静止时 v=0 严格冻结，绝不凭空幻想 0.55 m/s 向前漂移！
        const float effSpeed = speedKnown
            ? (std::isfinite(speedMps) ? std::max(0.f, speedMps) : 0.f)
            : ((std::isfinite(speedMps) && speedMps > 0.08f) ? speedMps : 0.55f);
        float effDt = dtSec;
        if (!(effDt > 0.f)) {
            const float wallDt = hasLastStep_
                ? static_cast<float>(std::chrono::duration<double>(now - lastStepAt_).count())
                : 0.017f;
            effDt = std::clamp(wallDt, 0.005f, 0.060f);
        }
        lastStepAt_ = now;
        hasLastStep_ = true;

        const float dsM = effSpeed * effDt;
        const float dsPx = (effSpeed <= 1e-4f) ? 0.f : std::clamp(dsM / config::kMetersPerPixel, 1.5f, 45.f);
        const float dtheta = propagateRotation ? std::clamp(lastCurvature_ * dsM, -0.18f, 0.18f) : 0.f;

        virtualL_ = propagatePolylineSE2(virtualL_, vehiclePoint, dsPx, dtheta);
        virtualR_ = propagatePolylineSE2(virtualR_, vehiclePoint, dsPx, dtheta);
        virtualCenter_ = propagatePolylineSE2(virtualCenter_, vehiclePoint, dsPx, dtheta);
        anchorA_ = propagatePointSE2(anchorA_, vehiclePoint, dsPx, dtheta);
        anchorB_ = propagatePointSE2(anchorB_, vehiclePoint, dsPx, dtheta);
        traveledM_ += dsM;
        ++missedFrames_;

        // 2-DoF 距离加权横向/微航向重锚：把可见实测边线作为锚点修正横向漂移，不改纵向进度。
        float totalDx = 0.f, totalDth = 0.f, resSum = 0.f;
        int resCount = 0;
        if (reanchorRealL != nullptr && !reanchorRealL->empty() && !virtualL_.empty()) {
            float dx = 0.f, dth = 0.f;
            const float r = reanchorLateral2DoF(virtualL_, *reanchorRealL, vehiclePoint, dx, dth);
            if (r >= 0.f) { totalDx += dx; totalDth += dth; resSum += r; ++resCount; }
        }
        if (reanchorRealR != nullptr && !reanchorRealR->empty() && !virtualR_.empty()) {
            float dx = 0.f, dth = 0.f;
            const float r = reanchorLateral2DoF(virtualR_, *reanchorRealR, vehiclePoint, dx, dth);
            if (r >= 0.f) { totalDx += dx; totalDth += dth; resSum += r; ++resCount; }
        }
        if (resCount > 0) {
            const float avgDx = totalDx / static_cast<float>(resCount);
            const float avgDth = totalDth / static_cast<float>(resCount);
            lateralResidualPx_ = resSum / static_cast<float>(resCount);
            // 同步微调未匹配侧边线与中心线，保持左右路宽刚性一致。
            applyLateralDelta(virtualCenter_, avgDx, avgDth, vehiclePoint.y - 120.f);
            if (reanchorRealL == nullptr || reanchorRealL->empty())
                applyLateralDelta(virtualL_, avgDx, avgDth, vehiclePoint.y - 120.f);
            if (reanchorRealR == nullptr || reanchorRealR->empty())
                applyLateralDelta(virtualR_, avgDx, avgDth, vehiclePoint.y - 120.f);
        }

        // 若未单独传中心线但左右虚拟边有效，即时由中点生成。
        if (virtualCenter_.size() < 4 && !virtualL_.empty() && !virtualR_.empty()) {
            auto cL = bird::offsetToCenter(virtualL_, roadHalfWidth, +1);
            if (cL.size() >= 4) virtualCenter_ = std::move(cL);
        }

        const bool hasGeometry = virtualCenter_.size() >= 4 || (virtualL_.size() >= 4 && virtualR_.size() >= 4);
        if (!hasGeometry) {
            releaseWithBlend();
            return false;
        }

        // 安全防锁死门禁：连续 2 帧压进车前近中段蓝底（<= 175 px）或任意点穿圆岛才撤销
        // （单帧反光不致死，远端画面顶部遮挡不误杀，但持续穿岛/穿近处蓝底必立即撤销）。
        if (!roadMask.empty() && virtualCenter_.size() >= 4) {
            std::vector<cv::Point2f> nearSpan;
            nearSpan.reserve(virtualCenter_.size());
            for (const auto& pt : virtualCenter_) {
                if (vehiclePoint.y - pt.y <= 175.f) nearSpan.push_back(pt);
            }
            bool safe = true;
            if (nearSpan.size() >= 3) {
                safe = ring_geo::isPathCollisionFree(roadMask, nearSpan, island, roadHalfWidth);
            }
            if (safe && island.valid) {
                const float minClear = std::max(18.f, island.radius + 0.30f * roadHalfWidth);
                for (const auto& pt : virtualCenter_) {
                    if (cv::norm(pt - island.center) < minClear) { safe = false; break; }
                }
            }
            if (!safe) {
                if (++collisionStreak_ >= 2) {
                    releaseWithBlend();
                    return false;
                }
            } else {
                collisionStreak_ = 0;
            }
        }

        phase_ = Phase::Tracking;
        return true;
    }

    void setCurvature(float curvatureInvM) {
        if (std::isfinite(curvatureInvM)) lastCurvature_ = std::clamp(curvatureInvM, -4.5f, 4.5f);
    }

    void releaseWithBlend(int blendFrames = 6) {
        if ((phase_ == Phase::Committed || phase_ == Phase::Tracking) && virtualCenter_.size() >= 4) {
            lastReleasedCenter_ = virtualCenter_;
            blendRemaining_ = std::max(0, blendFrames);
            blendTotal_ = std::max(1, blendFrames);
        }
        kind_ = Kind::None;
        phase_ = Phase::Released;
        side_ = 0;
        virtualL_.clear();
        virtualR_.clear();
        virtualCenter_.clear();
        missedFrames_ = 0;
        collisionStreak_ = 0;
    }

    // 释放后的若干帧内将旧虚拟轨道与新实测中线平滑混合，避免交接瞬间曲率阶跃。
    bool consumeReleaseBlend(const std::vector<cv::Point2f>& measuredCenter,
                             std::vector<cv::Point2f>& blendedOut,
                             const cv::Point2f& vehiclePoint = {}, float distanceM = 0.f) {
        if (blendRemaining_ <= 0 || lastReleasedCenter_.size() < 4 || measuredCenter.size() < 4) {
            blendRemaining_ = 0;
            return false;
        }
        if (distanceM > 0.f) {
            lastReleasedCenter_ = propagatePolylineSE2(lastReleasedCenter_, vehiclePoint,
                distanceM / config::kMetersPerPixel, lastCurvature_ * distanceM);
        }
        const float w = static_cast<float>(blendRemaining_) / static_cast<float>(blendTotal_ + 1);
        blendedOut = blendCenterLines(lastReleasedCenter_, measuredCenter, w);
        --blendRemaining_;
        if (blendRemaining_ <= 0) lastReleasedCenter_.clear();
        return blendedOut.size() >= 4;
    }

    bool active() const { return phase_ == Phase::Committed || phase_ == Phase::Tracking; }
    Kind kind() const { return kind_; }
    Phase phase() const { return phase_; }
    int side() const { return side_; }
    float traveledM() const { return traveledM_; }
    float elapsedMs(std::chrono::steady_clock::time_point now) const {
        if (!active()) return 0.f;
        return static_cast<float>(std::max(0.0,
            std::chrono::duration<double, std::milli>(now - lastMeasuredAt_).count()));
    }
    bool hasIslandCenter() const { return hasIslandCenter_; }
    const cv::Point2f& islandCenter() const { return islandCenter_; }
    float islandRadiusPx() const { return islandRadiusPx_; }
    float lateralResidualPx() const { return lateralResidualPx_; }
    int missedFrames() const { return missedFrames_; }
    const std::vector<cv::Point2f>& left() const { return virtualL_; }
    const std::vector<cv::Point2f>& right() const { return virtualR_; }
    const std::vector<cv::Point2f>& center() const { return virtualCenter_; }
    const cv::Point2f& anchorA() const { return anchorA_; }
    const cv::Point2f& anchorB() const { return anchorB_; }

    Snapshot snapshot() const {
        return {kind_, phase_, side_, traveledM_, lateralResidualPx_, missedFrames_};
    }

private:
    Kind kind_ = Kind::None;
    Phase phase_ = Phase::Idle;
    int side_ = 0;
    std::vector<cv::Point2f> virtualL_, virtualR_, virtualCenter_;
    std::vector<cv::Point2f> lastReleasedCenter_;
    cv::Point2f anchorA_{0.f, 0.f}, anchorB_{0.f, 0.f};
    cv::Point2f islandCenter_{0.f, 0.f};
    float islandRadiusPx_ = 0.f;
    bool hasIslandCenter_ = false;
    float traveledM_ = 0.f;
    float lastCurvature_ = 0.f;
    float lateralResidualPx_ = 0.f;
    int confirmStreak_ = 0;
    int missedFrames_ = 0;
    int collisionStreak_ = 0;
    int blendRemaining_ = 0;
    int blendTotal_ = 6;
    bool hasLastStep_ = false;
    std::chrono::steady_clock::time_point committedAt_{};
    std::chrono::steady_clock::time_point lastMeasuredAt_{};
    std::chrono::steady_clock::time_point lastStepAt_{};
};

// 全赛道通用 SE(2) 陀螺仪+里程计 + 回旋线（Clothoid）前瞻中线预测器：
//   - 实测巡线期间持续记录最近可靠鸟瞰中线及其末端曲率 κ_end 与曲率变化率 dκ/ds；
//   - 在环岛出环口、急弯/S 弯裁切丢线瞬间，严格仅在 F407 实测刚体运动增量 (dsM, dYawRightRad)
//     新鲜有效时，将历史中线精确刚体推演至新车体系、沿衰减回旋线前瞻延展，并用局部可见单边做
//     2-DoF 横向重锚，避免画面短时失明就立刻发 valid_mask=0 掉入停车/摆烂。
class ClothoidRoadPredictor {
public:
    void reset() {
        hasMemory_ = false;
        predicting_ = false;
        center_.clear();
        endKappaPx_ = 0.f;
        endSlopePx_ = 0.f;
        avgKappaInvM_ = 0.f;
        traveledM_ = 0.f;
        measuredAt_ = {};
    }

    void observeMeasured(const std::vector<cv::Point2f>& center,
                         float curvatureInvM,
                         std::chrono::steady_clock::time_point now) {
        if (center.size() < 8 || !std::isfinite(curvatureInvM)) return;
        center_ = center;
        const float mpp = config::kMetersPerPixel;
        const float maxKPx = 3.8f * mpp;
        bool okNear = false, okFar = false;
        const float kNearPx = bird::estimateSignedPathCurvaturePx(center_, 0, 5, 16, &okNear);
        const std::size_t farStart = (center_.size() > 16) ? (center_.size() - 16) : 0;
        const float kFarPx = bird::estimateSignedPathCurvaturePx(center_, farStart, 5, 16, &okFar);
        const float fallbackKPx = std::clamp(curvatureInvM, -3.8f, 3.8f) * mpp;
        endKappaPx_ = std::clamp(okFar ? kFarPx : (okNear ? kNearPx : fallbackKPx), -maxKPx, maxKPx);
        if (okNear && okFar && farStart >= 6) {
            const float spanPx = static_cast<float>(farStart) * config::kSampleSpacing;
            const float maxSlopePx = 5.5f * mpp * mpp;
            endSlopePx_ = std::clamp((kFarPx - kNearPx) / std::max(30.f, spanPx), -maxSlopePx, maxSlopePx);
        } else {
            endSlopePx_ = 0.f;
        }
        const float clampedK = std::clamp(curvatureInvM, -4.5f, 4.5f);
        avgKappaInvM_ = hasMemory_ ? (0.60f * avgKappaInvM_ + 0.40f * clampedK) : clampedK;
        measuredAt_ = now;
        traveledM_ = 0.f;
        hasMemory_ = true;
        predicting_ = false;
    }

    bool stepPredict(const cv::Point2f& vehiclePoint,
                     float dsM,
                     float dYawRightRad,
                     float lookaheadPx,
                     float roadHalfWidth,
                     const std::vector<cv::Point2f>* partialLeft,
                     const std::vector<cv::Point2f>* partialRight,
                     std::chrono::steady_clock::time_point now,
                     float maxMs,
                     float maxM) {
        if (!hasMemory_ || center_.size() < 4 ||
            !std::isfinite(dsM) || !std::isfinite(dYawRightRad) ||
            std::abs(dsM) > 0.25f || std::abs(dYawRightRad) > 0.60f) {
            reset();
            return false;
        }
        const double ageMs = std::chrono::duration<double, std::milli>(now - measuredAt_).count();
        if (ageMs < 0.0 || ageMs > static_cast<double>(maxMs) ||
            (traveledM_ + std::abs(dsM)) > maxM) {
            reset();
            return false;
        }
        traveledM_ += std::abs(dsM);

        // 1) 精确米制 SE(2) 刚体逆变换：用 F407 陀螺+编码器实测增量把历史中线推入新车体系。
        center_ = propagatePolylineKinematicMetric(center_, vehiclePoint, dsM, dYawRightRad);
        std::vector<cv::Point2f> ahead;
        ahead.reserve(center_.size());
        for (const auto& pt : center_) {
            if (pt.y <= vehiclePoint.y + 25.f) ahead.push_back(pt);
        }
        center_.swap(ahead);

        // 2) 若车体已接近旧中线末端，按拟合的衰减回旋线 (κ_end, dκ/ds) 向前平滑延展。
        if (center_.size() < 4) {
            center_.clear();
            center_.emplace_back(vehiclePoint.x, vehiclePoint.y - 18.f);
            center_.emplace_back(vehiclePoint.x, vehiclePoint.y - 28.f);
        }
        const float mpp = config::kMetersPerPixel;
        const float maxKPx = 3.8f * mpp;
        const float needReach = std::max(lookaheadPx + 55.f, 160.f);
        float extS = 0.f;
        while (center_.size() < 90 &&
               static_cast<float>(cv::norm(center_.back() - vehiclePoint)) < needReach) {
            const std::size_t n = center_.size();
            const cv::Point2f& p0 = center_[n >= 4 ? (n - 4) : (n - 2)];
            const cv::Point2f& p1 = center_.back();
            const cv::Point2f d = p1 - p0;
            const float dLen = static_cast<float>(cv::norm(d));
            if (dLen < 1e-3f) break;
            float theta = std::atan2(d.x, -d.y); // 0=正前方(-y)，右转为正
            const float stepPx = config::kSampleSpacing;
            /* 前 130 px (~0.30 m) 保持等半径圆弧不提前拉直，且禁止负向拉直斜率抵消真实急弯。 */
            const float effSlope = (endSlopePx_ * endKappaPx_ > 0.f) ? endSlopePx_ : 0.f;
            const float arcDecay = (extS <= 130.f) ? 1.0f : std::exp(-(extS - 130.f) / 240.f);
            const float kStep = std::clamp(
                endKappaPx_ * arcDecay +
                effSlope * extS * std::exp(-extS / 100.f),
                -maxKPx, maxKPx);
            theta += kStep * stepPx;
            const cv::Point2f nextPt(p1.x + std::sin(theta) * stepPx,
                                     p1.y - std::cos(theta) * stepPx);
            if (nextPt.y > p1.y + 4.f) break;
            center_.push_back(nextPt);
            extS += stepPx;
        }

        // 3) 若画面一侧重新露出短段实测边线，立即做 2-DoF 横向重锚把预测中线吸附回实测道路。
        float dx = 0.f, dth = 0.f;
        if (partialLeft != nullptr && partialLeft->size() >= 8) {
            const auto shifted = bird::offsetToCenter(*partialLeft, roadHalfWidth, +1);
            if (shifted.size() >= 6) {
                (void)reanchorLateral2DoF(center_, shifted, vehiclePoint, dx, dth, 0.25f, 6.0f, 0.04f);
            }
        } else if (partialRight != nullptr && partialRight->size() >= 8) {
            const auto shifted = bird::offsetToCenter(*partialRight, roadHalfWidth, -1);
            if (shifted.size() >= 6) {
                (void)reanchorLateral2DoF(center_, shifted, vehiclePoint, dx, dth, 0.25f, 6.0f, 0.04f);
            }
        }

        predicting_ = center_.size() >= 6;
        return predicting_;
    }

    bool hasMemory() const { return hasMemory_; }
    bool predicting() const { return predicting_; }
    float avgKappaInvM() const { return avgKappaInvM_; }
    float traveledM() const { return traveledM_; }
    const std::vector<cv::Point2f>& center() const { return center_; }

private:
    bool hasMemory_ = false;
    bool predicting_ = false;
    std::vector<cv::Point2f> center_;
    float endKappaPx_ = 0.f;
    float endSlopePx_ = 0.f;
    float avgKappaInvM_ = 0.f;
    float traveledM_ = 0.f;
    std::chrono::steady_clock::time_point measuredAt_{};
};

} // namespace virtual_edge
