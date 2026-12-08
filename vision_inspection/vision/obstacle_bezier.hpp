#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>
#include "bird_view.hpp"
#include "obstacle_detector.hpp"
#include "track_config.hpp"

namespace obstacle_nav {

// 三阶贝塞尔曲线评估（参考 CSDN cfan927/104649623 显式 Bernstein 与 De Casteljau 算法）：
//   B(t) = (1-t)^3 P0 + 3(1-t)^2 t P1 + 3(1-t) t^2 P2 + t^3 P3, t in [0, 1]
inline cv::Point2f evalCubicBezier(const std::array<cv::Point2f, 4>& p, float t) {
    t = std::clamp(t, 0.f, 1.f);
    // De Casteljau 三级线性插值：数值稳定且与 Bernstein 多项式完全等价。
    const cv::Point2f q0 = p[0] + (p[1] - p[0]) * t;
    const cv::Point2f q1 = p[1] + (p[2] - p[1]) * t;
    const cv::Point2f q2 = p[2] + (p[3] - p[2]) * t;
    const cv::Point2f r0 = q0 + (q1 - q0) * t;
    const cv::Point2f r1 = q1 + (q2 - q1) * t;
    return r0 + (r1 - r0) * t;
}

inline cv::Point2f evalCubicBezierDeriv(const std::array<cv::Point2f, 4>& p, float t) {
    t = std::clamp(t, 0.f, 1.f);
    const float u = 1.f - t;
    return (p[1] - p[0]) * (3.f * u * u) +
           (p[2] - p[1]) * (6.f * u * t) +
           (p[3] - p[2]) * (3.f * t * t);
}

// 将单点原图像素通过标定 LUT 映射到鸟瞰地平面；中心像素失效时在外接框内找最近有效像素。
inline bool projectObstacleToBird(const obstacle::Detection& d, cv::Point2f& birdOut) {
    auto lookup = [](int ix, int iy, cv::Point2f& out) -> bool {
        if (ix < 0 || ix >= bird::kInputWidth || iy < 0 || iy >= bird::kInputHeight) return false;
        const float bx = UndistInverseMapW[iy][ix];
        const float by = UndistInverseMapH[iy][ix];
        if (!std::isfinite(bx) || !std::isfinite(by)) return false;
        out = {bx, by};
        return true;
    };

    const int cx = cvRound(d.center.x);
    const int cy = cvRound(d.center.y);
    if (lookup(cx, cy, birdOut)) return true;

    // 备选：尝试 3x3 邻域及外接框下缘中点（薄件平贴路面，全部像素同处地平面 z=0）。
    for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
            if (lookup(cx + dx, cy + dy, birdOut)) return true;
        }
    }
    if (d.bbox.width > 0 && d.bbox.height > 0) {
        const int bx = d.bbox.x + d.bbox.width / 2;
        const int by = d.bbox.y + d.bbox.height - 1;
        if (lookup(bx, by, birdOut)) return true;
    }
    return false;
}

// 按纵坐标 y 在鸟瞰中线上线性插值路中 x；若线太短或越界则用最近端点外推/回退。
inline bool sampleRoadCenterXAtY(const std::vector<cv::Point2f>& centerLine, float y,
                                 float& xOut, float& dxDyOut) {
    if (centerLine.size() < 2) return false;
    // 查找最接近 y 的相邻点对（鸟瞰中线通常从近到远即 y 递减）。
    std::size_t bestIdx = 0;
    float bestDist = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < centerLine.size(); ++i) {
        const float y0 = centerLine[i].y;
        const float y1 = centerLine[i + 1].y;
        const float lo = std::min(y0, y1);
        const float hi = std::max(y0, y1);
        if (y >= lo && y <= hi && std::abs(y1 - y0) > 1e-3f) {
            const float alpha = (y - y0) / (y1 - y0);
            xOut = centerLine[i].x + alpha * (centerLine[i + 1].x - centerLine[i].x);
            dxDyOut = (centerLine[i + 1].x - centerLine[i].x) / (y1 - y0);
            return true;
        }
        const float d = std::min(std::abs(y - y0), std::abs(y - y1));
        if (d < bestDist) {
            bestDist = d;
            bestIdx = i;
        }
    }
    // 允许在端点 180 px 范围内沿局部切线外推（用于远端障碍或回正终点）。
    if (bestDist > 180.f) return false;
    const auto& a = centerLine[bestIdx];
    const auto& b = centerLine[bestIdx + 1];
    float slope = 0.f;
    if (std::abs(b.y - a.y) > 1.f) {
        slope = std::clamp((b.x - a.x) / (b.y - a.y), -0.8f, 0.8f);
    }
    const cv::Point2f& anchor = (std::abs(y - a.y) <= std::abs(y - b.y)) ? a : b;
    xOut = anchor.x + slope * (y - anchor.y);
    dxDyOut = slope;
    return true;
}

// 计算全部候选路障的逆透视鸟瞰坐标与物理前向/横向距离，并按赛道走廊过滤场外杂色。
// 赛题规则：红/黄/绿均为半径 5 cm 圆形薄件，平贴摆放在 45 cm 宽白色赛道正中间。
inline void calibrateObstacles(obstacle::Observation& obs,
                               const cv::Point2f& vehiclePoint,
                               const std::vector<cv::Point2f>* roadCenter,
                               float roadHalfWidthPx,
                               const obstacle::Config& cfg = {},
                               const cv::Mat* blueMask = nullptr,
                               cv::Point seedImg = cv::Point(-1, -1)) {
    constexpr float kMmPerPx = config::kMetersPerPixel * 1000.f;
    auto hasBlueBarrier = [&](const cv::Point2f& fromImg, const cv::Point2f& toImg) -> bool {
        if (blueMask == nullptr || blueMask->empty()) return false;
        if (toImg.x < 0.f || toImg.x >= blueMask->cols || toImg.y < 0.f || toImg.y >= blueMask->rows) return false;
        constexpr int kSteps = 16;
        int blueHits = 0;
        for (int i = 1; i < kSteps; ++i) {
            const float a = static_cast<float>(i) / static_cast<float>(kSteps);
            const int x = std::clamp(cvRound(fromImg.x + a * (toImg.x - fromImg.x)), 0, blueMask->cols - 1);
            const int y = std::clamp(cvRound(fromImg.y + a * (toImg.y - fromImg.y)), 0, blueMask->rows - 1);
            if (blueMask->at<uchar>(y, x) != 0) ++blueHits;
        }
        return blueHits >= 3;
    };
    auto calibrateOne = [&](obstacle::Detection& d) {
        d.distanceValid = false;
        d.onTrack = true;
        d.forwardDistanceMm = 0.f;
        d.lateralOffsetMm = 0.f;
        d.birdCenter = {0.f, 0.f};

        cv::Point2f birdPt;
        if (!projectObstacleToBird(d, birdPt)) return;

        const float rawForwardMm = (vehiclePoint.y - birdPt.y) * kMmPerPx;
        const float lateralMm = (birdPt.x - vehiclePoint.x) * kMmPerPx;

        // 紧贴画面最底部的近处目标可能略小于 0（误差几毫米），容许 -35 mm 内钳位到 0。
        if (rawForwardMm < -35.f || rawForwardMm > cfg.maxForwardDistanceMm) return;
        const float forwardMm = std::max(cfg.minForwardDistanceMm, rawForwardMm);

        // 赛道走廊校验：
        // 1) 若存在可见赛道中线，计算路障到中线的精确最近距离（而非仅在 y 范围外跳过），
        //    收紧到 <= 1.10 倍半路宽，杜绝邻道并行赛道上的路障落进走廊；
        // 2) 蓝底隔离墙检测：若路障中心到最近中线点（或车前种子）的图像连线穿过 >= 2 个蓝底像素，
        //    说明该路障位于相邻并行赛道（如 H 方案黄障紧挨右上圆环外圈），坚决判定场外！
        bool onTrack = std::abs(lateralMm) <= cfg.maxLateralFromVehicleMm;
        if (roadCenter != nullptr && roadCenter->size() >= 4 && roadHalfWidthPx > 20.f) {
            float roadX = 0.f, slope = 0.f;
            cv::Point2f refRoadBird(0.f, 0.f);
            if (sampleRoadCenterXAtY(*roadCenter, birdPt.y, roadX, slope)) {
                onTrack = std::abs(birdPt.x - roadX) <= roadHalfWidthPx * 1.05f;
                refRoadBird = {roadX, birdPt.y};
            } else {
                // 障碍位于当前中线纵向范围之外（常为邻道弯角上的干扰盘）：按到中线最近点欧氏距离校验，
                // 不允许盲目放行！
                float minD = std::numeric_limits<float>::infinity();
                for (const auto& rp : *roadCenter) {
                    const float dPx = static_cast<float>(cv::norm(rp - birdPt));
                    if (dPx < minD) { minD = dPx; refRoadBird = rp; }
                }
                onTrack = (minD <= roadHalfWidthPx * 1.25f);
            }
            if (onTrack && blueMask != nullptr && !blueMask->empty()) {
                const cv::Point roadImg = bird::transformBirdPointToImage(refRoadBird);
                if (roadImg.x >= 0 && hasBlueBarrier(d.center, cv::Point2f(static_cast<float>(roadImg.x), static_cast<float>(roadImg.y)))) {
                    onTrack = false;
                }
            }
        } else if (onTrack && seedImg.x >= 0 && blueMask != nullptr && !blueMask->empty()) {
            if (hasBlueBarrier(d.center, cv::Point2f(static_cast<float>(seedImg.x), static_cast<float>(seedImg.y)))) {
                onTrack = false;
            }
        }

        d.birdCenter = birdPt;
        d.forwardDistanceMm = forwardMm;
        d.lateralOffsetMm = lateralMm;
        d.onTrack = onTrack;
        d.distanceValid = onTrack;
    };

    for (auto& d : obs.candidates) calibrateOne(d);

    // 重新选举主目标：优先在赛道内且稳定的目标；再按前向距离最近（或像素更靠下）排序。
    if (!obs.candidates.empty()) {
        obs.primary = *std::max_element(obs.candidates.begin(), obs.candidates.end(),
            [](const obstacle::Detection& a, const obstacle::Detection& b) {
                if (a.onTrack != b.onTrack) return !a.onTrack && b.onTrack;
                if (a.stable != b.stable) return !a.stable && b.stable;
                if (a.distanceValid && b.distanceValid &&
                    std::abs(a.forwardDistanceMm - b.forwardDistanceMm) > 1.f) {
                    return a.forwardDistanceMm > b.forwardDistanceMm; // 近者优先
                }
                if (a.center.y != b.center.y) return a.center.y < b.center.y;
                return a.confidence < b.confidence;
            });
        obs.hasPrimary = true;
    }
}

struct YellowBypassConfig {
    float obstacleRadiusM = 0.05f;     // 赛题圆形薄件半径 5 cm
    float carHalfWidthM = 0.10f;       // 车体外宽 20 cm -> 半宽 10 cm
    float safetyMarginM = 0.11f;       // 11 cm 安全裕量 -> 总偏移 0.26 m（自动朝开阔纯蓝侧绕行，大裕量防擦碰且远离邻道）
    float triggerMaxMm = 950.f;        // 0.95 m 内提前生成/提交平滑大弧绕障规划（避免远弯跨道误触发）
    float triggerMinMm = 40.f;         // 过近已越过时不再重规划
    float clearFrontM = 0.08f;         // 障碍中心前 8 cm 到达最大外偏，提前让开整车
    float clearBackM = 0.20f;          // 平行越障清尾 20 cm，确保车尾彻底越过记住的黄障坐标后再回切
    float returnLenM = 0.46f;          // 46 cm 平滑回切段，柔和回到本道（防止冲向邻道或远端弯道）
    int defaultSide = -1;              // 鸟瞰默认向左绕（-1），与 F407 TRACK_BYPASS_SIDE=+1(左) 一致
    bool autoSide = false;             // true 时按障碍偏左/偏右自动选择宽侧
    float sampleSpacingPx = config::kSampleSpacing;
};

struct YellowBypassPlan {
    bool valid = false;
    int bypassSide = -1;               // -1=鸟瞰向左，+1=鸟瞰向右
    cv::Point2f obstacleBird{0.f, 0.f};
    float obstacleForwardMm = 0.f;
    float lateralOffsetPx = 0.f;
    float minClearancePx = 0.f;        // 规划轨迹到障碍中心的最小鸟瞰距离（像素）
    std::array<cv::Point2f, 4> outCtrl{};    // 外切三阶贝塞尔控制点 P0..P3
    std::array<cv::Point2f, 4> returnCtrl{}; // 回切三阶贝塞尔控制点 Q0..Q3
    std::vector<cv::Point2f> bypassCenter;   // 合成绕障中线（鸟瞰等距采样）
    std::vector<cv::Point2f> leftVirtualEdge;  // 虚拟绕障左边界（平移 -roadHalfWidth）
    std::vector<cv::Point2f> rightVirtualEdge; // 虚拟绕障右边界（平移 +roadHalfWidth）
};

// 绕障方向自动避邻道选择：在提交黄障绕行前，同时扫描本道左/右外侧（距白边外 6~36 cm、沿障碍前后 -19~+37 cm）
// 的鸟瞰区域是否出现“相邻并行白赛道”（如第21届 H 方案黄障左侧仅 12 cm 就是上环外圈，而右侧有 55 cm 纯蓝空地）。
// 自动避开有邻道白路的一侧，朝开阔纯蓝侧绕行，彻底杜绝绕障回切误识邻道！
// 当两侧均为开阔纯蓝（孤立直道/单测）时，维持 cfg.defaultSide 保证确定性。
inline int chooseSafestBypassSide(const obstacle::Detection& target,
                                  const std::vector<cv::Point2f>* roadCenter,
                                  const cv::Mat* roadMask,
                                  const cv::Mat* blueMask,
                                  float roadHalfWidthPx,
                                  const YellowBypassConfig& cfg) {
    int side = (cfg.defaultSide >= 0) ? +1 : -1;
    const cv::Point2f obs = target.birdCenter;
    float roadX = obs.x, roadSlope = 0.f;
    const bool hasRoadAtObs = roadCenter != nullptr && roadCenter->size() >= 4 &&
                              sampleRoadCenterXAtY(*roadCenter, obs.y, roadX, roadSlope);
    if (cfg.autoSide && hasRoadAtObs) {
        const float relX = obs.x - roadX;
        if (relX < -18.f) side = +1;
        else if (relX > 18.f) side = -1;
    }
    if (roadMask == nullptr || roadMask->empty() || roadHalfWidthPx < 20.f) return side;

    // 确定障碍处的赛道基准中心、前向单位切向 tang 与右法向 rightN。
    cv::Point2f basePt = hasRoadAtObs ? cv::Point2f(roadX, obs.y) : obs;
    cv::Point2f tang(0.f, -1.f);
    if (hasRoadAtObs) {
        tang = cv::Point2f(roadSlope, -1.f);
        const float n = static_cast<float>(cv::norm(tang));
        if (n > 1e-4f) tang *= (1.f / n);
        else tang = {0.f, -1.f};
    } else if (roadCenter != nullptr && roadCenter->size() >= 4) {
        std::size_t bestIdx = 0;
        float bestD = 1e9f;
        for (std::size_t i = 0; i < roadCenter->size(); ++i) {
            const float d = static_cast<float>(cv::norm((*roadCenter)[i] - obs));
            if (d < bestD) { bestD = d; bestIdx = i; }
        }
        basePt = (*roadCenter)[bestIdx];
        const std::size_t i0 = (bestIdx >= 4) ? (bestIdx - 4) : 0;
        const std::size_t i1 = std::min(roadCenter->size() - 1, bestIdx + 4);
        if (i1 > i0) {
            const cv::Point2f v = (*roadCenter)[i1] - (*roadCenter)[i0];
            const float n = static_cast<float>(cv::norm(v));
            if (n > 1e-4f) tang = v * (1.f / n);
        }
    }
    const cv::Point2f rightN(-tang.y, tang.x);
    const bool hasBlue = (blueMask != nullptr && !blueMask->empty() && blueMask->size() == roadMask->size());

    auto hasBlueBetween = [&](const cv::Point& a, const cv::Point& b) -> bool {
        int blueHits = 0;
        for (int k = 1; k <= 12; ++k) {
            const float u = static_cast<float>(k) / 13.f;
            const int x = std::clamp(cvRound(a.x + u * (b.x - a.x)), 0, roadMask->cols - 1);
            const int y = std::clamp(cvRound(a.y + u * (b.y - a.y)), 0, roadMask->rows - 1);
            const bool isBlue = hasBlue ? (blueMask->at<uchar>(y, x) != 0) : (roadMask->at<uchar>(y, x) == 0);
            if (isBlue && roadMask->at<uchar>(y, x) == 0) ++blueHits;
        }
        return blueHits >= 2;
    };

    struct SideProbe { int valid = 0; int adjWhite = 0; int blue = 0; };
    auto probeSide = [&](int sideSign) {
        SideProbe sp;
        for (float ds : {-40.f, 0.f, 40.f, 90.f, 140.f, 195.f, 255.f, 320.f, 385.f}) {
            const cv::Point centerImg = bird::transformBirdPointToImage(basePt + tang * ds);
            const bool hasCenterImg = centerImg.x >= 2 && centerImg.x < roadMask->cols - 2 &&
                                      centerImg.y >= 2 && centerImg.y < roadMask->rows - 2;
            // 仅扫描距本道白边 6..32 cm（25..136 px）内的真正紧邻危险区（如 H21 左侧 15 cm 紧邻环岛），
            // 不把 55 cm 外的远侧平行直道误判成紧邻障碍而把车逼向近侧环岛！
            for (float dOut : {25.f, 45.f, 65.f, 88.f, 112.f, 136.f}) {
                const cv::Point2f pBird = basePt + tang * ds + rightN * (static_cast<float>(sideSign) * (roadHalfWidthPx + dOut));
                const cv::Point pImg = bird::transformBirdPointToImage(pBird);
                if (pImg.x < 4 || pImg.x >= roadMask->cols - 4 || pImg.y < 4 || pImg.y >= roadMask->rows - 4) continue;
                const bool isWhite = roadMask->at<uchar>(pImg) != 0;
                const bool isBlue = hasBlue ? (blueMask->at<uchar>(pImg) != 0) : !isWhite;
                if (isWhite) {
                    if (hasCenterImg && hasBlueBetween(centerImg, pImg)) {
                        ++sp.valid;
                        ++sp.adjWhite;
                    }
                } else if (isBlue) {
                    ++sp.valid;
                    ++sp.blue;
                }
            }
        }
        return sp;
    };

    const SideProbe leftP = probeSide(-1);
    const SideProbe rightP = probeSide(+1);
    const float leftWhiteRatio = (leftP.valid > 0) ? (static_cast<float>(leftP.adjWhite) / leftP.valid) : 0.f;
    const float rightWhiteRatio = (rightP.valid > 0) ? (static_cast<float>(rightP.adjWhite) / rightP.valid) : 0.f;

    // 规则 1（最高优先）：哪侧赛道蓝带外存在独立相邻并行白道，就坚决朝相反的开阔纯蓝侧绕行！
    if (leftP.adjWhite >= 2 && leftWhiteRatio > rightWhiteRatio + 0.04f) return +1;
    if (rightP.adjWhite >= 2 && rightWhiteRatio > leftWhiteRatio + 0.04f) return -1;

    // 规则 2：两侧均无并行白道时，若默认侧视野严重受裁切而对侧开阔纯蓝充足，则优先开阔纯蓝侧。
    if (hasBlue) {
        const SideProbe& defP = (side < 0) ? leftP : rightP;
        const SideProbe& othP = (side < 0) ? rightP : leftP;
        if (defP.blue < 4 && othP.blue >= 14) return -side;
    }
    return side;
}

// 基于三阶贝塞尔曲线为黄色路障生成平滑 S 型绕障补线（外切贝塞尔 -> 平行越障清尾 -> 回切贝塞尔）。
// 保证起止切线与原赛道中线 C1 连续、峰值偏移 >= 障碍半径 + 半车宽 + 安全余量（0.24 m）。
inline YellowBypassPlan planYellowBypass(const obstacle::Detection& target,
                                         const cv::Point2f& vehiclePoint,
                                         const std::vector<cv::Point2f>* roadCenter,
                                         const YellowBypassConfig& cfg = {},
                                         const cv::Mat* roadMask = nullptr,
                                         const cv::Mat* blueMask = nullptr,
                                         float roadHalfWidthPx = config::kRoadHalfWidth) {
    YellowBypassPlan plan;
    if (target.color != obstacle::Color::Yellow || !target.stable || !target.distanceValid) return plan;
    if (target.forwardDistanceMm < cfg.triggerMinMm || target.forwardDistanceMm > cfg.triggerMaxMm) return plan;

    constexpr float kPxPerM = 1.f / config::kMetersPerPixel;
    const float totalOffsetM = cfg.obstacleRadiusM + cfg.carHalfWidthM + cfg.safetyMarginM; // 0.24 m
    const float offsetPx = totalOffsetM * kPxPerM;
    const float clearFrontPx = cfg.clearFrontM * kPxPerM;
    const float clearBackPx = cfg.clearBackM * kPxPerM;
    const float returnLenPx = cfg.returnLenM * kPxPerM;

    const cv::Point2f obs = target.birdCenter;
    float obsRoadX = obs.x;
    float obsRoadSlope = 0.f;
    (void)(roadCenter != nullptr && roadCenter->size() >= 4 &&
           sampleRoadCenterXAtY(*roadCenter, obs.y, obsRoadX, obsRoadSlope));

    const int side = chooseSafestBypassSide(target, roadCenter, roadMask, blueMask, roadHalfWidthPx, cfg);

    auto centerXAt = [&](float y, float& slopeOut) -> float {
        float x = obsRoadX;
        slopeOut = 0.f;
        if (roadCenter != nullptr && roadCenter->size() >= 4 &&
            sampleRoadCenterXAtY(*roadCenter, y, x, slopeOut)) {
            return x;
        }
        return obsRoadX;
    };

    const float yPeakStart = obs.y + clearFrontPx;
    const float yPeakEnd = obs.y - clearBackPx;
    const float yReturnEnd = yPeakEnd - returnLenPx;

    // 外切起点：尽量提前拉长外切段（150..290 px = 0.35..0.68 m），
    // 即便大幅绕到赛道外侧（0.27 m）也保持极温和曲率与丝滑大弧。
    const float availDistPx = std::max(0.f, vehiclePoint.y - yPeakStart);
    const float outLenPx = std::clamp(availDistPx, 150.f, 290.f);
    const float yStart = std::min(vehiclePoint.y - 6.f, yPeakStart + outLenPx);
    if (!(yStart > yPeakStart + 15.f)) {
        // 车辆已经非常贴近障碍：起点直接从车前起切。
        // 仍构造外切+平行段，保证预瞄点始终位于无碰撞绕行侧。
    }

    float slopeStart = 0.f, slopePeakStart = 0.f, slopePeakEnd = 0.f, slopeReturnEnd = 0.f;
    const float xStart = centerXAt(yStart, slopeStart);
    const float xPeakStart = centerXAt(yPeakStart, slopePeakStart) + side * offsetPx;
    const float xPeakEnd = centerXAt(yPeakEnd, slopePeakEnd) + side * offsetPx;
    const float xReturnEnd = centerXAt(yReturnEnd, slopeReturnEnd);

    // 外切三阶贝塞尔控制点 P0..P3：
    //   y 分量 1/3 与 2/3 等分 -> 纵向均匀前进；
    //   P0->P1 顺原赛道切线，P2->P3 水平对齐平行段切线 -> C1 光滑 S 型变道。
    const float dyOut = yPeakStart - yStart; // 负值（向前）
    const float clampedSlopeStart = std::clamp(slopeStart, -0.35f, 0.35f);
    plan.outCtrl = {
        cv::Point2f(xStart, yStart),
        cv::Point2f(xStart + clampedSlopeStart * (dyOut / 3.f), yStart + dyOut / 3.f),
        cv::Point2f(xPeakStart, yStart + 2.f * dyOut / 3.f),
        cv::Point2f(xPeakStart, yPeakStart)
    };

    // 回切三阶贝塞尔控制点 Q0..Q3：从平行清尾终点平滑切回远端赛道中线。
    const float dyRet = yReturnEnd - yPeakEnd; // 负值（向前）
    plan.returnCtrl = {
        cv::Point2f(xPeakEnd, yPeakEnd),
        cv::Point2f(xPeakEnd, yPeakEnd + dyRet / 3.f),
        cv::Point2f(xReturnEnd, yPeakEnd + 2.f * dyRet / 3.f),
        cv::Point2f(xReturnEnd, yReturnEnd)
    };

    std::vector<cv::Point2f> rawPath;
    rawPath.reserve(96);

    // 若外切起点在车前较远处，先拼接从车前近端到 P0 的原赛道引导段，确保近处预瞄不脱节。
    if (yStart < vehiclePoint.y - 25.f) {
        const float yLead0 = vehiclePoint.y - 12.f;
        const int leadSteps = std::max(2, static_cast<int>((yLead0 - yStart) / 10.f));
        for (int i = 0; i < leadSteps; ++i) {
            const float alpha = static_cast<float>(i) / static_cast<float>(leadSteps);
            const float y = yLead0 + alpha * (yStart - yLead0);
            float sTmp = 0.f;
            rawPath.emplace_back(centerXAt(y, sTmp), y);
        }
    }

    // 1. 外切三阶贝塞尔采样
    constexpr int kOutSteps = 28;
    for (int i = 0; i <= kOutSteps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(kOutSteps);
        rawPath.push_back(evalCubicBezier(plan.outCtrl, t));
    }

    // 2. 平行越障清尾段
    constexpr int kPassSteps = 12;
    for (int i = 1; i <= kPassSteps; ++i) {
        const float alpha = static_cast<float>(i) / static_cast<float>(kPassSteps);
        const float y = yPeakStart + alpha * (yPeakEnd - yPeakStart);
        float sTmp = 0.f;
        rawPath.emplace_back(centerXAt(y, sTmp) + side * offsetPx, y);
    }

    // 3. 回切三阶贝塞尔采样
    constexpr int kRetSteps = 24;
    for (int i = 1; i <= kRetSteps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(kRetSteps);
        rawPath.push_back(evalCubicBezier(plan.returnCtrl, t));
    }

    plan.bypassCenter = bird::resamplePoints(rawPath, cfg.sampleSpacingPx);
    if (plan.bypassCenter.size() < 6) return plan;

    // 同步生成虚拟绕障左右边线：沿原赛道横向法向偏移（与 FrenetYellowBypass 一致），
    // 避免紧弯处按 S 曲线自身曲率法向内偏出现自交尖角（cusp）。
    plan.leftVirtualEdge.reserve(plan.bypassCenter.size());
    plan.rightVirtualEdge.reserve(plan.bypassCenter.size());
    for (const auto& pt : plan.bypassCenter) {
        float slope = 0.f;
        (void)centerXAt(pt.y, slope);
        // 原赛道向上 (-y) 切线近似 ( -slope, -1 )，单位右法向约 ( 1, -slope ) / hypot(1, slope)
        const float clampedSlope = std::clamp(slope, -0.5f, 0.5f);
        const float invNorm = 1.f / std::hypot(1.f, clampedSlope);
        const cv::Point2f roadRightNormal(invNorm, -clampedSlope * invNorm);
        plan.leftVirtualEdge.push_back(pt - roadRightNormal * config::kRoadHalfWidth);
        plan.rightVirtualEdge.push_back(pt + roadRightNormal * config::kRoadHalfWidth);
    }

    // 碰撞间隙自检：验证整条贝塞尔绕障曲线离障碍中心的最小距离。
    float minDist = std::numeric_limits<float>::infinity();
    for (const auto& pt : plan.bypassCenter) {
        minDist = std::min(minDist, static_cast<float>(cv::norm(pt - obs)));
    }

    plan.valid = true;
    plan.bypassSide = side;
    plan.obstacleBird = obs;
    plan.obstacleForwardMm = target.forwardDistanceMm;
    plan.lateralOffsetPx = offsetPx;
    plan.minClearancePx = minDist;
    return plan;
}

// 赛道 Frenet 坐标系 (s, l(s)) 持久黄障虚拟绕障车道：
// 一旦黄障被稳定检出并提交，便以赛道弧长函数 l(s) 持久化存在（三阶贝塞尔外切 -> 平行清尾 -> 三阶贝塞尔回切）；
// 之后每一帧把 l(s_car + s_local) 直接投影到当帧可见真实赛道中线（双边或单边内推）的法向上，
// 天然随车-道相对旋转和平移严丝合缝贴地运动：无陀螺也零航向漂移、黄障滚出底部视野也不消失！
class FrenetYellowBypass {
public:
    void reset() {
        active_ = false;
        side_ = -1;
        sCarM_ = 0.f;
        sObsM_ = 0.f;
        sStartM_ = 0.f;
        sPeak0M_ = 0.f;
        sPeak1M_ = 0.f;
        sEndM_ = 0.f;
        offsetM_ = 0.27f;
        obsLatM_ = 0.f;
        rememberedObsBird_ = {0.f, 0.f};
        hasRememberedObs_ = false;
        hasLastTime_ = false;
        seenThisFrame_ = false;
        lastCurvature_ = 0.f;
        hasPrevCurve_ = false;
        prevCenter_.clear();
        prevLeft_.clear();
        prevRight_.clear();
        lastPlan_ = {};
    }

    void setLastCurvature(float kInvM) {
        if (std::isfinite(kInvM)) lastCurvature_ = std::clamp(kInvM, -4.5f, 4.5f);
    }

    void endFrame() { seenThisFrame_ = false; }

    bool active() const { return active_; }
    int side() const { return side_; }
    float sCarM() const { return sCarM_; }
    float sObsM() const { return sObsM_; }
    float sEndM() const { return sEndM_; }
    float obsRemainM() const { return sObsM_ - sCarM_; }
    float obsLatM() const { return obsLatM_; }
    bool hasRememberedObs() const { return active_ && hasRememberedObs_; }
    cv::Point2f rememberedObsBird() const { return rememberedObsBird_; }
    const YellowBypassPlan& lastPlan() const { return lastPlan_; }

    // 五次 C2 光滑多项式 / 广义贝塞尔横向偏移函数 l(s)（米，鸟瞰左负右正）：
    //   s(u) = 10u³ - 15u⁴ + 6u⁵，满足起止位置、一阶斜率、二阶曲率全部为 0（C2 连续），
    //   彻底消除进出绕障与回切汇入处的任何折角（肘弯），宽大平滑绕出赛道外再柔和切回！
    static float smoothQuintic(float u) {
        u = std::clamp(u, 0.f, 1.f);
        return u * u * u * (10.f + u * (-15.f + 6.f * u));
    }

    float evalLateralOffsetM(float sWorldM) const {
        if (!active_) return 0.f;
        if (sWorldM <= sStartM_ || sWorldM >= sEndM_) return 0.f;
        if (sWorldM < sPeak0M_) {
            const float L = std::max(0.18f, sPeak0M_ - sStartM_);
            const float u = (sWorldM - sStartM_) / L;
            return static_cast<float>(side_) * offsetM_ * smoothQuintic(u);
        }
        if (sWorldM <= sPeak1M_) {
            return static_cast<float>(side_) * offsetM_;
        }
        const float L = std::max(0.24f, sEndM_ - sPeak1M_);
        const float u = (sWorldM - sPeak1M_) / L;
        return static_cast<float>(side_) * offsetM_ * (1.f - smoothQuintic(u));
    }

    void advanceBlind(float dsM, std::chrono::steady_clock::time_point now,
                      const std::vector<cv::Point2f>* coastCenter = nullptr,
                      const std::vector<cv::Point2f>* coastLeft = nullptr,
                      const std::vector<cv::Point2f>* coastRight = nullptr,
                      const cv::Point2f* vehiclePoint = nullptr) {
        if (!active_) return;
        const float stepM = (std::isfinite(dsM) && dsM > 0.f) ? dsM : 0.f;
        sCarM_ += stepM;
        lastStepAt_ = now;
        hasLastTime_ = true;
        if (hasRememberedObs_ && stepM > 0.f) {
            constexpr float kPxPerM = 1.f / config::kMetersPerPixel;
            const float dsPx = std::clamp(stepM * kPxPerM, 0.f, 45.f);
            if (vehiclePoint != nullptr) {
                const float dth = std::clamp(lastCurvature_ * stepM, -0.18f, 0.18f);
                const float cRot = std::cos(-dth), sRot = std::sin(-dth);
                const float dx = rememberedObsBird_.x - vehiclePoint->x;
                const float dy = rememberedObsBird_.y - vehiclePoint->y;
                rememberedObsBird_ = {vehiclePoint->x + dx * cRot - dy * sRot,
                                      vehiclePoint->y + dx * sRot + dy * cRot + dsPx};
            } else {
                rememberedObsBird_.y += dsPx;
            }
        }
        // 盲区 SE(2) 滑行期间持续同步预测轨，绝不清空 hasPrevCurve_，
        // 这样滑行结束重新看见白道时仍能瞬间识破“跳到旁边并行邻道（如 H 方案右上环外圈）”的假中心线！
        if (coastCenter != nullptr && coastCenter->size() >= 6) {
            prevCenter_ = *coastCenter;
            if (coastLeft != nullptr) prevLeft_ = *coastLeft;
            if (coastRight != nullptr) prevRight_ = *coastRight;
            hasPrevCurve_ = true;
        } else {
            hasPrevCurve_ = false;
        }
        if (sCarM_ >= sEndM_ + 0.04f) reset();
    }

    // 提交新的赛道系黄障绕行轨并永久记住黄障道路坐标 (sObsM_, obsLatM_, rememberedObsBird_)；
    // 已在绕障期间即使短暂失去稳定性，只要在预期距离 ±0.28 m 内再次看到黄障仍继续刷新记忆锚点。
    void commitOrSync(const obstacle::Detection& target,
                      const std::vector<cv::Point2f>* roadCenter,
                      std::chrono::steady_clock::time_point now,
                      const YellowBypassConfig& cfg = {},
                      const cv::Mat* roadMask = nullptr,
                      const cv::Mat* blueMask = nullptr,
                      float roadHalfWidthPx = config::kRoadHalfWidth) {
        if (target.color != obstacle::Color::Yellow || !target.distanceValid) return;
        const float distM = target.forwardDistanceMm * 0.001f;
        if (distM < 0.02f || distM > cfg.triggerMaxMm * 0.001f) return;

        float measuredLatM = 0.f;
        bool latValid = false;
        if (roadCenter != nullptr && roadCenter->size() >= 2 &&
            std::isfinite(target.birdCenter.x) && std::isfinite(target.birdCenter.y)) {
            float cx = 0.f, slope = 0.f;
            if (sampleRoadCenterXAtY(*roadCenter, target.birdCenter.y, cx, slope)) {
                measuredLatM = std::clamp((target.birdCenter.x - cx) * config::kMetersPerPixel, -0.22f, 0.22f);
                latValid = true;
            }
        }

        if (!active_) {
            if (!target.stable) return;
            const int side = chooseSafestBypassSide(target, roadCenter, roadMask, blueMask, roadHalfWidthPx, cfg);
            active_ = true;
            side_ = side;
            offsetM_ = cfg.obstacleRadiusM + cfg.carHalfWidthM + cfg.safetyMarginM; // 0.26 m（朝开阔蓝区绕行）
            sCarM_ = 0.f;
            sObsM_ = distM;
            obsLatM_ = latValid ? measuredLatM : 0.f;
            if (std::isfinite(target.birdCenter.x) && std::isfinite(target.birdCenter.y)) {
                rememberedObsBird_ = target.birdCenter;
                hasRememberedObs_ = true;
            }
            sPeak0M_ = std::max(0.f, sObsM_ - cfg.clearFrontM);
            const float outLenM = std::clamp(sPeak0M_, 0.36f, 0.65f);
            sStartM_ = std::max(0.f, sPeak0M_ - outLenM);
            sPeak1M_ = sObsM_ + cfg.clearBackM;
            sEndM_ = sPeak1M_ + cfg.returnLenM;
            committedAt_ = now;
            lastStepAt_ = now;
            lastSeenAt_ = now;
            hasLastTime_ = true;
            seenThisFrame_ = true;
        } else {
            const float expectedRemainM = std::max(0.f, sObsM_ - sCarM_);
            if (!target.stable && std::abs(distM - expectedRemainM) > 0.28f) return;
            // 黄障仍可见时，直接以实测物理前向距离 distM 为真值锚定纵向进度 sCarM_ 与记住的鸟瞰坐标，
            // 彻底杜绝静止/台架/低速时被假车速向前盲推造成绕障曲线消失或抽风跳变！
            lastSeenAt_ = now;
            seenThisFrame_ = true;
            if (latValid) obsLatM_ = 0.65f * obsLatM_ + 0.35f * measuredLatM;
            if (std::isfinite(target.birdCenter.x) && std::isfinite(target.birdCenter.y)) {
                rememberedObsBird_ = hasRememberedObs_
                    ? (0.5f * rememberedObsBird_ + 0.5f * target.birdCenter)
                    : target.birdCenter;
                hasRememberedObs_ = true;
            }
            if (target.stable && distM > sObsM_ + 0.04f) {
                // 车被向后推或台架重新摆放：平滑重锚障碍起点，保持 sCarM_=0。
                sObsM_ = 0.5f * sObsM_ + 0.5f * distM;
                sPeak0M_ = std::max(0.f, sObsM_ - cfg.clearFrontM);
                const float outLenM = std::clamp(sPeak0M_, 0.36f, 0.65f);
                sStartM_ = std::max(0.f, sPeak0M_ - outLenM);
                sPeak1M_ = sObsM_ + cfg.clearBackM;
                sEndM_ = sPeak1M_ + cfg.returnLenM;
                sCarM_ = 0.f;
            } else {
                const float measuredS = std::max(0.f, sObsM_ - distM);
                sCarM_ = 0.45f * sCarM_ + 0.55f * measuredS;
            }
        }
    }

    // 每帧推进车体沿轨弧长 sCarM_，并把记住的黄障 Frenet 偏移 l(s) 投影到当帧实时可见赛道中线的法向上，
    // 输出完整虚拟绕障车道（bypassCenter + leftVirtualEdge + rightVirtualEdge）以及实时记住的障碍鸟瞰坐标。
    // 注意：不在入口清 seenThisFrame_，避免多候选循环中前一个候选拒收导致后一个候选丢失本帧已见标记；
    // 调用方在整帧结束时调 endFrame() 清零。
    bool stepAndProject(const std::vector<cv::Point2f>* liveRoadCenter,
                        const cv::Point2f& vehiclePoint,
                        float speedMps,
                        float dtSec,
                        float roadHalfWidthPx,
                        std::chrono::steady_clock::time_point now,
                        YellowBypassPlan& outPlan,
                        bool speedKnown = false,
                        bool yellowVisibleNow = false) {
        outPlan = {};
        if (!active_) return false;

        const bool sawNow = seenThisFrame_;
        const double sinceSeenMs = std::chrono::duration<double, std::milli>(now - lastSeenAt_).count();
        const double maxBlindMs = speedKnown ? 12000.0 : 6000.0;
        // 记住黄障坐标直到车体物理清尾越过 sEndM_：
        // 绝不因 <1s 短暂看不见黄障而放弃绕障；仅在真实走完 sEndM_ 或超长异常超时后才复位。
        if ((!yellowVisibleNow && sinceSeenMs > maxBlindMs) ||
            sCarM_ >= sEndM_ + 0.04f) {
            reset();
            return false;
        }

        float dtEff = dtSec;
        if (!(dtEff > 0.f)) {
            const float wallDt = hasLastTime_
                ? static_cast<float>(std::chrono::duration<double>(now - lastStepAt_).count())
                : 0.017f;
            dtEff = std::clamp(wallDt, 0.005f, 0.060f);
        }
        // 速度推进策略：
        // 1) 本帧已实测黄障距离（sawNow）：sCarM_ 已直接由 sObsM_ - distM 精确对齐，严禁再叠假车速；
        // 2) F407 实测车速已知（speedKnown）：严格采用真实车速（停车=0.0 m/s 纹丝不动，永不提前消失！）；
        // 3) 跳帧仍可见黄障且无车速输入：不盲推进（vEff=0），等下一检测帧用实测 distM 精确更新；
        // 4) 仅在黄障已离开视野且无 F407 车速遥测时，用保守 0.40 m/s 推演，绝不在 <1s 内误判已越障。
        const float realV = (std::isfinite(speedMps) && speedMps > 0.f) ? speedMps : 0.f;
        float vEff = 0.f;
        if (sawNow) {
            vEff = 0.f;
        } else if (speedKnown) {
            vEff = realV;
        } else if (yellowVisibleNow) {
            vEff = (realV > 0.08f) ? realV : 0.f;
        } else {
            vEff = (realV > 0.05f) ? realV : 0.40f;
        }
        const float sNextCarM = sCarM_ + vEff * dtEff;
        if (sNextCarM >= sEndM_ + 0.04f) {
            reset();
            return false;
        }

        if (liveRoadCenter == nullptr || liveRoadCenter->size() < 4) {
            return false;
        }

        // 先对原始基准线做严格单调向前过滤，根除单边急弯折返点导致的紫线打结自交（图2）。
        std::vector<cv::Point2f> cleanRoad;
        cleanRoad.reserve(liveRoadCenter->size());
        for (const auto& pt : *liveRoadCenter) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;
            if (cleanRoad.empty() || pt.y <= cleanRoad.back().y + 2.f) {
                cleanRoad.push_back(pt);
            }
        }
        if (cleanRoad.size() < 4) return false;

        // 从当帧真实赛道中线（双边或单边内推）按等距重采样并向前延伸至完整视野（允许超出摄像头左右与顶部 FOV），
        // 保证无论车体偏向左/右或弯道倾斜，虚拟绕障车道都严格贴地随真实赛道旋转平移。
        std::vector<cv::Point2f> baseLine = bird::resamplePoints(cleanRoad, config::kSampleSpacing);
        if (baseLine.size() < 4) return false;

        // 计算起点离车辆参考点的初始前向弧长（含切向投影）。
        const cv::Point2f p0 = baseLine.front();
        const cv::Point2f p1 = baseLine[std::min<std::size_t>(3, baseLine.size() - 1)];
        cv::Point2f t0 = p1 - p0;
        const float t0Len = static_cast<float>(cv::norm(t0));
        if (t0Len > 1e-4f) t0 *= (1.f / t0Len);
        else t0 = {0.f, -1.f};
        float sLocalPx = std::max(0.f, (p0.x - vehiclePoint.x) * t0.x + (p0.y - vehiclePoint.y) * t0.y);

        // 若近端起点在车前方较远，先向车前补一小段切线引导，防止近处缺口。
        if (sLocalPx > 20.f && sLocalPx < 140.f) {
            std::vector<cv::Point2f> prefix;
            for (float d = 10.f; d < sLocalPx; d += config::kSampleSpacing) {
                prefix.push_back(p0 - t0 * (sLocalPx - d));
            }
            if (!prefix.empty()) {
                prefix.insert(prefix.end(), baseLine.begin(), baseLine.end());
                baseLine = std::move(prefix);
                sLocalPx = 10.f;
            }
        }

        // 若远端赛道长度不足以覆盖整个回正大弧，用较长窗口（最多 15 点 ≈ 75 px）拟合稳健切向延长，
        // 避免单帧末端像素噪声让远端回正弧大幅左右摆动。
        const cv::Point2f pEnd = baseLine.back();
        const cv::Point2f pPrev = baseLine[baseLine.size() - std::min<std::size_t>(15, baseLine.size())];
        cv::Point2f tEnd = pEnd - pPrev;
        const float tEndLen = static_cast<float>(cv::norm(tEnd));
        if (tEndLen > 1e-4f) tEnd *= (1.f / tEndLen);
        else tEnd = {0.f, -1.f};
        while (baseLine.size() < 150 && baseLine.back().y > -240.f) {
            baseLine.push_back(baseLine.back() + tEnd * config::kSampleSpacing);
        }

        constexpr float kPxPerM = 1.f / config::kMetersPerPixel;
        outPlan.bypassCenter.reserve(baseLine.size());
        outPlan.leftVirtualEdge.reserve(baseLine.size());
        outPlan.rightVirtualEdge.reserve(baseLine.size());

        float sAccPx = sLocalPx;
        cv::Point2f estObsBird(0.f, 0.f);
        float bestObsErr = 1e9f;

        for (std::size_t i = 0; i < baseLine.size(); ++i) {
            if (i > 0) sAccPx += static_cast<float>(cv::norm(baseLine[i] - baseLine[i - 1]));
            const std::size_t iPrev = (i > 0) ? (i - 1) : 0;
            const std::size_t iNext = (i + 1 < baseLine.size()) ? (i + 1) : (baseLine.size() - 1);
            cv::Point2f tang = baseLine[iNext] - baseLine[iPrev];
            const float tangLen = static_cast<float>(cv::norm(tang));
            if (tangLen > 1e-4f) tang *= (1.f / tangLen);
            else tang = {0.f, -1.f};
            // 鸟瞰系车头朝 -y，右法向 n = (-tang.y, tang.x)（验证：tang=(0,-1) -> n=(+1,0) 向右）。
            const cv::Point2f rightNormal(-tang.y, tang.x);

            const float sWorldM = sNextCarM + sAccPx * config::kMetersPerPixel;
            const float latPx = evalLateralOffsetM(sWorldM) * kPxPerM;
            const cv::Point2f cPt = baseLine[i] + rightNormal * latPx;
            outPlan.bypassCenter.push_back(cPt);
            outPlan.leftVirtualEdge.push_back(cPt - rightNormal * roadHalfWidthPx);
            outPlan.rightVirtualEdge.push_back(cPt + rightNormal * roadHalfWidthPx);

            const float obsErr = std::abs(sWorldM - sObsM_);
            if (obsErr < bestObsErr) {
                bestObsErr = obsErr;
                estObsBird = baseLine[i] + rightNormal * (obsLatM_ * kPxPerM);
            }
        }
        // 若障碍已滚到 baseLine 近端之后，沿车前近端切向反推记住的障碍鸟瞰坐标，保证车旁/清尾段仍有精准坐标。
        const float sFirstM = sNextCarM + sLocalPx * config::kMetersPerPixel;
        if (sObsM_ < sFirstM && baseLine.size() >= 2) {
            const cv::Point2f r0(-t0.y, t0.x);
            const float behindPx = (sFirstM - sObsM_) * kPxPerM;
            estObsBird = baseLine.front() - t0 * behindPx + r0 * (obsLatM_ * kPxPerM);
        }

        outPlan.bypassCenter = bird::smoothPoints(outPlan.bypassCenter, 2);
        outPlan.leftVirtualEdge = bird::smoothPoints(outPlan.leftVirtualEdge, 2);
        outPlan.rightVirtualEdge = bird::smoothPoints(outPlan.rightVirtualEdge, 2);

        // 帧间 SE(2) 运动预测 + 指数平滑（EMA）：先把上一帧绕障曲线按 (ds, dtheta) 刚体推进到本帧坐标系，
        // 再与本帧新投影按 alpha 融合，大幅抑制实拍边线抖动与单双边切换带来的补线跳变！
        if (hasPrevCurve_ && prevCenter_.size() >= 6 && outPlan.bypassCenter.size() >= 6) {
            const float dsPx = std::clamp((vEff * dtEff) * kPxPerM, 0.f, 45.f);
            const float dth = std::clamp(lastCurvature_ * (vEff * dtEff), -0.18f, 0.18f);
            const float cRot = std::cos(-dth), sRot = std::sin(-dth);
            auto propLine = [&](const std::vector<cv::Point2f>& src) {
                std::vector<cv::Point2f> dst;
                dst.reserve(src.size());
                for (const auto& pt : src) {
                    const float dx = pt.x - vehiclePoint.x, dy = pt.y - vehiclePoint.y;
                    dst.emplace_back(vehiclePoint.x + dx * cRot - dy * sRot,
                                     vehiclePoint.y + dx * sRot + dy * cRot + dsPx);
                }
                return dst;
            };
            auto blendByY = [](std::vector<cv::Point2f>& cur, const std::vector<cv::Point2f>& pred, float alpha) {
                if (pred.size() < 2) return;
                for (auto& pt : cur) {
                    float px = 0.f;
                    bool found = false;
                    for (std::size_t j = 0; j + 1 < pred.size(); ++j) {
                        const float y0 = pred[j].y, y1 = pred[j + 1].y;
                        if ((pt.y >= std::min(y0, y1) && pt.y <= std::max(y0, y1)) && std::abs(y1 - y0) > 1e-3f) {
                            const float a = (pt.y - y0) / (y1 - y0);
                            px = pred[j].x + a * (pred[j + 1].x - pred[j].x);
                            found = true;
                            break;
                        }
                    }
                    // 仅当两帧预测残差在合理抖动范围内（<= 38 px）做平滑融合；大偏差时不拖尾滞后。
                    if (found && std::abs(pt.x - px) <= 38.f) {
                        pt.x = alpha * pt.x + (1.f - alpha) * px;
                    }
                }
            };
            const auto predCenter = propLine(prevCenter_);
            // 邻道跳变物理拦截（修复 H 方案黄障左侧仅隔 12cm 就是并行上环道导致回切错跳邻道）：
            // 计算本帧新投影绕障中线与上一帧 SE(2) 预测中线在重叠纵向区间的横向中位跳变；
            // 若单帧横向瞬移 > 65 px（约 15 cm），说明 liveRoad 误锁到了旁边并行赛道，坚决拒收并交由 SE(2) 盲区轨回正！
            std::vector<float> jumps;
            jumps.reserve(outPlan.bypassCenter.size());
            for (const auto& pt : outPlan.bypassCenter) {
                for (std::size_t j = 0; j + 1 < predCenter.size(); ++j) {
                    const float y0 = predCenter[j].y, y1 = predCenter[j + 1].y;
                    if ((pt.y >= std::min(y0, y1) && pt.y <= std::max(y0, y1)) && std::abs(y1 - y0) > 1e-3f) {
                        const float a = (pt.y - y0) / (y1 - y0);
                        const float px = predCenter[j].x + a * (predCenter[j + 1].x - predCenter[j].x);
                        jumps.push_back(std::abs(pt.x - px));
                        break;
                    }
                }
            }
            if (jumps.size() >= 4) {
                std::nth_element(jumps.begin(), jumps.begin() + jumps.size() / 2, jumps.end());
                if (jumps[jumps.size() / 2] > 65.f && (!yellowVisibleNow || realV > 0.12f)) {
                    outPlan = {};
                    return false;
                }
            }
            // 按真实 dtEff 自适应调整 EMA 权重：静止/低速下进一步收紧阻尼，彻底消除边线像素抖动导致的补线抖动。
            const float baseAlpha = std::clamp(1.f - std::exp(-dtEff / 0.035f), 0.35f, 0.78f);
            const float emaAlpha = (speedKnown && realV < 0.05f) ? std::min(baseAlpha, 0.28f) : baseAlpha;
            blendByY(outPlan.bypassCenter, predCenter, emaAlpha);
            blendByY(outPlan.leftVirtualEdge, propLine(prevLeft_), emaAlpha);
            blendByY(outPlan.rightVirtualEdge, propLine(prevRight_), emaAlpha);
        }
        sCarM_ = sNextCarM;
        lastStepAt_ = now;
        hasLastTime_ = true;
        prevCenter_ = outPlan.bypassCenter;
        prevLeft_ = outPlan.leftVirtualEdge;
        prevRight_ = outPlan.rightVirtualEdge;
        hasPrevCurve_ = outPlan.bypassCenter.size() >= 6;
        if (!sawNow) {
            rememberedObsBird_ = estObsBird;
            hasRememberedObs_ = true;
        } else if (!hasRememberedObs_) {
            rememberedObsBird_ = estObsBird;
            hasRememberedObs_ = true;
        }

        outPlan.valid = outPlan.bypassCenter.size() >= 6;
        outPlan.bypassSide = side_;
        outPlan.obstacleBird = rememberedObsBird_;
        outPlan.obstacleForwardMm = (sObsM_ - sCarM_) * 1000.f;
        outPlan.lateralOffsetPx = offsetM_ * kPxPerM;
        float minDist = 1e9f;
        for (const auto& pt : outPlan.bypassCenter) {
            minDist = std::min(minDist, static_cast<float>(cv::norm(pt - rememberedObsBird_)));
        }
        outPlan.minClearancePx = minDist;
        lastPlan_ = outPlan;
        return outPlan.valid;
    }

    // 终极兜底记忆推进：当实时道路候选因噪点/邻道拦截全部失败且外部滑行也到期时，
    // 只要尚未清尾越过记住的黄障坐标（sCarM_ < sEndM_），就用 SE(2) 刚体递推保持紫线和记住的障碍坐标不消失！
    bool stepMemoryFallback(const cv::Point2f& vehiclePoint,
                            float speedMps,
                            float dtSec,
                            float roadHalfWidthPx,
                            std::chrono::steady_clock::time_point now,
                            YellowBypassPlan& outPlan,
                            bool speedKnown = false) {
        outPlan = {};
        if (!active_ || !hasPrevCurve_ || prevCenter_.size() < 6) return false;

        const double sinceSeenMs = std::chrono::duration<double, std::milli>(now - lastSeenAt_).count();
        const double maxBlindMs = speedKnown ? 12000.0 : 6000.0;
        if (sinceSeenMs > maxBlindMs || sCarM_ >= sEndM_ + 0.04f) {
            reset();
            return false;
        }

        float dtEff = dtSec;
        if (!(dtEff > 0.f)) {
            const float wallDt = hasLastTime_
                ? static_cast<float>(std::chrono::duration<double>(now - lastStepAt_).count())
                : 0.017f;
            dtEff = std::clamp(wallDt, 0.005f, 0.060f);
        }
        const float realV = (std::isfinite(speedMps) && speedMps > 0.f) ? speedMps : 0.f;
        const float vEff = speedKnown ? realV : ((realV > 0.05f) ? realV : 0.40f);
        const float dsM = vEff * dtEff;
        const float sNextCarM = sCarM_ + dsM;
        if (sNextCarM >= sEndM_ + 0.04f) {
            reset();
            return false;
        }

        constexpr float kPxPerM = 1.f / config::kMetersPerPixel;
        const float dsPx = std::clamp(dsM * kPxPerM, 0.f, 45.f);
        const float dth = std::clamp(lastCurvature_ * dsM, -0.18f, 0.18f);
        const float cRot = std::cos(-dth), sRot = std::sin(-dth);
        auto propPt = [&](const cv::Point2f& pt) -> cv::Point2f {
            const float dx = pt.x - vehiclePoint.x, dy = pt.y - vehiclePoint.y;
            return {vehiclePoint.x + dx * cRot - dy * sRot,
                    vehiclePoint.y + dx * sRot + dy * cRot + dsPx};
        };
        auto propLine = [&](const std::vector<cv::Point2f>& src) {
            std::vector<cv::Point2f> dst;
            dst.reserve(src.size());
            for (const auto& pt : src) {
                const auto p = propPt(pt);
                if (p.y <= vehiclePoint.y + 80.f) dst.push_back(p);
            }
            return dst;
        };

        auto newCenter = propLine(prevCenter_);
        if (newCenter.size() < 6) return false;
        // 向前延伸末端切线，保证车前始终有足够长度供 Pure Pursuit 找到预瞄点。
        const cv::Point2f pEnd = newCenter.back();
        const cv::Point2f pPrev = newCenter[newCenter.size() - std::min<std::size_t>(10, newCenter.size())];
        cv::Point2f tEnd = pEnd - pPrev;
        const float tLen = static_cast<float>(cv::norm(tEnd));
        if (tLen > 1e-4f) tEnd *= (1.f / tLen);
        else tEnd = {0.f, -1.f};
        while (newCenter.size() < 120 && newCenter.back().y > vehiclePoint.y - 260.f) {
            newCenter.push_back(newCenter.back() + tEnd * config::kSampleSpacing);
        }

        std::vector<cv::Point2f> newLeft, newRight;
        newLeft.reserve(newCenter.size());
        newRight.reserve(newCenter.size());
        for (std::size_t i = 0; i < newCenter.size(); ++i) {
            const std::size_t i0 = i > 0 ? i - 1 : 0;
            const std::size_t i1 = i + 1 < newCenter.size() ? i + 1 : newCenter.size() - 1;
            cv::Point2f tg = newCenter[i1] - newCenter[i0];
            const float l = static_cast<float>(cv::norm(tg));
            if (l > 1e-4f) tg *= (1.f / l);
            else tg = {0.f, -1.f};
            const cv::Point2f rn(-tg.y, tg.x);
            newLeft.push_back(newCenter[i] - rn * roadHalfWidthPx);
            newRight.push_back(newCenter[i] + rn * roadHalfWidthPx);
        }

        if (hasRememberedObs_) rememberedObsBird_ = propPt(rememberedObsBird_);
        sCarM_ = sNextCarM;
        lastStepAt_ = now;
        hasLastTime_ = true;
        prevCenter_ = newCenter;
        prevLeft_ = newLeft;
        prevRight_ = newRight;
        hasPrevCurve_ = newCenter.size() >= 6;

        outPlan.valid = hasPrevCurve_;
        outPlan.bypassSide = side_;
        outPlan.obstacleBird = rememberedObsBird_;
        outPlan.obstacleForwardMm = (sObsM_ - sCarM_) * 1000.f;
        outPlan.lateralOffsetPx = offsetM_ * kPxPerM;
        outPlan.bypassCenter = std::move(newCenter);
        outPlan.leftVirtualEdge = std::move(newLeft);
        outPlan.rightVirtualEdge = std::move(newRight);
        lastPlan_ = outPlan;
        return outPlan.valid;
    }

private:
    bool active_ = false;
    int side_ = -1;
    float sCarM_ = 0.f;
    float sObsM_ = 0.f;
    float sStartM_ = 0.f;
    float sPeak0M_ = 0.f;
    float sPeak1M_ = 0.f;
    float sEndM_ = 0.f;
    float offsetM_ = 0.27f;
    float obsLatM_ = 0.f;
    cv::Point2f rememberedObsBird_{0.f, 0.f};
    bool hasRememberedObs_ = false;
    bool hasLastTime_ = false;
    bool seenThisFrame_ = false;
    float lastCurvature_ = 0.f;
    bool hasPrevCurve_ = false;
    std::vector<cv::Point2f> prevCenter_;
    std::vector<cv::Point2f> prevLeft_;
    std::vector<cv::Point2f> prevRight_;
    std::chrono::steady_clock::time_point committedAt_{};
    std::chrono::steady_clock::time_point lastStepAt_{};
    std::chrono::steady_clock::time_point lastSeenAt_{};
    YellowBypassPlan lastPlan_;
};

} // namespace obstacle_nav
