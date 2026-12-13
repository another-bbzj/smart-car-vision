#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>
#include "bird_view.hpp"
#include "ring_state.hpp"
#include "track_config.hpp"

namespace ring_geo {

struct CircleFit {
    bool valid = false;
    cv::Point2f center{0.f, 0.f};
    float radius = 0.f;
    float rms = 1e9f;
    float spanDeg = 0.f;
};

// Kasa 代数圆拟合：对鸟瞰坐标下的一段圆弧直接求解圆心、半径、残差与包角。
inline CircleFit fitCircle2f(const std::vector<cv::Point2f>& pts) {
    CircleFit out;
    if (pts.size() < 6) return out;

    double mx = 0.0, my = 0.0;
    for (const auto& p : pts) { mx += p.x; my += p.y; }
    mx /= static_cast<double>(pts.size());
    my /= static_cast<double>(pts.size());

    double suu = 0.0, suv = 0.0, svv = 0.0, suuu = 0.0, svvv = 0.0, suvv = 0.0, svuu = 0.0;
    for (const auto& p : pts) {
        const double u = p.x - mx;
        const double v = p.y - my;
        const double uu = u * u, vv = v * v;
        suu += uu; suv += u * v; svv += vv;
        suuu += uu * u; svvv += vv * v;
        suvv += u * vv; svuu += v * uu;
    }
    const double det = suu * svv - suv * suv;
    if (std::abs(det) < 1e-6) return out;

    const double rhs1 = 0.5 * (suuu + suvv);
    const double rhs2 = 0.5 * (svvv + svuu);
    const double uc = (rhs1 * svv - rhs2 * suv) / det;
    const double vc = (suu * rhs2 - suv * rhs1) / det;
    const double cx = mx + uc;
    const double cy = my + vc;
    if (!std::isfinite(cx) || !std::isfinite(cy)) return out;

    double rSum = 0.0;
    for (const auto& p : pts) rSum += std::hypot(p.x - cx, p.y - cy);
    const double r = rSum / static_cast<double>(pts.size());
    if (!std::isfinite(r) || r < 20.0 || r > 600.0) return out;

    double errSq = 0.0;
    std::vector<float> angles;
    angles.reserve(pts.size());
    for (const auto& p : pts) {
        const double d = std::hypot(p.x - cx, p.y - cy) - r;
        errSq += d * d;
        angles.push_back(std::atan2(static_cast<float>(p.y - cy), static_cast<float>(p.x - cx)));
    }
    // 沿弧累计相邻角度差，计算真实包角（避免 ±pi 跳变）。
    float swept = 0.f;
    for (std::size_t i = 1; i < angles.size(); ++i) {
        float da = angles[i] - angles[i - 1];
        while (da > static_cast<float>(CV_PI)) da -= 2.f * static_cast<float>(CV_PI);
        while (da < -static_cast<float>(CV_PI)) da += 2.f * static_cast<float>(CV_PI);
        swept += da;
    }
    out.valid = true;
    out.center = cv::Point2f(static_cast<float>(cx), static_cast<float>(cy));
    out.radius = static_cast<float>(r);
    out.rms = static_cast<float>(std::sqrt(errSq / static_cast<double>(pts.size())));
    out.spanDeg = std::abs(swept) * 180.f / static_cast<float>(CV_PI);
    return out;
}

// 画面中识别出的环岛中心圆岛几何信息（鸟瞰 + 原图双坐标）。
struct RingIslandInfo {
    bool valid = false;
    bool leftRing = false;
    bool hasWhiteAbove = false;
    bool hasWhiteBelow = false;
    cv::Point2f center{0.f, 0.f};       // 鸟瞰拟合圆心
    float radius = 0.f;                 // 鸟瞰拟合半径（px）
    float fitRms = 0.f;
    float spanDeg = 0.f;
    cv::Point2f tangentPt{0.f, 0.f};    // 朝向主直道最凸出的切点（图4圆岛最左端）
    cv::Point2f topPt{0.f, 0.f};        // 鸟瞰最远端（最小 y）
    cv::Point2f bottomPt{0.f, 0.f};     // 鸟瞰最近端（最大 y）
    cv::Point tangentImg{-1, -1};       // 切点在原图中的位置
    int topImgY = 0;
    int bottomImgY = 0;
    std::vector<cv::Point2f> birdArc;   // 鸟瞰重采样后的圆岛弧线
};

// 画面顶部识别出的环岛外环上沿弧线与远端外角点（图4顶部绿线与左上外角）。
struct RingUpperOuterInfo {
    bool valid = false;
    cv::Point2f farCorner{0.f, 0.f};    // 外直道接入外环弧的远端转折点
    std::vector<cv::Point2f> birdArc;   // 从靠近直道侧向环岛侧展开的外环上沿弧线
};

// 统一补线数据包：同时给出直道+入环的完整外侧补线、内侧封口线/岛弧、以及零穿岛中线。
struct UnifiedRingGuide {
    bool valid = false;
    bool readyToTurn = false;           // true 表示圆岛已靠近车头，预瞄点已可安全切入弯段
    float farTurnDistM = -1.f;          // 估算到远端转入点的沿路距离（m），供 BEGIN 阶段 d_brake 制动门禁使用
    std::vector<cv::Point2f> outerEdge; // 外侧完整边界（直段 + 绕岛顶部弧段，图4左+顶绿线）
    std::vector<cv::Point2f> sealEdge;  // 近端缺口直线封口（图1水平红线 / 图4右侧竖绿线）
    std::vector<cv::Point2f> center;    // 保证 100% 落在白色路面且不碰圆岛的安全中线
};

// 第 4 节统一环岛路线结构：渲染显示与 PP/MPC 严格消费同一份双边成对结果。
struct RingRoute {
    int side = 0;                          // -1 左环，+1 右环
    bird::RingState phase = bird::RingState::None;
    std::vector<cv::Point2f> left;         // 成对左边界（近 -> 远）
    std::vector<cv::Point2f> right;        // 成对右边界（近 -> 远）
    std::vector<cv::Point2f> center;       // 由成对 (left[i], right[i]) 中点求得的唯一中线
    std::string source = "NONE";
    bool measured = false;
    float ageMs = 0.f;
    float travelM = 0.f;
    std::string rejectReason;
    bool valid() const { return center.size() >= 6 && left.size() >= 6 && right.size() >= 6; }
};

// 按起终切向与可控柄长比例构造平滑三次 Bézier 曲线（供入环与出环双边补线共用）。
inline std::vector<cv::Point2f> buildCubicBezierCurve(const cv::Point2f& p0,
                                                      const cv::Point2f& tStartRaw,
                                                      const cv::Point2f& p3,
                                                      const cv::Point2f& tEndRaw,
                                                      float handleRatio = 0.34f,
                                                      int steps = 28) {
    const cv::Point2f chord = p3 - p0;
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (!std::isfinite(chordLen) || chordLen < 12.f || steps < 4) return {};
    const cv::Point2f chordUnit = chord / chordLen;
    auto normOr = [&](const cv::Point2f& v) {
        const float l = static_cast<float>(cv::norm(v));
        return (l > 1e-3f && std::isfinite(l)) ? (v / l) : chordUnit;
    };
    const cv::Point2f t0 = normOr(tStartRaw);
    const cv::Point2f t3 = normOr(tEndRaw);
    const float hr = std::clamp(handleRatio, 0.15f, 0.50f);
    const cv::Point2f p1 = p0 + t0 * (hr * chordLen);
    const cv::Point2f p2 = p3 - t3 * (hr * chordLen);
    std::vector<cv::Point2f> pts;
    pts.reserve(static_cast<std::size_t>(steps + 1));
    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const float u = 1.f - t;
        pts.push_back(p0 * (u * u * u) +
                      p1 * (3.f * u * u * t) +
                      p2 * (3.f * u * t * t) +
                      p3 * (t * t * t));
    }
    return bird::resamplePoints(pts, config::kSampleSpacing);
}

// 成对双边几何校验与中线合成（第 4 节统一门禁）：
//   1) 按近到远弧长配对左右边线；
//   2) 检查切向、点序（禁止回折）、法向宽度 [0.55*W, 1.55*W]、边线不交叉；
//   3) 由成对中点生成 center，并检查与内岛/蓝区/车身扫掠净距。
inline bool validateAndPairDualEdge(const std::vector<cv::Point2f>& rawLeft,
                                    const std::vector<cv::Point2f>& rawRight,
                                    const cv::Mat& road,
                                    const RingIslandInfo& island,
                                    float halfWidth,
                                    std::vector<cv::Point2f>& outLeft,
                                    std::vector<cv::Point2f>& outRight,
                                    std::vector<cv::Point2f>& outCenter,
                                    std::string& rejectReason) {
    outLeft.clear();
    outRight.clear();
    outCenter.clear();
    if (rawLeft.size() < 6 || rawRight.size() < 6) {
        rejectReason = "dual_too_short";
        return false;
    }
    const auto L = bird::resamplePoints(rawLeft, config::kSampleSpacing);
    const auto R = bird::resamplePoints(rawRight, config::kSampleSpacing);
    if (L.size() < 6 || R.size() < 6) {
        rejectReason = "dual_resample_short";
        return false;
    }
    const std::size_t n = std::min<std::size_t>(std::max(L.size(), R.size()), 120);
    auto sampleAtFrac = [](const std::vector<cv::Point2f>& pts, float frac) -> cv::Point2f {
        const float pos = std::clamp(frac, 0.f, 1.f) * static_cast<float>(pts.size() - 1);
        const std::size_t idx = static_cast<std::size_t>(pos);
        if (idx + 1 >= pts.size()) return pts.back();
        const float alpha = pos - static_cast<float>(idx);
        return pts[idx] * (1.f - alpha) + pts[idx + 1] * alpha;
    };
    const float roadW = 2.f * halfWidth;
    std::vector<cv::Point2f> pL, pR, pC;
    pL.reserve(n);
    pR.reserve(n);
    pC.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const float frac = static_cast<float>(i) / static_cast<float>(n - 1);
        const cv::Point2f lp = sampleAtFrac(L, frac);
        const cv::Point2f rp = sampleAtFrac(R, frac);
        const cv::Point2f mid = (lp + rp) * 0.5f;
        if (!std::isfinite(mid.x) || !std::isfinite(mid.y)) continue;
        // 计算局部前进切向（鸟瞰 y 向下，前进为 -y）
        const float f0 = (i > 0) ? (static_cast<float>(i - 1) / static_cast<float>(n - 1)) : 0.f;
        const float f1 = (i + 1 < n) ? (static_cast<float>(i + 1) / static_cast<float>(n - 1)) : 1.f;
        const cv::Point2f fwd = ((sampleAtFrac(L, f1) + sampleAtFrac(R, f1)) -
                                 (sampleAtFrac(L, f0) + sampleAtFrac(R, f0))) * 0.5f;
        const float fwdLen = static_cast<float>(cv::norm(fwd));
        if (fwdLen < 1e-3f) continue;
        // 拒绝明显向车尾倒折的异常点序
        if (i > 0 && fwd.y > 0.65f * fwdLen) {
            if (pC.size() >= 6) break;
            rejectReason = "dual_backward_order";
            return false;
        }
        const cv::Point2f rightward(-fwd.y / fwdLen, fwd.x / fwdLen);
        const cv::Point2f across = rp - lp;
        const float normalWidth = across.dot(rightward);
        // 检查边线交叉（normalWidth <= 0）及异常缩窄/过度张开
        if (normalWidth < 0.50f * roadW || normalWidth > 1.65f * roadW) {
            if (pC.size() >= 6) break;
            rejectReason = (normalWidth <= 0.f) ? "dual_edges_crossed" : "dual_width_invalid";
            return false;
        }
        pL.push_back(lp);
        pR.push_back(rp);
        pC.push_back(mid);
    }
    if (pC.size() < 6) {
        rejectReason = "dual_paired_short";
        return false;
    }
    // 车身轮廓扫掠净距与内岛/白路校验
    if (island.valid) {
        const float minBodyCenterDist = island.radius + 0.42f * halfWidth;
        for (const auto& cp : pC) {
            if (cv::norm(cp - island.center) < minBodyCenterDist) {
                rejectReason = "dual_island_collision";
                return false;
            }
        }
    }
    if (!road.empty()) {
        int visible = 0, dark = 0;
        for (const auto& cp : pC) {
            const cv::Point img = bird::transformBirdPointToImage(cp);
            if (img.x >= 2 && img.x < road.cols - 2 && img.y >= 14 && img.y < road.rows - 2) {
                ++visible;
                if (cv::countNonZero(road(cv::Rect(img.x - 1, img.y - 1, 3, 3))) < 4) ++dark;
            }
        }
        if (visible >= 4 && dark * 4 > visible) {
            rejectReason = "dual_off_road";
            return false;
        }
    }
    outLeft = std::move(pL);
    outRight = std::move(pR);
    outCenter = bird::smoothPoints(pC, 2);
    rejectReason.clear();
    return true;
}

// 铁律检查：任意候选中线必须落在白色路面上，且绝对不能切穿识别出的暗色圆岛。
inline bool isPathCollisionFree(const cv::Mat& road,
                                const std::vector<cv::Point2f>& center,
                                const RingIslandInfo& island,
                                float halfWidth) {
    if (center.size() < 4) return false;
    int visible = 0, dark = 0;
    const float minIslandDist = island.valid ? (island.radius + 0.42f * halfWidth) : 0.f;
    for (const auto& pt : center) {
        if (island.valid && cv::norm(pt - island.center) < minIslandDist) return false;
        if (!road.empty()) {
            const cv::Point img = bird::transformBirdPointToImage(pt);
            if (img.x >= 2 && img.x < road.cols - 2 && img.y >= 14 && img.y < road.rows - 2) {
                ++visible;
                if (cv::countNonZero(road(cv::Rect(img.x - 1, img.y - 1, 3, 3))) < 4) ++dark;
            }
        }
    }
    return visible == 0 || dark * 5 <= visible;
}

// 从二值路面掩膜的暗色连通域中直接识别环岛内圆岛（支持圆岛被画面左右边裁切一半的实拍形态，如图3/图4）。
inline RingIslandInfo detectRingIsland(const cv::Mat& road,
                                       const std::vector<cv::Point2f>& outer,
                                       bool leftRing, float halfWidth) {
    RingIslandInfo best;
    if (road.empty() || road.type() != CV_8UC1) return best;

    const int W = road.cols, H = road.rows;
    const int topCut = 14;
    cv::Mat dark;
    cv::bitwise_not(road, dark);
    dark.rowRange(0, topCut).setTo(0);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(dark, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    const float roadW = 2.f * halfWidth;
    const float ringSign = leftRing ? -1.f : +1.f;
    // 若有外侧边线，先估一条参考直线，用于过滤远方无关赛道。
    bool hasOuterRef = outer.size() >= 10;
    cv::Point2f outerOrigin(0.f, 0.f), outerToward(ringSign, 0.f);
    if (hasOuterRef) {
        const std::size_t tip = std::min(outer.size() - 1, std::size_t(30));
        const cv::Point2f chord = outer[tip] - outer.front();
        const float len = static_cast<float>(cv::norm(chord));
        if (len > 25.f && chord.y < -10.f) {
            outerOrigin = outer.front();
            outerToward = cv::Point2f(-chord.y, chord.x) * (ringSign / len);
        } else {
            hasOuterRef = false;
        }
    }

    float bestScore = -1e9f;
    for (const auto& c : contours) {
        if (c.size() < 36) continue;
        const cv::Rect box = cv::boundingRect(c);
        if (box.width < 26 || box.height < 22 || box.width > W * 85 / 100) continue;
        const double area = cv::contourArea(c);
        if (area < 500.0) continue;

        // 排除贴在外侧直道边墙上的背景大块（右环岛时贴左边 x<=2 的是左外墙，不是圆岛）。
        const bool touchesLeftBorder = box.x <= 2;
        const bool touchesRightBorder = box.x + box.width >= W - 3;
        if (!leftRing && touchesLeftBorder && !touchesRightBorder && box.y + box.height > H - 20) continue;
        if (leftRing && touchesRightBorder && !touchesLeftBorder && box.y + box.height > H - 20) continue;
        // 若暗色块从顶部贯穿到底部且顶边紧贴 topCut，多半是外墙而非圆岛。
        if (box.y <= topCut + 1 && box.y + box.height >= H - 3) continue;

        // 提取未贴图像边界的“朝向路面弧段”像素。
        std::vector<cv::Point> rawArc;
        rawArc.reserve(c.size());
        for (const auto& p : c) {
            if (p.x > 3 && p.x < W - 4 && p.y > topCut + 1 && p.y < H - 4) {
                rawArc.push_back(p);
            }
        }
        if (rawArc.size() < 20) continue;

        // 找朝向路面最突出的点（右环岛取最小 x，左环岛取最大 x）。
        auto tanIt = leftRing
            ? std::max_element(rawArc.begin(), rawArc.end(),
                               [](const cv::Point& a, const cv::Point& b) { return a.x < b.x; })
            : std::min_element(rawArc.begin(), rawArc.end(),
                               [](const cv::Point& a, const cv::Point& b) { return a.x < b.x; });
        const cv::Point tanImg = *tanIt;

        // 校验朝向路面一侧必须是白路（排除图像角落黑边或外墙）。
        int roadSideWhite = 0;
        for (int k = 6; k <= 34; k += 4) {
            const int px = tanImg.x - static_cast<int>(ringSign) * k;
            if (px >= 0 && px < W && road.at<uchar>(tanImg.y, px)) ++roadSideWhite;
        }
        if (roadSideWhite < 4) continue;

        // 检查圆岛下方与上方是否存在白色赛道（环岛核心拓扑：下方是第一缺口、上方是绕岛通道）。
        int topY = H, botY = 0;
        for (const auto& p : rawArc) {
            if (p.y < topY) topY = p.y;
            if (p.y > botY) botY = p.y;
        }
        const int probeX = std::clamp(tanImg.x + static_cast<int>(ringSign) * std::min(30, box.width / 3),
                                      4, W - 5);
        int whiteBelow = 0, whiteAbove = 0;
        for (int y = botY + 3; y < std::min(H - 2, botY + 65); y += 3) {
            if (road.at<uchar>(y, probeX) || road.at<uchar>(y, tanImg.x)) ++whiteBelow;
        }
        for (int y = topY - 3; y > std::max(topCut, topY - 55); y -= 3) {
            if (road.at<uchar>(y, probeX) || road.at<uchar>(y, tanImg.x)) ++whiteAbove;
        }
        const bool hasBelow = whiteBelow >= 3;
        const bool hasAbove = whiteAbove >= 2;
        if (!hasBelow && !hasAbove) continue;

        // 把连续弧段按原图顺序抽取最长连续非贴边段，避免跨边界跳变。
        std::vector<cv::Point> longestSeg, curSeg;
        for (std::size_t i = 0; i < c.size() * 2; ++i) {
            const cv::Point& p = c[i % c.size()];
            const bool inside = p.x > 3 && p.x < W - 4 && p.y > topCut + 1 && p.y < H - 4;
            if (inside) {
                if (curSeg.size() < c.size()) curSeg.push_back(p);
                if (curSeg.size() > longestSeg.size()) longestSeg = curSeg;
            } else {
                curSeg.clear();
            }
        }
        if (longestSeg.size() < 20) continue;

        std::vector<cv::Point2f> mapped;
        mapped.reserve(longestSeg.size() / 2 + 1);
        for (std::size_t i = 0; i < longestSeg.size(); i += 2) {
            const auto& p = longestSeg[i];
            const float bx = UndistInverseMapW[p.y][p.x];
            const float by = UndistInverseMapH[p.y][p.x];
            if (std::isfinite(bx) && std::isfinite(by) &&
                bx >= -80.f && bx <= 720.f && by >= 10.f && by <= 540.f) {
                mapped.emplace_back(bx, by);
            }
        }
        if (mapped.size() < 8) continue;
        const auto birdArc = bird::resamplePoints(bird::smoothPoints(mapped, 2), config::kSampleSpacing);
        if (birdArc.size() < 8) continue;

        const CircleFit fit = fitCircle2f(birdArc);
        if (!fit.valid) continue;
        // 环岛内岛半径合理范围（约 10 cm ~ 70 cm，兼容透视误差）与圆度门槛（排除矩形/直边块）。
        if (fit.radius < 42.f || fit.radius > 300.f || fit.rms > 18.f || fit.spanDeg < 28.f) continue;

        cv::Point2f tanBird = birdArc.front();
        cv::Point2f topBird = birdArc.front();
        cv::Point2f botBird = birdArc.front();
        for (const auto& bp : birdArc) {
            if (leftRing ? (bp.x > tanBird.x) : (bp.x < tanBird.x)) tanBird = bp;
            if (bp.y < topBird.y) topBird = bp;
            if (bp.y > botBird.y) botBird = bp;
        }
        // 圆心必须在圆岛暗色内部（右环岛圆心在最左切点右侧，左环岛在最右切点左侧）。
        if (ringSign * (fit.center.x - tanBird.x) < 12.f) continue;

        // 若存在外侧直边，校验圆岛切点位于外边线的环岛侧且间距接近 1 个车道宽。
        if (hasOuterRef) {
            const float lat = (tanBird - outerOrigin).dot(outerToward);
            if (lat < 0.55f * roadW || lat > 2.4f * roadW) continue;
        }

        // 综合评分：优先上下均有白路、包角大、拟合误差小且靠车较近的圆岛。
        const float score = (hasBelow && hasAbove ? 120.f : 0.f) +
            fit.spanDeg * 1.2f - fit.rms * 4.f + tanBird.y * 0.15f;
        if (score > bestScore) {
            bestScore = score;
            best.valid = true;
            best.leftRing = leftRing;
            best.hasWhiteAbove = hasAbove;
            best.hasWhiteBelow = hasBelow;
            best.center = fit.center;
            best.radius = fit.radius;
            best.fitRms = fit.rms;
            best.spanDeg = fit.spanDeg;
            best.tangentPt = tanBird;
            best.topPt = topBird;
            best.bottomPt = botBird;
            best.tangentImg = tanImg;
            best.topImgY = topY;
            best.bottomImgY = botY;
            best.birdArc = birdArc;
        }
    }
    return best;
}

// 沿着圆岛上方的白色环岛通道向上扫描，直接捕捉顶部外环弧线与远端外角点（对应图4顶部绿线）。
inline RingUpperOuterInfo detectRingUpperOuterArc(const cv::Mat& road,
                                                  const std::vector<cv::Point2f>& outer,
                                                  const RingIslandInfo& island,
                                                  bool leftRing) {
    RingUpperOuterInfo out;
    if (road.empty() || !island.valid) return out;
    const int W = road.cols, H = road.rows;
    const int step = leftRing ? -4 : +4;

    int startX = std::clamp(island.tangentImg.x - (leftRing ? -70 : 70), 8, W - 9);
    if (!outer.empty()) {
        // 用外侧边线靠近圆岛高度处对应的原图 x 作为扫描起点，紧贴左上/右上外角。
        cv::Point2f nearOuter = outer.back();
        float bestDy = 1e9f;
        for (const auto& p : outer) {
            const float dy = std::abs(p.y - island.tangentPt.y);
            if (dy < bestDy) { bestDy = dy; nearOuter = p; }
        }
        const cv::Point outerImg = bird::transformBirdPointToImage(nearOuter);
        if (outerImg.x >= 8 && outerImg.x < W - 8) startX = outerImg.x;
    }

    const int baseScanY = std::clamp(std::min(island.tangentImg.y, island.topImgY + 20), 22, H - 10);
    std::vector<cv::Point> upperPixels;
    for (int x = startX; x >= 6 && x < W - 6; x += step) {
        // 先找到该列中位于圆岛上方白路里的起点。
        int y = baseScanY;
        if (!road.at<uchar>(y, x)) {
            int probe = y;
            while (probe > 16 && !road.at<uchar>(probe, x)) --probe;
            if (probe <= 16 || !road.at<uchar>(probe, x)) {
                if (upperPixels.size() >= 6) break;
                upperPixels.clear();
                continue;
            }
            y = probe;
        }
        // 沿白路向上找顶部外环暗色墙。
        while (y > 8 && road.at<uchar>(y, x)) --y;
        if (y <= 8) continue;
        // 顶部暗墙需有一定厚度，过滤单像素斑点。
        int darkAbove = 0;
        for (int k = 0; k < 5 && y - k >= 0; ++k) darkAbove += !road.at<uchar>(y - k, x);
        if (darkAbove < 3) continue;
        if (!upperPixels.empty() && std::abs((y + 1) - upperPixels.back().y) > 30) {
            if (upperPixels.size() >= 6) break;
            upperPixels.clear();
            continue;
        }
        upperPixels.emplace_back(x, y + 1);
    }

    if (upperPixels.size() < 5) return out;
    std::vector<cv::Point2f> mapped;
    mapped.reserve(upperPixels.size());
    for (const auto& p : upperPixels) {
        const float bx = UndistInverseMapW[p.y][p.x];
        const float by = UndistInverseMapH[p.y][p.x];
        if (std::isfinite(bx) && std::isfinite(by) &&
            bx >= -80.f && bx <= 720.f && by >= -30.f && by <= 520.f) {
            mapped.emplace_back(bx, by);
        }
    }
    if (mapped.size() < 4) return out;
    out.birdArc = bird::resamplePoints(bird::smoothPoints(mapped, 1), config::kSampleSpacing);
    if (out.birdArc.size() < 4) return out;
    out.farCorner = out.birdArc.front();
    // 若扫描起点紧贴外侧直墙，优先取直墙折入顶部外环弧的真实转折角点作为 farCorner。
    cv::Point2f bendPt;
    float bendAngle = 0.f;
    if (bird::findCorner(out.birdArc, bendPt, bendAngle, 3, 25.f, 155.f, leftRing ? -1 : +1)) {
        out.farCorner = bendPt;
    } else if (!outer.empty()) {
        const float ringSign = leftRing ? -1.f : +1.f;
        const float outerRefX = outer.front().x;
        for (const auto& pt : out.birdArc) {
            if (ringSign * (pt.x - outerRefX) >= 24.f) { out.farCorner = pt; break; }
        }
    }
    out.valid = true;
    return out;
}

// 核心几何重建（图4 完整方案）：
// 基于识别到的圆岛 (cx, cy, R) 与顶部外环弧线，构造一条“先顺外直道安全越过圆岛、
// 再沿同心外环弧绕过圆岛顶部入环”的零穿岛连续路径，并同步生成右侧近端直线封口线。
inline UnifiedRingGuide buildIslandAwareRingGuide(const cv::Mat& road,
                                                  const std::vector<cv::Point2f>& outer,
                                                  const std::vector<cv::Point2f>& inner,
                                                  const RingIslandInfo& island,
                                                  const RingUpperOuterInfo& upperOuter,
                                                  const cv::Point2f& vehicle,
                                                  float lookaheadPx,
                                                  bool leftRing, float halfWidth) {
    UnifiedRingGuide guide;
    if (!island.valid) return guide;

    const float ringSign = leftRing ? -1.f : +1.f; // 从外侧指向环岛侧
    const float roadW = 2.f * halfWidth;
    const float rIn = island.radius;
    const float rMid = rIn + halfWidth;
    const float rOut = rIn + roadW;
    const float cx = island.center.x;
    const float cy = island.center.y;

    // 1) 外侧直段起点与参考 x：尽量锚定实测外边线，避免脱离真实赛道。
    float outerStraightX = cx - ringSign * rOut;
    float nearY = vehicle.y - 25.f;
    if (outer.size() >= 6) {
        // 若外边线已接近圆岛切点侧，取靠近圆岛 y 或近端的均值对齐。
        nearY = outer.front().y;
        float xAtCy = outer.front().x;
        float bestDy = 1e9f;
        for (const auto& p : outer) {
            const float dy = std::abs(p.y - cy);
            if (dy < bestDy) { bestDy = dy; xAtCy = p.x; }
        }
        // 只在几何合理范围内融合实测外边线，防止偏离圆岛过远。
        if (std::abs(xAtCy - outerStraightX) <= 0.85f * halfWidth) {
            outerStraightX = xAtCy;
        }
    } else if (inner.size() >= 6) {
        nearY = inner.front().y;
    }

    // 2) 近端直线封口（图1 水平红线 / 图4 右侧竖绿线）：从近端环岛侧直拉到圆岛切点 tangentPt。
    if (nearY > island.tangentPt.y + 20.f) {
        const cv::Point2f sealStart(outerStraightX + ringSign * roadW, nearY);
        const cv::Point2f sealEnd = island.tangentPt;
        guide.sealEdge = bird::resamplePoints({sealStart, sealEnd}, config::kSampleSpacing);
    }

    // 3) 构造完整外侧边界 outerEdge（图4 左侧黄线直段 + 顶部绿色绕岛外弧）：
    //    在 cy 下方预留 0.35*rIn 的平滑过渡带，消除直转圆折角，既保证远距直道稳走（图4不撞岛），
    //    又保证圆岛靠近车头时预瞄自然切入顺滑入环弧线。
    const float turnStartY = cy + 0.35f * rIn;
    std::vector<cv::Point2f> rawOuter;
    std::vector<cv::Point2f> rawCenter;
    const float spacing = config::kSampleSpacing;

    if (nearY > turnStartY + spacing) {
        // 先保留实测外边线在 y >= turnStartY 的真实段（防止外边线本身有小斜角时强行拉竖直）。
        bool usedMeasuredStraight = false;
        if (outer.size() >= 6) {
            for (const auto& p : outer) {
                if (p.y >= turnStartY) {
                    // 保证外侧点位于圆岛外侧足够远，避免追到圆岛本身。
                    if (cv::norm(p - island.center) >= rIn + 1.35f * halfWidth) {
                        rawOuter.push_back(p);
                    }
                }
            }
            usedMeasuredStraight = rawOuter.size() >= 4;
        }
        if (!usedMeasuredStraight) {
            rawOuter.clear();
            for (float y = nearY; y > turnStartY; y -= spacing) {
                rawOuter.emplace_back(outerStraightX, y);
            }
        }
    }

    // 计算同心外弧起始角：从略低于圆心的 -14° 平滑起弧绕至 82°（完全切入环岛通道），
    // 若车已经越过圆心则从当前角度接续，杜绝直段接圆弧的硬拐点。
    const float startAngleDeg = nearY >= turnStartY ? -14.f
        : std::clamp(std::asin(std::clamp((cy - nearY) / rOut, -0.35f, 0.95f)) * 180.f / static_cast<float>(CV_PI),
                     -14.f, 65.f);
    const float arcStartX = cx - ringSign * rOut * std::cos(startAngleDeg * static_cast<float>(CV_PI) / 180.f);
    const float blendXOffset = rawOuter.empty() ? 0.f : (rawOuter.back().x - arcStartX);

    for (float deg = startAngleDeg; deg <= 82.f; deg += 4.f) {
        const float rad = deg * static_cast<float>(CV_PI) / 180.f;
        const float decay = std::exp(-std::max(0.f, deg - startAngleDeg) / 24.f);
        cv::Point2f pOut(cx - ringSign * rOut * std::cos(rad) + blendXOffset * decay,
                         cy - rOut * std::sin(rad));
        if (upperOuter.valid && deg >= 0.f) {
            cv::Point2f bestMatch;
            float bestDistSq = (0.75f * halfWidth) * (0.75f * halfWidth);
            bool found = false;
            for (const auto& up : upperOuter.birdArc) {
                const auto d = up - pOut;
                const float d2 = d.dot(d);
                if (d2 < bestDistSq) { bestDistSq = d2; bestMatch = up; found = true; }
            }
            if (found) pOut = pOut * 0.35f + bestMatch * 0.65f;
        }
        if (rawOuter.empty() || cv::norm(pOut - rawOuter.back()) >= 3.f) {
            rawOuter.push_back(pOut);
        }
    }

    guide.outerEdge = bird::resamplePoints(bird::smoothPoints(rawOuter, 2), spacing);
    if (guide.outerEdge.size() < 8) return {};

    // 4) 构造保证不穿圆岛的安全中线：
    //    - 直段（y > cy）由外侧边线向内平移 halfWidth（与圆岛中心水平距 >= rIn + halfWidth）；
    //    - 弧段（y <= cy）直接由外环弧向内法向平移 halfWidth，并与同心圆中线 (cx, cy, rMid) 保护夹紧，
    //      确保中线每一帧都稳居圆岛外侧半个车宽处的白色通道正中央！
    rawCenter = bird::offsetToCenter(guide.outerEdge, halfWidth, leftRing ? -1 : +1);
    for (auto& cp : rawCenter) {
        const cv::Point2f rel = cp - island.center;
        const float dist = static_cast<float>(cv::norm(rel));
        if (dist > 1e-3f && dist < rMid - 8.f) {
            cp = island.center + rel * ((rMid - 4.f) / dist);
        }
    }
    guide.center = bird::resamplePoints(bird::smoothPoints(rawCenter, 2), spacing);
    if (guide.center.size() < 8) return {};

    // 铁律校验：中线绝不可切穿暗色圆岛或大面积离开白路！
    if (!isPathCollisionFree(road, guide.center, island, halfWidth)) return {};

    // 判断是否已到达入环转弯时机（修复 Smoking Gun #3：绝不在远端开口尚在 80 cm 外时提前切 IN！）：
    //   1) 若圆岛下方仍有首缺口白路，必须等圆岛底缘进入 (lookahead + 15 px) 内；
    //   2) 无论 hasWhiteBelow 是否被边缘裁切，圆心必须已经逼近至 (lookahead + 0.88*rIn + 16 px) 以内，
    //      确保此时转入恰好切入远端环岛通道而非提前切向圆岛或蓝区！
    const float distBottomPx = vehicle.y - island.bottomPt.y;
    const float distCenterPx = vehicle.y - island.center.y;
    const float turnWindowPx = lookaheadPx + 0.88f * rIn + 16.f;
    guide.farTurnDistM = std::max(0.f, (distCenterPx - 0.55f * rIn) * config::kMetersPerPixel);
    guide.readyToTurn = (distCenterPx <= turnWindowPx) &&
                        (!island.hasWhiteBelow || distBottomPx <= (lookaheadPx + 15.f));
    guide.valid = true;
    return guide;
}

// 环内巡航（RUNNING）专用圆岛同心双边重建（修复 Smoking Gun #4：单边裁切或误踩近口时仍可见圆岛+顶弧，绝不掉进 RING_LOST！）：
// 从车辆当前相对圆心的方位角出发，沿环绕方向（左环逆时针、右环顺时针）生成成对内弧 (rIn)、外弧 (rIn + roadW)
// 与同心中线 (rIn + halfWidth)，按就近一致性融合实测顶部外弧与内弧，并执行严格零碰撞检验。
inline RingRoute buildIslandRunningDualEdge(const cv::Mat& road,
                                            const RingIslandInfo& island,
                                            const RingUpperOuterInfo& upperOuter,
                                            const std::vector<cv::Point2f>& realInner,
                                            const std::vector<cv::Point2f>& realOuter,
                                            const cv::Point2f& vehicle,
                                            bool leftRing, float halfWidth) {
    RingRoute route;
    route.side = leftRing ? -1 : +1;
    route.phase = leftRing ? bird::RingState::LeftRunning : bird::RingState::RightRunning;
    if (!island.valid || island.radius < 45.f || island.radius > 340.f) {
        route.rejectReason = "island_invalid";
        return route;
    }
    const float rIn = island.radius;
    const float roadW = 2.f * halfWidth;
    const float rOut = rIn + roadW;
    const cv::Point2f relVeh = vehicle - island.center;
    const float dVeh = static_cast<float>(cv::norm(relVeh));
    // 车辆必须在圆岛外侧合理环形带内（防远方误拟合暗块；靠近内岛时仍生成居中安全环线拉回车体）
    if (dVeh < rIn - 0.15f * halfWidth || dVeh > rOut + 2.8f * halfWidth) {
        route.rejectReason = "island_dist_out_of_band";
        return route;
    }
    // 鸟瞰系 (x右, y下)：
    //   右环（顺时针绕岛，向右拐）：在圆岛左侧 (rel=(-R,0), phi=pi) 向车前 (-y) 走，phi 增大 (pi -> 3pi/2 -> 2pi)！
    //   左环（逆时针绕岛，向左拐）：在圆岛右侧 (rel=(+R,0), phi=0) 向车前 (-y) 走，phi 减小 (0 -> -pi/2 -> -pi)！
    const float basePhi = std::atan2(relVeh.y, relVeh.x);
    const float dirSign = leftRing ? -1.f : +1.f;
    // 验证前进切向 (-dirSign*sin(phi), +dirSign*cos(phi)) 在起点处确实朝车前 (-y)
    const float startFwdY = dirSign * std::cos(basePhi);
    if (startFwdY > 0.45f) {
        route.rejectReason = "island_wrong_side_tangent";
        return route;
    }
    const float dPhi = 7.f / std::max(80.f, rIn + halfWidth); // 约 7 px 弧长步进
    std::vector<cv::Point2f> innerPts, outerPts;
    innerPts.reserve(64);
    outerPts.reserve(64);
    // 扫过圆岛腰部及上方绕环主弧（覆盖大小环岛 0.49 m ~ 0.75 m，约 115° 弧段）
    for (int k = 1; k <= 62; ++k) {
        const float phi = basePhi + dirSign * (static_cast<float>(k) * dPhi);
        const float c = std::cos(phi), s = std::sin(phi);
        cv::Point2f pIn(island.center.x + rIn * c, island.center.y + rIn * s);
        cv::Point2f pOut(island.center.x + rOut * c, island.center.y + rOut * s);
        const cv::Point2f mid = (pIn + pOut) * 0.5f;
        // 一旦弧线在鸟瞰画布外太远或转回身后就停止
        if (mid.y > vehicle.y + 15.f && k > 4) break;
        if (mid.y < -240.f || mid.x < -240.f || mid.x > static_cast<float>(bird::kWidth) + 240.f) break;
        // 轻度融合实测顶部外弧/外边线与内边线（绝不跨过圆岛）
        if (upperOuter.valid) {
            float bestD2 = (0.60f * halfWidth) * (0.60f * halfWidth);
            cv::Point2f match;
            bool hit = false;
            for (const auto& up : upperOuter.birdArc) {
                const auto d = up - pOut;
                const float d2 = d.dot(d);
                if (d2 < bestD2) { bestD2 = d2; match = up; hit = true; }
            }
            if (hit) pOut = pOut * 0.45f + match * 0.55f;
        } else if (realOuter.size() >= 8) {
            float bestD2 = (0.50f * halfWidth) * (0.50f * halfWidth);
            cv::Point2f match;
            bool hit = false;
            for (const auto& op : realOuter) {
                const auto d = op - pOut;
                const float d2 = d.dot(d);
                if (d2 < bestD2) { bestD2 = d2; match = op; hit = true; }
            }
            if (hit) pOut = pOut * 0.55f + match * 0.45f;
        }
        if (realInner.size() >= 8) {
            float bestD2 = (0.45f * halfWidth) * (0.45f * halfWidth);
            cv::Point2f match;
            bool hit = false;
            for (const auto& ip : realInner) {
                const auto d = ip - pIn;
                const float d2 = d.dot(d);
                if (d2 < bestD2 && cv::norm(ip - island.center) >= rIn - 14.f) {
                    bestD2 = d2; match = ip; hit = true;
                }
            }
            if (hit) pIn = pIn * 0.55f + match * 0.45f;
        }
        innerPts.push_back(pIn);
        outerPts.push_back(pOut);
    }
    const auto& rawL = leftRing ? innerPts : outerPts;
    const auto& rawR = leftRing ? outerPts : innerPts;
    if (!validateAndPairDualEdge(rawL, rawR, road, island, halfWidth,
                                 route.left, route.right, route.center, route.rejectReason)) {
        return route;
    }
    route.measured = true;
    route.source = leftRing ? "LEFT_RING_ISLAND_ARC" : "RIGHT_RING_ISLAND_ARC";
    return route;
}

// ============================================================================
// 借鉴 p-xiexin/icar-pd（全国一等奖方案）的核心技术：
// 1. 逐行白块连通分裂检测（spurroad 岔路顶点）：拓扑级精准定位环岛上分叉角点与十字远端岔路口；
// 2. 外边线到上分叉角点（_corner）的两段外凸弧拉线，解决“环岛进入时转不过去”；
// 3. 直入十字 + 斜入十字 + 路口内部（CROSS_IN）全阶段四拐点/远端重搜双边贝塞尔补线。
// ============================================================================

struct SpurroadVertex {
    cv::Point imgLeftSide;   // 左侧分支右边界（分叉楔形左尖角，原图坐标）
    cv::Point imgRightSide;  // 右侧分支左边界（分叉楔形右尖角，原图坐标）
    cv::Point imgMid;        // 分叉楔形中心顶点（原图坐标）
    cv::Point2f birdPt;      // 鸟瞰坐标
};

// 借鉴 icar-pd track_recognition.cpp：自底向上逐行扫白色连通块，
// 凡上一行单一白块在当前行分裂为两个以上连通白块（中间夹暗色楔形尖角），即记录岔路顶点 spurroad。
inline std::vector<SpurroadVertex> detectSpurroadVertices(const cv::Mat& road, int seedY) {
    std::vector<SpurroadVertex> vertices;
    if (road.empty() || road.type() != CV_8UC1) return vertices;
    const int W = road.cols, H = road.rows;
    const int startY = (seedY > 40 && seedY < H - 4) ? seedY : (H - 8);
    const int topY = 24;

    struct Run { int l, r; };
    auto scanRuns = [&](int y) {
        std::vector<Run> runs;
        const uchar* ptr = road.ptr<uchar>(y);
        for (int x = 0; x < W;) {
            if (!ptr[x]) { ++x; continue; }
            const int l = x;
            while (x < W && ptr[x]) ++x;
            const int r = x - 1;
            if (r - l + 1 >= 14) runs.push_back({l, r});
        }
        return runs;
    };

    // 初始化首行最宽白块。
    int prevL = -1, prevR = -1;
    for (int y = startY; y >= H / 2; y -= 2) {
        const auto runs = scanRuns(y);
        for (const auto& run : runs) {
            if (run.r - run.l > prevR - prevL) { prevL = run.l; prevR = run.r; }
        }
        if (prevR - prevL >= W / 6) break;
    }
    if (prevL < 0) return vertices;

    bool inSplit = false;
    for (int y = startY - 2; y >= topY; y -= 2) {
        const auto runs = scanRuns(y);
        std::vector<Run> connected;
        for (const auto& run : runs) {
            if (std::min(run.r, prevR) - std::max(run.l, prevL) >= 0) {
                connected.push_back(run);
            }
        }
        if (connected.empty()) break;

        if (connected.size() == 1) {
            prevL = connected[0].l;
            prevR = connected[0].r;
            inSplit = false;
        } else {
            // 白块分裂！检查相邻两块之间的暗色间隙（楔形宽度 >= 8 px，且向上延续为暗区）。
            if (!inSplit) {
                for (std::size_t k = 0; k + 1 < connected.size(); ++k) {
                    const int gapL = connected[k].r;
                    const int gapR = connected[k + 1].l;
                    if (gapR - gapL < 6) continue;
                    const int midX = (gapL + gapR) / 2;
                    // 验证上方确实是暗色楔形实体（非单行噪点）。
                    int darkUp = 0;
                    for (int dy = 2; dy <= 10 && y - dy >= 0; dy += 2) {
                        if (!road.at<uchar>(y - dy, midX)) ++darkUp;
                    }
                    if (darkUp < 3) continue;
                    const float bx = UndistInverseMapW[y][midX];
                    const float by = UndistInverseMapH[y][midX];
                    if (std::isfinite(bx) && std::isfinite(by) &&
                        bx >= -60.f && bx <= 700.f && by >= 10.f && by <= 520.f) {
                        vertices.push_back({{gapL, y}, {gapR, y}, {midX, y}, {bx, by}});
                    }
                }
                inSplit = true;
            }
            // 维持最宽包络继续向上扫，以捕捉更高处可能存在的第二个分叉（如圆岛上方顶部外角）。
            prevL = connected.front().l;
            prevR = connected.back().r;
        }
    }
    return vertices;
}

// 借鉴 icar-pd ring_recognize.cpp (lines 586-593)：
// 利用识别到的上分叉尖角 cornerBird（来自 spurroad 或 upperOuter.farCorner），
// 从外侧近端边线构造一条带外凸控制点的平滑贝塞尔拉线直接连向分叉尖角，强力牵引车头入环，
// 同时执行零穿岛校验，解决“环岛进入时有时转不过去”（图B）的问题。
struct SpurroadEntryBridge {
    bool valid = false;
    cv::Point2f corner{0.f, 0.f};
    std::vector<cv::Point2f> edge;
    std::vector<cv::Point2f> innerEdge;
    std::vector<cv::Point2f> center;
};

inline SpurroadEntryBridge buildIcarSpurroadEntryBridge(
    const cv::Mat& road,
    const std::vector<cv::Point2f>& outer,
    const std::vector<cv::Point2f>& inner,
    const std::vector<SpurroadVertex>& spurroads,
    const RingUpperOuterInfo& upperOuter,
    const RingIslandInfo& island,
    const cv::Point2f& vehicle,
    bool leftRing, float halfWidth,
    const cv::Point2f* prevCorner = nullptr,
    bool allowCoastFallback = false,
    float bezierHandleRatio = 0.34f) {
    SpurroadEntryBridge out;
    if (outer.size() < 4) return out;
    const float toward = leftRing ? -1.f : +1.f; // 指向环岛方向
    const float roadW = 2.f * halfWidth;

    // 1) 优先从 spurroad 岔路顶点与 upperOuter.birdArc 中挑选最佳上分叉入环目标角点。
    cv::Point2f targetCorner(0.f, 0.f);
    bool hasTarget = false;
    float bestScore = -1e9f;

    auto considerCorner = [&](const cv::Point2f& cand, float bonus) {
        const float ahead = outer.front().y - cand.y;
        const float latShift = toward * (cand.x - outer.front().x);
        // 必须位于车前方合理距离，且向环岛侧偏移足够量（排除直道上方杂点）。
        if (ahead < 45.f || ahead > 5.0f * halfWidth) return;
        if (latShift < 0.32f * roadW || latShift > 2.4f * roadW) return;
        // 若已知圆岛，目标上分叉角点必须在圆岛切点/中心上方或外侧（严禁选圆岛底沿作为入环目标！）。
        if (island.valid && cand.y > island.center.y + 0.25f * island.radius) return;
        float score = bonus - std::abs(latShift - 0.90f * roadW) * 0.55f -
                      std::abs(ahead - 2.0f * halfWidth) * 0.25f;
        // 时序连续性奖励：优先锁定靠近上一帧有效分叉角点的候选，抑制多角点间来回跳变。
        if (prevCorner != nullptr) {
            const float jump = static_cast<float>(cv::norm(cand - *prevCorner));
            if (jump < 90.f) score += (90.f - jump) * 0.25f;
        }
        if (score > bestScore) {
            bestScore = score;
            targetCorner = cand;
            hasTarget = true;
        }
    };

    for (const auto& sv : spurroads) {
        // 环岛入环上分叉点：右环岛取楔形左尖角/中心，左环岛取楔形右尖角/中心。
        const cv::Point imgPt = leftRing ? sv.imgRightSide : sv.imgLeftSide;
        const float bx = UndistInverseMapW[imgPt.y][imgPt.x];
        const float by = UndistInverseMapH[imgPt.y][imgPt.x];
        if (std::isfinite(bx) && std::isfinite(by)) considerCorner({bx, by}, 35.f);
        considerCorner(sv.birdPt, 22.f);
    }
    if (upperOuter.valid) {
        // 扫描整条顶部外环弧（兼容扫描起点落在外侧直墙上的情形），精准捕捉进入环道顶部的拐点。
        considerCorner(upperOuter.farCorner, 28.f);
        for (std::size_t i = 0; i < upperOuter.birdArc.size(); i += 2) {
            considerCorner(upperOuter.birdArc[i], 18.f);
        }
    }
    // 借鉴 icar-pd 帧间稳定性：1~3 帧反光/抖动丢角时，沿车体前行方向短时外推上一帧分叉角，杜绝补线闪烁。
    if (!hasTarget && allowCoastFallback && prevCorner != nullptr) {
        const cv::Point2f predicted(prevCorner->x, prevCorner->y + 8.f);
        considerCorner(predicted, 0.f);
    }
    if (!hasTarget) return out;

    // 帧间 EMA 低通平滑：当相邻两帧分叉角点接近时平滑过渡，彻底消除 120° 远端像素抖动。
    if (prevCorner != nullptr && cv::norm(targetCorner - *prevCorner) < 110.f) {
        targetCorner = (*prevCorner) * 0.55f + targetCorner * 0.45f;
    }

    // 2) 构造 C² 平滑单段三次贝塞尔外边拉线（消除拼接折角与 offsetToCenter 燕尾尖点）：
    //    借鉴 icar-pd ring_recognize.cpp:577-585 的 rowRate 递进收紧机制：
    //    随着上分叉角点靠近车头，起拉点 p0 柔和向环内微移，保持入环后段转弯连贯有力。
    cv::Point2f p0 = outer.front();
    cv::Point2f p3 = targetCorner;
    cv::Point2f tEnd(toward, 0.f);
    std::size_t upperContinueIdx = upperOuter.birdArc.size();

    if (upperOuter.valid && upperOuter.birdArc.size() >= 6) {
        std::size_t nearIdx = 0;
        float bestD2 = 1e18f;
        for (std::size_t i = 0; i < upperOuter.birdArc.size(); ++i) {
            const auto d = upperOuter.birdArc[i] - targetCorner;
            const float d2 = d.dot(d);
            if (d2 < bestD2) { bestD2 = d2; nearIdx = i; }
        }
        // 沿顶部外环弧再向前推进约 45~70 px 作为贝塞尔切线着陆点，保证平滑切入顶弧。
        std::size_t landIdx = std::min(upperOuter.birdArc.size() - 1, nearIdx + 10);
        if (landIdx >= 3) {
            p3 = upperOuter.birdArc[landIdx];
            const std::size_t prevIdx = landIdx >= 4 ? landIdx - 4 : 0;
            const std::size_t nextIdx = std::min(upperOuter.birdArc.size() - 1, landIdx + 4);
            const cv::Point2f td = upperOuter.birdArc[nextIdx] - upperOuter.birdArc[prevIdx];
            const float tlen = static_cast<float>(cv::norm(td));
            if (tlen > 1e-3f && toward * td.x > 0.f) tEnd = td / tlen;
            upperContinueIdx = landIdx + 1;
        }
    }

    // 借鉴 icar-pd rowRate：分叉角滚近到 y > 260 px 时，p0 按进度向环内微移最多 18% 横向跨度。
    const float approachProgress = std::clamp((targetCorner.y - 260.f) / 180.f, 0.f, 1.f);
    if (approachProgress > 0.f) {
        p0.x += toward * (0.18f * approachProgress * std::abs(targetCorner.x - p0.x));
    }

    const cv::Point2f chord = p3 - p0;
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (chordLen < 40.f) return out;
    const cv::Point2f chordUnit = chord / chordLen;

    // 起点切向融合真实外边线近端切向与入环弦向，平滑带起弯度而不在底端硬折。
    cv::Point2f outerDir(0.f, -1.f);
    if (outer.size() >= 6) {
        const cv::Point2f od = outer[5] - outer.front();
        const float olen = static_cast<float>(cv::norm(od));
        if (olen > 1e-3f && od.y < -0.25f * olen) outerDir = od / olen;
    }
    cv::Point2f tStart = outerDir * 0.40f + chordUnit * 0.60f;
    const float tsLen = static_cast<float>(cv::norm(tStart));
    tStart = tsLen > 1e-3f ? (tStart / tsLen) : chordUnit;

    const float hr = std::clamp(bezierHandleRatio, 0.18f, 0.48f);
    const cv::Point2f p1 = p0 + tStart * (std::min(0.48f, hr * 1.10f) * chordLen);
    const cv::Point2f p2 = p3 - tEnd * (hr * chordLen);

    std::vector<cv::Point2f> rawEdge;
    rawEdge.reserve(48);
    constexpr int steps = 32;
    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const float u = 1.f - t;
        rawEdge.push_back(p0 * (u * u * u) +
                          p1 * (3.f * u * u * t) +
                          p2 * (3.f * u * t * t) +
                          p3 * (t * t * t));
    }
    // 切线着陆点之后无缝续接剩余顶部外环弧（此时切向连续，不再产生折角！）。
    if (upperOuter.valid && upperContinueIdx < upperOuter.birdArc.size()) {
        for (std::size_t i = upperContinueIdx; i < upperOuter.birdArc.size(); ++i) {
            if (cv::norm(upperOuter.birdArc[i] - rawEdge.back()) >= 3.f) {
                rawEdge.push_back(upperOuter.birdArc[i]);
            }
        }
    }
    // 在内推中线前先做足够平滑并重采样，彻底杜绝 offsetToCenter 产生法向跳变尖点。
    auto edge = bird::resamplePoints(bird::smoothPoints(rawEdge, 3), config::kSampleSpacing);
    auto center = bird::offsetToCenter(edge, halfWidth, leftRing ? -1 : +1);
    if (center.size() < 8) return out;

    // 若实测内环弧可见，仅与圆岛切点以上真正向环内弯曲的上半弧柔和融合（0.65 补线 + 0.35 实测内弧），
    // 绝不融合切点下方反向鼓出的 C 形下腹，且不引入突跳台阶。
    if (inner.size() >= 8) {
        const float tolSq = (0.70f * halfWidth) * (0.70f * halfWidth);
        const float maxFuseY = island.valid ? (island.tangentPt.y - 10.f) : 1e9f;
        for (std::size_t i = 0; i < center.size(); ++i) {
            if (center[i].y > maxFuseY) continue;
            const cv::Point2f expIn = 2.f * center[i] - edge[i];
            cv::Point2f match;
            float bestD2 = tolSq;
            bool matched = false;
            for (const auto& ip : inner) {
                if (ip.y > maxFuseY) continue;
                const auto d = ip - expIn;
                const float d2 = d.dot(d);
                if (d2 < bestD2) { bestD2 = d2; match = ip; matched = true; }
            }
            if (matched) {
                const cv::Point2f midPt = (edge[i] + match) * 0.5f;
                center[i] = center[i] * 0.65f + midPt * 0.35f;
            }
        }
    }

    // 若已知圆岛，保护中线距圆心不小于 rIn + 0.65*halfWidth，再平滑重采样确保 C² 连续。
    if (island.valid) {
        const float safeR = island.radius + 0.65f * halfWidth;
        for (auto& cp : center) {
            const cv::Point2f rel = cp - island.center;
            const float dist = static_cast<float>(cv::norm(rel));
            if (dist > 1e-3f && dist < safeR) {
                cp = island.center + rel * (safeR / dist);
            }
        }
    }
    center = bird::resamplePoints(bird::smoothPoints(center, 3), config::kSampleSpacing);
    if (center.size() < 8) return out;

    // 铁律：绝对不穿黑/蓝圆岛！
    if (!isPathCollisionFree(road, center, island, halfWidth)) return out;
    // 确保对当前车头确实给出朝向环岛内部的弯度，而不是拉直。
    cv::Point2f testPreview;
    if (!bird::findPreviewPoint(center, vehicle, testPreview, halfWidth)) return out;

    // 同步生成配对的内侧边界（双边补线），使 IN 阶段左右边界与中心线完全成对。
    auto innerPair = bird::offsetToCenter(edge, 2.f * halfWidth, leftRing ? -1 : +1);
    if (island.valid) {
        const float safeInR = island.radius + 4.f;
        for (auto& ip : innerPair) {
            const cv::Point2f rel = ip - island.center;
            const float dist = static_cast<float>(cv::norm(rel));
            if (dist > 1e-3f && dist < safeInR) {
                ip = island.center + rel * (safeInR / dist);
            }
        }
    }
    out.valid = true;
    out.corner = targetCorner;
    out.edge = std::move(edge);
    out.innerEdge = bird::resamplePoints(bird::smoothPoints(innerPair, 2), config::kSampleSpacing);
    out.center = std::move(center);
    return out;
}

// ============================================================================
// 借鉴 icar-pd cross_recognition.cpp：直入十字 + 斜入十字 + 路口内部全阶段双边补线
// ============================================================================
struct CrossBridgeResult {
    bool valid = false;
    bool oblique = false;
    cv::Point2f lowerL{0.f, 0.f}, lowerR{0.f, 0.f};
    cv::Point2f upperL{0.f, 0.f}, upperR{0.f, 0.f};
    std::vector<cv::Point2f> fillL;
    std::vector<cv::Point2f> fillR;
};

// 检测斜入十字（单侧外张直角 + 对侧短/丢失或前方白带明显展宽 > 1.65*W，且对侧绝非长直边以区别于环岛）。
inline bool detectObliqueCross(const cv::Mat& road,
                               const std::vector<cv::Point2f>& left,
                               const std::vector<cv::Point2f>& right,
                               cv::Point2f& foundCorner, bool& isLeftCorner,
                               float halfWidth) {
    if (road.empty()) return false;
    float aL = 0.f, aR = 0.f;
    cv::Point2f cL(0.f, 0.f), cR(0.f, 0.f);
    bool hasL = bird::findCorner(left, cL, aL, 4, 55.f, 125.f, -1);
    bool hasR = bird::findCorner(right, cR, aR, 4, 55.f, 125.f, +1);
    // 兼顾真实 PVC 赛道圆角十字口（如 H 方案上下两处十字）：单侧圆角外张 >= 36° 且前方出现宽幅双侧开放白带。
    if (!hasL) hasL = bird::findCorner(left, cL, aL, 8, 36.f, 125.f, -1);
    if (!hasR) hasR = bird::findCorner(right, cR, aR, 8, 36.f, 125.f, +1);
    if (hasL == hasR) return false;

    const bool leftSide = hasL;
    const auto& corner = leftSide ? cL : cR;
    const auto& otherEdge = leftSide ? right : left;
    // 对侧是长直道时属于环岛候选，绝不抢判为斜入十字！
    if (otherEdge.size() >= 35) {
        const std::size_t tip = std::min(otherEdge.size() - 1, std::size_t(45));
        const cv::Point2f chord = otherEdge[tip] - otherEdge.front();
        const float len = static_cast<float>(cv::norm(chord));
        if (len >= 130.f) {
            const cv::Point2f u = chord / len;
            float maxDev = 0.f;
            for (std::size_t i = 1; i < tip; ++i) {
                const auto r = otherEdge[i] - otherEdge.front();
                maxDev = std::max(maxDev, std::abs(r.x * u.y - r.y * u.x));
            }
            if (maxDev <= 14.f) return false;
        }
    }
    // 校验角点高度附近存在大宽幅横向十字白带（双侧开放，宽度 > 1.65 * roadWidth 或触及画面边界）。
    const cv::Point cImg = bird::transformBirdPointToImage(corner);
    if (cImg.x < 0 || cImg.y < 30 || cImg.y >= road.rows - 10) return false;
    int wideRows = 0;
    const int probeStart = std::max(24, cImg.y - 36);
    const int probeEnd = std::max(24, cImg.y - 4);
    for (int y = probeEnd; y >= probeStart; y -= 4) {
        const uchar* ptr = road.ptr<uchar>(y);
        int run = 0, maxRun = 0;
        bool touchL = ptr[6] != 0, touchR = ptr[road.cols - 7] != 0;
        for (int x = 0; x < road.cols; ++x) {
            if (ptr[x]) { if (++run > maxRun) maxRun = run; }
            else run = 0;
        }
        if (maxRun >= road.cols * 72 / 100 || (touchL && touchR && maxRun >= road.cols * 55 / 100)) {
            ++wideRows;
        }
    }
    if (wideRows < 3) return false;
    (void)halfWidth;
    foundCorner = corner;
    isLeftCorner = leftSide;
    return true;
}

// 进十字前的直角：用双边来路确定朝向，前方蓝底封闭且仅一侧有横向白路才建弧。
struct CornerGuide {
    int side = 0;
    std::vector<cv::Point2f> center;
};

// 出环后的反向弯必须由两条实测边共同确认。先按各自法线推中线，再按弧长配对。
inline CornerGuide pairedExitBend(const cv::Mat& road, const std::vector<cv::Point2f>& left,
                                  const std::vector<cv::Point2f>& right, float halfWidth, int side) {
    if (left.size() < 18 || right.size() < 18 || road.empty()) return {};
    const auto l = bird::resamplePoints(bird::offsetToCenter(left, halfWidth, +1), config::kSampleSpacing);
    const auto r = bird::resamplePoints(bird::offsetToCenter(right, halfWidth, -1), config::kSampleSpacing);
    std::vector<cv::Point2f> mid;
    for (std::size_t i = 0; i < std::min(l.size(), r.size()); ++i) {
        if (cv::norm(l[i] - r[i]) > 0.42f * halfWidth) break;
        const auto p = (l[i] + r[i]) * 0.5f;
        if (!mid.empty() && p.y > mid.back().y + 1.f) break;
        mid.push_back(p);
    }
    if (mid.size() < 25) return {};
    const auto early = mid[6] - mid[0];
    const auto late = mid[24] - mid[18];
    if (early.y > -15.f || late.y > -10.f ||
        side * std::atan2(early.cross(late), early.dot(late)) < 0.20 ||
        !isPathCollisionFree(road, mid, {}, halfWidth)) return {};
    return {side, bird::smoothPoints(mid, 2)};
}

// 反向弯的内边被画幅截断时，要求外边的两段切向连续同向转动。
inline CornerGuide clippedExitBend(const cv::Mat& road, const std::vector<cv::Point2f>& edge,
                                   float halfWidth, int side) {
    if (edge.size() < 43 || road.empty()) return {};
    for (int i : {0, 16}) {
        const auto a = edge[i + 8] - edge[i];
        const auto b = edge[i + 24] - edge[i + 16];
        const double angle = side * std::atan2(a.cross(b), a.dot(b));
        if (a.y > -12.f || b.y > -8.f || angle < 0.09 || angle > 0.65) return {};
    }
    auto center = bird::offsetToCenter(edge, halfWidth, side);
    if (!isPathCollisionFree(road, center, {}, halfWidth)) return {};
    return {side, bird::resamplePoints(bird::smoothPoints(center, 3), config::kSampleSpacing)};
}

inline CornerGuide detectApproachCorner(const cv::Mat& road, const cv::Mat& blue,
                                       const std::vector<cv::Point2f>& left,
                                       const std::vector<cv::Point2f>& right,
                                       const cv::Point2f& vehicle, float halfWidth) {
    if (road.empty() || blue.empty() || left.size() < 10 || right.size() < 10) return {};
    const auto start = (left.front() + right.front()) * 0.5f;
    const auto chord = (left[8] + right[8]) * 0.5f - start;
    if (chord.y > -24.f) return {};
    const auto forward = chord * (1.f / static_cast<float>(cv::norm(chord)));
    const cv::Point2f rightward(-forward.y, forward.x);
    for (int i : {0, 8}) {
        if (std::abs((right[i] - left[i]).dot(rightward) - 2.f * halfWidth) > 0.42f * halfWidth)
            return {};
    }
    auto seen = [&](const cv::Mat& mask, float ahead, float lateral) {
        const auto p = bird::transformBirdPointToImage(start + forward * ahead + rightward * lateral);
        return p.x >= 1 && p.y >= 1 && p.x + 1 < mask.cols && p.y + 1 < mask.rows &&
               cv::countNonZero(mask(cv::Rect(p.x - 1, p.y - 1, 3, 3))) >= 5;
    };
    // 在来路的延长线上实测横向出口的远边。仅缺白色或超出视场不能认作封闭。
    float wall = 0.f;
    for (float d = halfWidth; d <= 4.2f * halfWidth; d += config::kSampleSpacing) {
        if (seen(blue, d, 0.f) && seen(blue, d + 12.f, 0.f) &&
            seen(road, d - 12.f, 0.f)) {
            wall = d;
            break;
        }
    }
    const float depth = wall - halfWidth;
    if (depth < 1.2f * halfWidth || depth > 3.1f * halfWidth) return {};
    const auto open = [&](int side) {
        for (float offset : {1.20f, 1.50f}) {
            const float x = side * offset * halfWidth;
            if (!seen(road, depth, x) || !seen(road, depth + 0.45f * halfWidth, x) ||
                !seen(blue, wall + 0.25f * halfWidth, x)) return false;
        }
        return true;
    };
    const bool openLeft = open(-1), openRight = open(1);
    if (openLeft == openRight) return {};
    const int side = openLeft ? -1 : 1;
    if (!seen(blue, depth, -side * 1.25f * halfWidth)) return {};
    const float radius = std::min(depth, 1.75f * halfWidth);
    const auto tangent = start + forward * (depth - radius);
    std::vector<cv::Point2f> path{start};
    for (int i = 0; i <= 24; ++i) {
        const float a = static_cast<float>(CV_PI * 0.5 * i / 24);
        path.push_back(tangent + forward * (radius * std::sin(a)) +
                       rightward * (side * radius * (1.f - std::cos(a))));
    }
    auto center = bird::resamplePoints(path, config::kSampleSpacing);
    // 近端允许车身在车道内偏置，沿弧长逐渐回到出口中心，避免转弯前先横向猛纠偏。
    const float bias = std::clamp((vehicle - start).dot(rightward), -0.35f * halfWidth, 0.35f * halfWidth);
    for (std::size_t i = 0; i < center.size(); ++i) {
        const float t = std::min(1.f, i * config::kSampleSpacing / (2.0f * halfWidth));
        center[i] += rightward * (bias * (1.f - t * t * (3.f - 2.f * t)));
    }
    if (!isPathCollisionFree(road, center, {}, halfWidth)) return {};
    return {side, std::move(center)};
}

// 两端按实测切向连接。用纵向距离参数化三次 Hermite 曲线，防止拼接处突然回正。
inline std::vector<cv::Point2f> connectCrossEdge(
    const std::vector<cv::Point2f>& near, const cv::Point2f& start,
    const std::vector<cv::Point2f>& far, float approachSlope) {
    if (far.size() < 2 || start.y - far.front().y < 10.f) return {};
    const auto end = far.front();
    const float ahead = start.y - end.y;
    const auto slope = [](cv::Point2f d, float fallback) {
        return d.y < -8.f ? std::clamp(d.x / d.y, -1.f, 1.f) : fallback;
    };
    const float inSlope = near.size() < 4 ? approachSlope :
        slope(start - near[near.size() > 9 ? near.size() - 10 : 0], approachSlope);
    const float outSlope = slope(far[std::min<std::size_t>(9, far.size() - 1)] - end,
                                 (start.x - end.x) / ahead);
    auto joined = near;
    if (joined.empty()) joined.push_back(start);
    const int steps = std::max(4, static_cast<int>(std::ceil(ahead / config::kSampleSpacing)));
    for (int i = 1; i <= steps; ++i) {
        const float t = static_cast<float>(i) / steps;
        const float u = 1.f - t;
        const float x = start.x + (end.x - start.x) * t * t * (3.f - 2.f * t)
                        + ahead * t * u * (t * outSlope - u * inSlope);
        joined.emplace_back(x, start.y - ahead * t);
    }
    for (std::size_t i = 1; i < far.size(); ++i) {
        if (far[i].y <= joined.back().y + 1.f) joined.push_back(far[i]);
    }
    return bird::resamplePoints(bird::smoothPoints(joined, 2), config::kSampleSpacing);
}

// 借鉴 icar-pd：在十字路口前/中（直入、斜入、CROSS_IN 无下拐点时均生效），
// 跨越横向宽白带搜寻远端真实出路（两侧各有 3x3 蓝底验证且宽度接近 2*halfWidth），
// 用平滑贝塞尔曲线把近端左右边线接到远端真实左右边线上，杜绝路口内丢线或斜着撞角！
template <typename FollowFn>
inline CrossBridgeResult bridgeCrossroadIcar(const cv::Mat& road, const cv::Mat& blue, int seedY,
                                             const std::vector<cv::Point2f>& left,
                                             const std::vector<cv::Point2f>& right,
                                             bool hasLowerL, const cv::Point2f& lowerLeft,
                                             bool hasLowerR, const cv::Point2f& lowerRight,
                                             const cv::Point2f& vehicle,
                                             float halfWidth, FollowFn followEdge,
                                             const cv::Point2f* prevUpperL = nullptr,
                                             const cv::Point2f* prevUpperR = nullptr) {
    CrossBridgeResult res;
    if (road.empty() || blue.empty()) return res;
    const int rows = road.rows, cols = road.cols;
    const float roadW = 2.f * halfWidth;

    // 确定近端左右锚点：有下拐点则截断到下拐点；无下拐点（斜入十字对侧或 CROSS_IN 下拐点出画）时，
    // 仅保留沿车道向前推进的近端段（剔除横向拐入十字支路的水平段），避免把来路方向拽歪。
    auto keepForwardPrefix = [](const std::vector<cv::Point2f>& edge) {
        std::vector<cv::Point2f> out;
        if (edge.size() < 4) return out;
        out.push_back(edge.front());
        const std::size_t limit = std::min<std::size_t>(edge.size(), 12);
        for (std::size_t i = 1; i < limit; ++i) {
            const float dy = edge[i - 1].y - edge[i].y;
            const float dx = std::abs(edge[i].x - edge[i - 1].x);
            if (dy < 1.5f || dx > 2.0f * dy) break;
            out.push_back(edge[i]);
        }
        if (out.size() < 3) out.clear();
        return out;
    };

    std::vector<cv::Point2f> nearL, nearR;
    bool hasNearL = false, hasNearR = false;
    cv::Point2f anchorL(vehicle.x - halfWidth, vehicle.y - 30.f);
    cv::Point2f anchorR(vehicle.x + halfWidth, vehicle.y - 30.f);
    if (hasLowerL && !left.empty()) {
        const auto at = std::find(left.begin(), left.end(), lowerLeft);
        if (at != left.end()) { nearL.assign(left.begin(), at + 1); anchorL = lowerLeft; hasNearL = true; }
    } else {
        nearL = keepForwardPrefix(left);
        if (!nearL.empty()) { anchorL = nearL.back(); hasNearL = true; }
    }
    if (hasLowerR && !right.empty()) {
        const auto at = std::find(right.begin(), right.end(), lowerRight);
        if (at != right.end()) { nearR.assign(right.begin(), at + 1); anchorR = lowerRight; hasNearR = true; }
    } else {
        nearR = keepForwardPrefix(right);
        if (!nearR.empty()) { anchorR = nearR.back(); hasNearR = true; }
    }
    // 斜入十字单侧有锚点、对侧无锚点时，按标准车宽同步对侧虚拟起锚，确保口门中心与车辆一致。
    if (hasNearL && !hasNearR) anchorR = {anchorL.x + roadW, anchorL.y};
    else if (hasNearR && !hasNearL) anchorL = {anchorR.x - roadW, anchorR.y};
    res.oblique = (hasLowerL != hasLowerR);

    const cv::Point2f mouth = (anchorL + anchorR) * 0.5f;
    // 估计来路航向（斜入十字允许与正前方存在一定夹角，不强制苛刻斜率过滤）。
    cv::Point2f approachDir(0.f, -1.f);
    if (nearL.size() >= 5 && nearR.size() >= 5) {
        const auto d = ((nearL.back() + nearR.back()) - (nearL.front() + nearR.front())) * 0.5f;
        const float len = static_cast<float>(cv::norm(d));
        if (len > 15.f && d.y < -10.f) approachDir = d / len;
    } else if (nearL.size() >= 5) {
        const auto d = nearL.back() - nearL.front();
        const float len = static_cast<float>(cv::norm(d));
        if (len > 15.f && d.y < -10.f) approachDir = d / len;
    } else if (nearR.size() >= 5) {
        const auto d = nearR.back() - nearR.front();
        const float len = static_cast<float>(cv::norm(d));
        if (len > 15.f && d.y < -10.f) approachDir = d / len;
    }
    const float slope = approachDir.x / approachDir.y; // dx / dy

    const auto bluePatch = [&](int cx, int cy) {
        if (cx < 1 || cx >= cols - 1 || cy < 1 || cy >= rows - 1) return false;
        return cv::countNonZero(blue(cv::Rect(cx - 1, cy - 1, 3, 3))) >= 3;
    };
    const auto toBird = [](int x, int y) {
        return cv::Point2f(UndistInverseMapW[y][x], UndistInverseMapH[y][x]);
    };

    const int firstY = std::min(static_cast<int>(rows * 0.72f), (seedY > 40 ? seedY - 18 : rows * 2 / 3));
    float bestScore = 1e9f;
    std::vector<cv::Point2f> bestFarL, bestFarR;

    for (int y = firstY; y >= rows / 7; y -= 3) {
        const uchar* white = road.ptr<uchar>(y);
        for (int x = 0; x < cols;) {
            if (!white[x]) { ++x; continue; }
            const int l = x;
            while (x < cols && white[x]) ++x;
            const int r = x - 1;
            if (l < 8 || r >= cols - 8 || r - l < cols / 12) continue;
            if (!bluePatch(l - 4, y) || !bluePatch(r + 4, y)) continue;
            const auto farL = toBird(l + 1, y);
            const auto farR = toBird(r - 1, y);
            if (!std::isfinite(farL.x) || !std::isfinite(farL.y) ||
                !std::isfinite(farR.x) || !std::isfinite(farR.y)) continue;
            const float farW = farR.x - farL.x;
            const auto mid = (farL + farR) * 0.5f;
            const float gap = mouth.y - mid.y;
            // 远端出路必须位于路口对面（gap 28~400 px），宽度合理，横向偏离允许斜入十字（<= 0.65*roadW）。
            if (gap < 28.f || gap > 400.f ||
                farW < 0.55f * roadW || farW > 1.65f * roadW ||
                farL.y > anchorL.y - 16.f || farR.y > anchorR.y - 16.f) continue;
            const float latErr = std::abs(mid.x - (mouth.x - slope * gap));
            if (latErr > 0.68f * roadW) continue;

            const auto farEdgeL = followEdge(l + 1, y, +1);
            const auto farEdgeR = followEdge(r - 1, y, -1);
            if (farEdgeL.size() < 10 || farEdgeR.size() < 10) continue;
            const auto dL = farEdgeL[9] - farEdgeL.front();
            const auto dR = farEdgeR[9] - farEdgeR.front();
            if (dL.y > -20.f || dR.y > -20.f) continue;
            // 远端左右边线必须大致同向往前延伸（排除侧向支路）。
            if (std::abs(dL.x - dR.x) > 38.f) continue;

            const float score = latErr + std::abs(farW - roadW) * 0.5f + gap * 0.08f;
            if (score < bestScore) {
                bestScore = score;
                bestFarL = farEdgeL;
                bestFarR = farEdgeR;
            }
        }
    }

    if (bestFarL.empty() || bestFarR.empty()) return res;

    // 帧间 EMA 平滑远端上拐点，消除远端 120° 透视量化抖动，令十字橙线稳如磐石。
    if (prevUpperL != nullptr && prevUpperR != nullptr &&
        cv::norm(bestFarL.front() - *prevUpperL) < 90.f &&
        cv::norm(bestFarR.front() - *prevUpperR) < 90.f) {
        const cv::Point2f shiftL = ((*prevUpperL) * 0.50f + bestFarL.front() * 0.50f) - bestFarL.front();
        const cv::Point2f shiftR = ((*prevUpperR) * 0.50f + bestFarR.front() * 0.50f) - bestFarR.front();
        for (auto& pt : bestFarL) pt += shiftL;
        for (auto& pt : bestFarR) pt += shiftR;
    }

    res.lowerL = anchorL;
    res.lowerR = anchorR;
    res.upperL = bestFarL.front();
    res.upperR = bestFarR.front();
    res.fillL = connectCrossEdge(nearL, anchorL, bestFarL, slope);
    res.fillR = connectCrossEdge(nearR, anchorR, bestFarR, slope);
    res.valid = res.fillL.size() >= 10 && res.fillR.size() >= 10;
    return res;
}

} // namespace ring_geo
