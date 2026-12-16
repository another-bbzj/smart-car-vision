#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "track_config.hpp"
#include "global.hpp"

namespace zebra {

struct Config {
    // 斑马线扫描纵向窗口（原图行比例）：上探至 y≈20px（车前 ~1.31 m），
    // 为高速跑图（2.0~2.6 m/s）留出 >1.0 m 提前减速/刹停距离，同时覆盖近端过线全过程。
    double scanTopRatio = 0.04;
    double scanBottomRatio = 0.92;
    int rowStep = 2;
    // 单行有效斑马线特征门限（赛题实物：45cm 路宽内 9 条黑条 + 9 条白条，单条约占路宽 4.5%~6%）。
    int minDarkBars = 5;            // 每行至少 5 条独立黑条（彻底区分只有 4 条细线的数独网格与普通干扰）
    int maxDarkBars = 14;
    double minBarWidthRatio = 0.020; // 单黑条最小宽度 / 当前行白路总宽（兼容远距 1.2m 窄条并过滤 1px 噪点）
    double maxBarWidthRatio = 0.16;  // 单黑条最大宽度 / 当前行白路总宽（过滤大块阴影）
    double minSpanCoverage = 0.50;   // 黑条群横向跨度至少覆盖当前路宽 50%（过滤单侧 AprilTag 局部纹理）
    double minDarkFill = 0.20;       // 黑白条区黑像素占比下限
    double maxDarkFill = 0.78;       // 黑白条区黑像素占比上限
    int minContrast = 34;            // 黑条相对同行白路中位亮度的最小压降（抗运动模糊与远距对比度衰减）
    int maxBlackSat = 85;            // 斑马线黑条饱和度低，过滤黄/红/绿路障与蓝底
    int minMatchingRows = 3;         // 至少连续/集群命中 3 条扫描行（远距 1.2m 斑马线纵高仅 ~10px）
    int confirmationFrames = 2;      // 连续 2 帧确认，杜绝单帧闪烁误报
    float cooldownSec = 3.0f;        // 过线计圈冷却时间（秒），防止一次过线重复计数
    float earlyDecelMaxMm = 1350.f;  // 提前减速预警距离上限（mm）：1.35 m 内见到斑马线即建议提前减速
    // 斑马线沿行驶方向的带宽（mm）。远边不可测时，用“近边 + 该带宽”作为远边回退。
    // 现场用卷尺量一次；不同赛道的斑马线宽度可能不同。
    float bandDepthMm = 300.f;
};

struct Observation {
    bool rawDetected = false;        // 本帧单帧是否检出斑马线
    bool confirmed = false;          // 连续多帧确认（可上报 FinishCandidate）
    bool risingEdge = false;         // 本次新触发一次过线事件（用于计圈/终点停车）
    bool earlyDecel = false;         // 提前减速预警：远距 0.45~1.35 m 检出确认斑马线即置位
    int lapCount = 0;                // 累计确认过线次数
    int matchingRows = 0;            // 命中斑马线特征的扫描行数
    int maxBarsInRow = 0;            // 单行最多检测到的有效黑条数
    cv::Rect roi{};                  // 原图中的斑马线外接框（可视化与掩膜桥接用）
    float forwardDistanceMm = 0.f;   // 近边（框下边）前向距离（mm）
    bool distanceValid = false;
    float farDistanceMm = 0.f;       // 远边（框上边）前向距离（mm）；“车体完全越过”用这个
    bool farDistanceValid = false;
    double confidence = 0.0;         // 0..1 启发式置信度
};

// 检测单帧原图中的斑马线（支持在 HSV 模式下利用 blueMask 严格限定在左右蓝底之间的白路走廊内）。
// 耗时 < 0.25 ms（仅逐行抽样扫描，零形态学开销）。
inline Observation detectFrame(const cv::Mat& bgr,
                               const cv::Mat& hsv,
                               const cv::Mat& blueMask,
                               const cv::Point2f& vehiclePoint,
                               const Config& c = {}) {
    Observation obs;
    if (bgr.empty() || bgr.type() != CV_8UC3) return obs;
    const int rows = bgr.rows, cols = bgr.cols;
    if (rows < 60 || cols < 60) return obs;

    const bool hasHsv = (!hsv.empty() && hsv.size() == bgr.size() && hsv.type() == CV_8UC3);
    const bool hasBlue = (!blueMask.empty() && blueMask.size() == bgr.size() && blueMask.type() == CV_8UC1);

    const int yTop = std::clamp(static_cast<int>(rows * c.scanTopRatio), 4, rows - 8);
    const int yBot = std::clamp(static_cast<int>(rows * c.scanBottomRatio), yTop + 4, rows - 4);
    const int step = std::max(1, c.rowStep);

    struct RowHit { int y; int x0; int x1; int bars; double fill; };
    std::vector<RowHit> hits;
    std::vector<int> vSamples;
    vSamples.reserve(static_cast<std::size_t>(cols / 4 + 4));

    for (int y = yTop; y <= yBot; y += step) {
        const cv::Vec3b* bgrRow = bgr.ptr<cv::Vec3b>(y);
        const cv::Vec3b* hsvRow = hasHsv ? hsv.ptr<cv::Vec3b>(y) : nullptr;
        const uchar* blueRow = hasBlue ? blueMask.ptr<uchar>(y) : nullptr;

        // 1) 找到本行由蓝底夹出的主赛道横向走廊 [roadL, roadR]（若无蓝底则退回整行安全区）。
        //    忽略宽 < 6 px 的孤立蓝反光噪点，防止顶灯照在黑条上产生的零星伪蓝斑把斑马线走廊拦腰截断。
        int roadL = 8, roadR = cols - 9;
        if (hasBlue) {
            constexpr int kMinBlueWallPx = 6;
            int bestL = -1, bestR = -1, bestScore = -1000000;
            int x = 0;
            while (x < cols) {
                if (blueRow[x]) {
                    int bx = x;
                    while (bx < cols && blueRow[bx]) ++bx;
                    if (bx - x >= kMinBlueWallPx) { x = bx; continue; }
                }
                const int segL = x;
                while (x < cols) {
                    if (!blueRow[x]) { ++x; continue; }
                    int bx = x;
                    while (bx < cols && blueRow[bx]) ++bx;
                    if (bx - x >= kMinBlueWallPx) break;
                    x = bx;
                }
                const int segR = x - 1;
                const int segW = segR - segL + 1;
                if (segW < cols / 6) continue;
                const int midDist = std::abs((segL + segR) / 2 - cols / 2);
                const int score = segW - midDist / 2;
                if (score > bestScore) { bestScore = score; bestL = segL; bestR = segR; }
            }
            if (bestL < 0) continue;
            roadL = std::max(2, bestL);
            roadR = std::min(cols - 3, bestR);
        }
        const int roadW = roadR - roadL + 1;
        if (roadW < 55) continue;

        // 2) 估计该行白路亮部参考值（取前 75% 亮度分位，自动免疫阴影与反光）。
        vSamples.clear();
        for (int x = roadL; x <= roadR; x += 3) {
            int val = 0, sat = 0;
            if (hsvRow) { sat = hsvRow[x][1]; val = hsvRow[x][2]; }
            else {
                const int b = bgrRow[x][0], g = bgrRow[x][1], r = bgrRow[x][2];
                val = std::max({b, g, r});
                const int mn = std::min({b, g, r});
                sat = (val > 0) ? ((val - mn) * 255 / val) : 0;
            }
            if (sat <= c.maxBlackSat) vSamples.push_back(val);
        }
        if (vSamples.size() < 16) continue;
        const std::size_t q75 = vSamples.size() * 3 / 4;
        std::nth_element(vSamples.begin(), vSamples.begin() + static_cast<std::ptrdiff_t>(q75), vSamples.end());
        const int whiteRef = vSamples[q75];
        if (whiteRef < 110) continue;
        const int darkThresh = std::max(45, whiteRef - c.minContrast);

        // 3) 先用白路亮像素收紧本行有效白路边界 [whiteL, whiteR]，彻底剔除粘在赛道左右两侧
        //    蓝底上的黑色固定胶带对路宽的虚增（黑胶带不进 blueMask，会把 roadL..roadR 拉宽几十像素）。
        auto isDarkInk = [&](int x) -> bool {
            if (hasBlue && blueRow[x]) return false;
            int val = 0, chroma = 0, sat = 0;
            if (hsvRow) {
                sat = hsvRow[x][1];
                val = hsvRow[x][2];
                chroma = (sat * val) >> 8;
            } else {
                const int b = bgrRow[x][0], g = bgrRow[x][1], r = bgrRow[x][2];
                val = std::max({b, g, r});
                chroma = val - std::min({b, g, r});
                sat = (val > 0) ? (chroma * 255 / val) : 0;
            }
            return val < darkThresh && (chroma <= 52 || sat <= c.maxBlackSat);
        };
        auto isWhiteRoad = [&](int x) -> bool {
            if (hasBlue && blueRow[x]) return false;
            int val = 0, sat = 0;
            if (hsvRow) { sat = hsvRow[x][1]; val = hsvRow[x][2]; }
            else {
                const int b = bgrRow[x][0], g = bgrRow[x][1], r = bgrRow[x][2];
                val = std::max({b, g, r});
                const int mn = std::min({b, g, r});
                sat = (val > 0) ? ((val - mn) * 255 / val) : 0;
            }
            return sat <= c.maxBlackSat && val >= darkThresh;
        };

        // 仅用连续 >=4 px 的真实白路条锚定 [whiteL, whiteR]，屏蔽外部黑胶带折痕上的 1..3 px 反光亮点。
        int whiteL = -1, whiteR = -1;
        for (int x = roadL; x <= roadR;) {
            if (!isWhiteRoad(x)) { ++x; continue; }
            const int w0 = x;
            while (x <= roadR && isWhiteRoad(x)) ++x;
            const int w1 = x - 1;
            if (w1 - w0 + 1 >= 4) {
                if (whiteL < 0) whiteL = w0;
                whiteR = w1;
            }
        }
        const int effRoadW = (whiteL >= 0 && whiteR - whiteL + 1 >= 45)
            ? (whiteR - whiteL + 1) : roadW;
        // 扫描本行所有低彩度暗条，校验宽度、数量、覆盖跨度与黑占比；
        // 对贴边黑条与外部黑胶带融合的超宽暗段，仅裁取紧邻白路边缘的一条标准黑条宽度参与统计。
        const int minBarW = std::max(2, static_cast<int>(std::floor(effRoadW * c.minBarWidthRatio)));
        const int maxBarW = std::max(minBarW + 2, static_cast<int>(std::ceil(effRoadW * c.maxBarWidthRatio)));
        const int edgeMaxBarW = std::min(maxBarW, std::max(minBarW + 2, effRoadW / 10));
        const int clipEdgeBarW = std::clamp(effRoadW / 15, minBarW, edgeMaxBarW);
        const int scanL = (whiteL >= 0) ? std::max(roadL, whiteL - clipEdgeBarW) : roadL;
        const int scanR = (whiteR >= 0) ? std::min(roadR, whiteR + clipEdgeBarW) : roadR;

        int validBars = 0;
        int firstBarX = cols, lastBarX = -1;
        int darkPxInSpan = 0;
        int whiteGaps = 0;
        int prevEnd = -1;
        for (int x = roadL; x <= roadR;) {
            if (!isDarkInk(x)) { ++x; continue; }
            int b0 = x;
            while (x <= roadR && isDarkInk(x)) ++x;
            int b1 = x - 1;
            int bw = b1 - b0 + 1;
            // 位于白路外侧且与外侧蓝底黑胶带相连的暗段：
            // 1) 若与最外侧白路间已无接触或仅属外部固定胶带，跳过；
            // 2) 若直接与最外侧斑马线黑条融合导致 bw > edgeMaxBarW，裁取紧贴白路边界的 clipEdgeBarW。
            if (whiteL >= 0 && b1 < whiteL) {
                if (b1 < whiteL - 2) continue;
                if (bw > edgeMaxBarW) {
                    b0 = std::max(scanL, b1 - clipEdgeBarW + 1);
                    bw = b1 - b0 + 1;
                }
            } else if (whiteR >= 0 && b0 > whiteR) {
                if (b0 > whiteR + 2) continue;
                if (bw > edgeMaxBarW) {
                    b1 = std::min(scanR, b0 + clipEdgeBarW - 1);
                    bw = b1 - b0 + 1;
                }
            }
            if (bw >= minBarW && bw <= maxBarW) {
                if (prevEnd >= 0) {
                    const int gapW = b0 - prevEnd - 1;
                    if (gapW >= minBarW && gapW <= maxBarW * 2) ++whiteGaps;
                }
                prevEnd = b1;
                ++validBars;
                firstBarX = std::min(firstBarX, b0);
                lastBarX = std::max(lastBarX, b1);
                darkPxInSpan += bw;
            }
        }
        if (validBars < c.minDarkBars || validBars > c.maxDarkBars) continue;
        if (whiteGaps < c.minDarkBars - 2) continue;
        const int spanW = lastBarX - firstBarX + 1;
        if (spanW < static_cast<int>(effRoadW * c.minSpanCoverage)) continue;
        const double fill = static_cast<double>(darkPxInSpan) / static_cast<double>(spanW);
        if (fill < c.minDarkFill || fill > c.maxDarkFill) continue;
        hits.push_back({y, firstBarX, lastBarX, validBars, fill});
    }

    if (static_cast<int>(hits.size()) < c.minMatchingRows) return obs;

    // 4) 选取纵向连续的最强斑马线集群（过滤分散在不同高度的偶发噪点行）。
    std::size_t bestStart = 0, bestLen = 0;
    std::size_t curStart = 0;
    for (std::size_t i = 0; i < hits.size(); ++i) {
        if (i > 0 && hits[i].y - hits[i - 1].y > step * 4) curStart = i;
        const std::size_t len = i - curStart + 1;
        if (len > bestLen) { bestLen = len; bestStart = curStart; }
    }
    if (static_cast<int>(bestLen) < c.minMatchingRows) return obs;

    int minX = cols, maxX = 0, minY = rows, maxY = 0, maxBars = 0;
    for (std::size_t i = bestStart; i < bestStart + bestLen; ++i) {
        minX = std::min(minX, hits[i].x0);
        maxX = std::max(maxX, hits[i].x1);
        minY = std::min(minY, hits[i].y);
        maxY = std::max(maxY, hits[i].y);
        maxBars = std::max(maxBars, hits[i].bars);
    }

    obs.rawDetected = true;
    obs.matchingRows = static_cast<int>(bestLen);
    obs.maxBarsInRow = maxBars;
    obs.roi = cv::Rect(minX, std::max(0, minY - step),
                       std::max(1, maxX - minX + 1),
                       std::min(rows - std::max(0, minY - step), maxY - minY + 2 * step + 1));
    const double rowScore = std::min(1.0, obs.matchingRows / 8.0);
    const double barScore = std::min(1.0, obs.maxBarsInRow / 8.0);
    obs.confidence = std::clamp(0.45 + 0.30 * rowScore + 0.25 * barScore, 0.0, 1.0);

    // 5) 近边/远边都反投影到车体前向物理距离（mm）。
    //    近边 = 斑马线框下边（maxY，离车最近），远边 = 框上边（minY，离车最远）。
    //    “车体完全越过”必须等车尾越过远边；远边不可测时由调用方用“近边 + 带宽”回退。
    const int cx = std::clamp((minX + maxX) / 2, 0, config::kInputWidth - 1);
    if (rows == config::kInputHeight && cols == config::kInputWidth) {
        auto projectForwardMm = [&](int py, float& outMm) -> bool {
            const int y = std::clamp(py, 0, config::kInputHeight - 1);
            const float bx = UndistInverseMapW[y][cx];
            const float by = UndistInverseMapH[y][cx];
            if (!std::isfinite(bx) || !std::isfinite(by)) return false;
            const float fwdMm = (vehiclePoint.y - by) * (config::kMetersPerPixel * 1000.f);
            if (fwdMm < -40.f || fwdMm > 2500.f) return false;
            outMm = std::max(0.f, fwdMm);
            return true;
        };
        float nearMm = 0.f, farMm = 0.f;
        if (projectForwardMm(maxY, nearMm)) {
            obs.forwardDistanceMm = nearMm;
            obs.distanceValid = true;
        }
        if (projectForwardMm(minY, farMm)) {
            obs.farDistanceMm = farMm;
            obs.farDistanceValid = true;
        }
    }
    return obs;
}

// 斑马线跨帧稳定与计圈状态机：连续 confirmationFrames 帧确认，并带冷却时间防止一次过线重复计圈。
class Stabilizer {
public:
    Observation update(Observation obs, float dtSec = 1.f / 30.f, const Config& c = {}) {
        const float dt = (dtSec > 0.004f && dtSec < 0.2f) ? dtSec : (1.f / 30.f);
        if (cooldownRemainSec_ > 0.f) cooldownRemainSec_ = std::max(0.f, cooldownRemainSec_ - dt);

        if (obs.rawDetected) {
            ++streak_;
            missed_ = 0;
        } else {
            if (++missed_ >= 3) streak_ = 0;
        }

        if (streak_ >= std::max(1, c.confirmationFrames) && obs.rawDetected) {
            obs.confirmed = true;
            obs.earlyDecel = (!obs.distanceValid || obs.forwardDistanceMm <= c.earlyDecelMaxMm);
            if (cooldownRemainSec_ <= 0.f) {
                ++lapCount_;
                obs.risingEdge = true;
                cooldownRemainSec_ = c.cooldownSec;
            }
        }
        obs.lapCount = lapCount_;
        return obs;
    }

    void reset() {
        streak_ = 0;
        missed_ = 0;
        lapCount_ = 0;
        cooldownRemainSec_ = 0.f;
    }

    int lapCount() const { return lapCount_; }

private:
    int streak_ = 0;
    int missed_ = 0;
    int lapCount_ = 0;
    float cooldownRemainSec_ = 0.f;
};

} // namespace zebra
