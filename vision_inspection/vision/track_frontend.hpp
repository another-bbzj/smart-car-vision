#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/core/hal/intrin.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace track {

// 阶段 1：前端配置。集中管理白色、蓝色的 HSV 范围和小区域处理参数；
// 默认值仅用于起步调试，需用实际赛道相机画面校准。
// OpenCV 8-bit HSV: H=0..179, S/V=0..255.
struct FrontendConfig {
    int whiteMaxS = 85;
    int whiteMinV = 110;
    int blueMinH = 90;
    int blueMaxH = 135;
    int blueMinS = 70;
    int blueMinV = 30;
    int closeKernel = 5;        // 1 disables closing; 5 bridges ~4 px black tape seams on the white lane.
    int maxHoleArea = 8000;     // fill enclosed non-blue holes (covers 10cm disc even near camera); 0 disables.
    double seedTopRatio = 0.55; // do not acquire distant track across a gap.
    double minRunRatio = 0.12;
    int seedMargin = 5;
    int blueProbe = 12;
    double minBlueRatio = 0.5;

    void validate() const {
        if (whiteMaxS < 0 || whiteMaxS > 255 || whiteMinV < 0 || whiteMinV > 255 ||
            blueMinH < 0 || blueMaxH > 179 || blueMinH > blueMaxH ||
            blueMinS < 0 || blueMinS > 255 || blueMinV < 0 || blueMinV > 255 ||
            closeKernel < 1 || closeKernel > 15 || closeKernel % 2 == 0 ||
            maxHoleArea < 0 || maxHoleArea > 10000 ||
            !std::isfinite(seedTopRatio) || seedTopRatio < 0.2 || seedTopRatio > 0.9 ||
            !std::isfinite(minRunRatio) || minRunRatio <= 0 || minRunRatio > 0.8 ||
            seedMargin < 2 || seedMargin > 30 || blueProbe < 1 || blueProbe > 50 ||
            !std::isfinite(minBlueRatio) || minBlueRatio <= 0 || minBlueRatio > 1) {
            throw std::invalid_argument("Invalid track frontend configuration");
        }
    }
};

// 阶段 2：读取外部参数文件，让调阈值不必重新编译程序。
inline FrontendConfig loadConfig(const std::string& path) {
    FrontendConfig c;
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) throw std::runtime_error("Cannot open config: " + path);
    auto read = [&](const char* name, auto& value) {
        const cv::FileNode node = fs[name];
        if (!node.empty()) node >> value;
    };
    read("white_max_s", c.whiteMaxS); read("white_min_v", c.whiteMinV);
    read("blue_min_h", c.blueMinH); read("blue_max_h", c.blueMaxH);
    read("blue_min_s", c.blueMinS); read("blue_min_v", c.blueMinV);
    read("close_kernel", c.closeKernel); read("max_hole_area", c.maxHoleArea);
    read("seed_top_ratio", c.seedTopRatio); read("min_run_ratio", c.minRunRatio);
    read("seed_margin", c.seedMargin); read("blue_probe", c.blueProbe);
    read("min_blue_ratio", c.minBlueRatio);
    c.validate();
    return c;
}

// 前端单帧输出：掩膜用于诊断，seed 是近端赛道起点；blueSupport 只是
// 两侧采样到蓝色背景的比例，不是分类置信度或成功概率。
struct Observation {
    cv::Mat hsv;        // 可选共享 HSV 缓存，供路障检测复用。
    cv::Mat whiteMask; // raw white candidates
    cv::Mat blueMask;  // explicit blue exclusions
    cv::Mat roadMask;  // processed candidates, NOT a guaranteed drivable map
    bool seedFound = false;
    int seedY = -1;
    int leftX = -1;
    int rightX = -1;
    double blueSupport = 0; // weaker of the two side probes, NOT probability
};

// 阶段 3：修补赛道区域里的小型封闭缺口（如彩色薄片造成的洞）。
// 连通到图像边缘的背景和含蓝色像素的区域都不填，防止把蓝底断口补成赛道。
// 性能：用 RETR_CCOMP 只追踪前景内部真正的封闭空洞，省掉全图 bitwise_not 与
// connectedComponentsWithStats（1.2 MB CV_32S 标签图），在 ARM64 上提速 5~10 倍。
inline void fillSmallNonBlueHoles(cv::Mat& mask, const cv::Mat& blue, int maxArea) {
    if (maxArea <= 0 || mask.empty()) return;
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask, contours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);
    cv::Mat holeBuf;
    std::vector<std::vector<cv::Point>> shifted(1);
    for (int i = 0; i < static_cast<int>(contours.size()); ++i) {
        if (hierarchy[i][3] < 0) continue; // 仅处理被白色赛道完全包围的内部空洞
        const cv::Rect roi = cv::boundingRect(contours[i]);
        if (roi.width <= 0 || roi.height <= 0) continue;
        // 大面积空洞（如环岛中心岛）提前剪枝，避免无意义光栅化。
        const double approxArea = cv::contourArea(contours[i]);
        if (approxArea > static_cast<double>(maxArea) + 4.0 * (roi.width + roi.height)) continue;
        holeBuf.create(roi.size(), CV_8UC1);
        holeBuf.setTo(0);
        shifted[0].resize(contours[i].size());
        for (std::size_t k = 0; k < contours[i].size(); ++k) {
            shifted[0][k] = contours[i][k] - roi.tl();
        }
        cv::drawContours(holeBuf, shifted, 0, cv::Scalar(255), cv::FILLED);
        int holePixels = 0;
        bool hasBlue = false;
        bool touchesBorder = false;
        for (int r = 0; r < roi.height && !hasBlue && !touchesBorder; ++r) {
            const int gy = roi.y + r;
            const uchar* hRow = holeBuf.ptr<uchar>(r);
            const uchar* mRow = mask.ptr<uchar>(gy) + roi.x;
            const uchar* bRow = blue.ptr<uchar>(gy) + roi.x;
            for (int c = 0; c < roi.width; ++c) {
                if (hRow[c] && !mRow[c]) {
                    const int gx = roi.x + c;
                    if (gx == 0 || gy == 0 || gx == mask.cols - 1 || gy == mask.rows - 1) {
                        touchesBorder = true;
                        break;
                    }
                    if (bRow[c]) {
                        hasBlue = true;
                        break;
                    }
                    if (++holePixels > maxArea) break;
                }
            }
            if (holePixels > maxArea) break;
        }
        if (holePixels == 0 || holePixels > maxArea || hasBlue || touchesBorder) continue;
        for (int r = 0; r < roi.height; ++r) {
            const uchar* hRow = holeBuf.ptr<uchar>(r);
            uchar* mRow = mask.ptr<uchar>(roi.y + r) + roi.x;
            for (int c = 0; c < roi.width; ++c) {
                if (hRow[c]) mRow[c] = 255;
            }
        }
    }
}

// 阶段 4：从近端向前找赛道起点。候选区域须有足够宽度、未被画面边缘
// 截断，且左右邻域都能看到蓝底，减少误把白色物体当赛道的机会。
// 双边种子失败后才查找裁切的白色路面。只返回确实可见、外侧有蓝底的边。
inline void findClippedSeed(Observation& out, const FrontendConfig& c) {
    const int width = out.roadMask.cols, height = out.roadMask.rows;
    const int margin = std::max(c.seedMargin, c.blueProbe);
    const int minWidth = std::max(3, static_cast<int>(width * c.minRunRatio));
    if (width <= 2 * margin || height <= 2 * c.seedMargin) return;
    for (int y = height - 1 - c.seedMargin; y >= static_cast<int>(height * c.seedTopRatio); --y) {
        const auto* road = out.roadMask.ptr<uchar>(y);
        const auto* blue = out.blueMask.ptr<uchar>(y);
        for (int x = 0; x < width;) {
            if (!road[x]) { ++x; continue; }
            const int left = x;
            while (x < width && road[x]) ++x;
            const int right = x - 1;
            // 用 margin 而不是 0/width-1 判断"贴边"：紧贴画面的窄条带容易把
            // 边缘噪声误当成可信边界，留出与蓝底探测一致的盲区更稳。
            const bool leftClipped = left < margin;
            const bool rightClipped = right >= width - margin;
            if (right - left + 1 < minWidth || leftClipped == rightClipped) continue;
            const int edge = leftClipped ? right : left;
            if (edge < margin || edge >= width - margin) continue;
            int bluePixels = 0;
            for (int k = 1; k <= c.blueProbe; ++k)
                bluePixels += blue[edge + (leftClipped ? k : -k)] != 0;
            const double support = static_cast<double>(bluePixels) / c.blueProbe;
            if (support < c.minBlueRatio) continue;
            out.seedFound = true;
            out.seedY = y;
            out.leftX = leftClipped ? -1 : left;
            out.rightX = rightClipped ? -1 : right;
            out.blueSupport = support;
            return;
        }
    }
}

inline void findSeed(Observation& out, const FrontendConfig& c) {
    const int w = out.roadMask.cols, h = out.roadMask.rows;
    const int margin = std::max(c.seedMargin, c.blueProbe);
    const int minWidth = std::max(3, static_cast<int>(w * c.minRunRatio));
    if (w <= 2 * margin || h <= 2 * c.seedMargin) return;
    for (int y = h - 1 - c.seedMargin; y >= static_cast<int>(h * c.seedTopRatio); --y) {
        const uchar* row = out.roadMask.ptr<uchar>(y);
        const uchar* blue = out.blueMask.ptr<uchar>(y);
        double bestScore = -1e9;
        int bestL = -1, bestR = -1;
        double bestSupport = 0;
        for (int x = 0; x < w;) {
            if (!row[x]) { ++x; continue; }
            const int l = x;
            while (x < w && row[x]) ++x;
            const int r = x - 1;
            if (r - l + 1 < minWidth || l < margin || r >= w - margin) continue;
            int lb = 0, rb = 0;
            for (int k = 1; k <= c.blueProbe; ++k) {
                lb += blue[l - k] != 0; rb += blue[r + k] != 0;
            }
            const double support = static_cast<double>(std::min(lb, rb)) / c.blueProbe;
            if (support < c.minBlueRatio) continue;
            // Prefer the near, central road, not simply the widest bright object.
            const double score = (r - l + 1) - 0.5 * std::abs((l + r) * 0.5 - w * 0.5);
            if (score > bestScore) {
                bestScore = score; bestL = l; bestR = r; bestSupport = support;
            }
        }
        if (bestL >= 0) {
            out.seedFound = true; out.seedY = y; out.leftX = bestL; out.rightX = bestR;
            out.blueSupport = bestSupport;
            return;
        }
    }
}

// 阶段 3b：桥接赛道内部非蓝低饱和墨迹（斑马线黑白条、30×30cm 数独格线/数字/AprilTag 黑块）。
// 仅在“两侧均紧贴白路”或“斑马线同行已检出 >=3 条内部黑条、单侧贴蓝底且经纵向白路透视插值/白底支撑校验
// 确属赛道内边条（绝非赛道外蓝底上的黑色固定胶带）”时按行桥接，绝不跨越蓝底断路/蓝孔，也绝不把赛道外黑胶带当白路。
inline void bridgeOnTrackBlackInk(cv::Mat& mask, const cv::Mat& blue, const cv::Mat& hsv) {
    if (mask.empty() || blue.empty() || hsv.empty()) return;
    const int rows = mask.rows, cols = mask.cols;
    constexpr int kMaxInteriorInkPx = 110;
    constexpr int kMaxEdgeStripePx = 56;
    constexpr int kMaxVertScanPx = 260;
    cv::Mat origMask; // 仅在真正遇到贴边黑条候选时惰性拷贝，普通赛道零开销。

    auto ensureOrig = [&]() {
        if (origMask.empty()) origMask = mask.clone();
    };

    // 在 origMask 中寻找第 y 行最靠近 refX 的白路与蓝底直接相接（无黑胶带缺口）的干净边线横坐标。
    auto findCleanEdgeAtRow = [&](int ry, bool isLeft, int refX, int& outEdgeX) -> bool {
        const uchar* om = origMask.ptr<uchar>(ry);
        const uchar* bm = blue.ptr<uchar>(ry);
        const int lo = std::max(1, refX - 90);
        const int hi = std::min(cols - 2, refX + 90);
        int bestX = -1;
        int bestDist = 1000000;
        for (int x = lo; x <= hi; ++x) {
            if (!om[x]) continue;
            if (isLeft) {
                if (om[x - 1]) continue;
                // 左侧干净白-蓝边界：紧邻左侧 1..3 px 即为蓝底，不含黑胶带间隙。
                bool directBlue = false;
                for (int k = 1; k <= 3 && x - k >= 0; ++k) {
                    if (bm[x - k]) { directBlue = true; break; }
                }
                if (!directBlue) continue;
            } else {
                if (om[x + 1]) continue;
                bool directBlue = false;
                for (int k = 1; k <= 3 && x + k < cols; ++k) {
                    if (bm[x + k]) { directBlue = true; break; }
                }
                if (!directBlue) continue;
            }
            const int d = std::abs(x - refX);
            if (d < bestDist) { bestDist = d; bestX = x; }
        }
        if (bestX < 0) return false;
        outEdgeX = bestX;
        return true;
    };

    // 校验贴边暗段 [x0, x1] 中真正属于赛道内部（而非伸入蓝底的外部固定黑胶带）的像素区间并桥接。
    auto bridgeValidatedEdgeStripe = [&](int y, int x0, int x1, bool isLeft) {
        ensureOrig();
        uchar* mRow = mask.ptr<uchar>(y);
        const int roadEdgeX = isLeft ? (x1 + 1) : (x0 - 1);
        int yUp = -1, xUp = -1, yDn = -1, xDn = -1;
        for (int dy = 2; dy <= kMaxVertScanPx; ++dy) {
            if (yUp < 0 && y - dy >= 0 && findCleanEdgeAtRow(y - dy, isLeft, roadEdgeX, xUp)) {
                yUp = y - dy;
            }
            if (yDn < 0 && y + dy < rows && findCleanEdgeAtRow(y + dy, isLeft, roadEdgeX, xDn)) {
                yDn = y + dy;
            }
            if (yUp >= 0 && yDn >= 0) break;
        }
        bool hasInterp = (yUp >= 0 && yDn >= 0 && yDn > yUp);
        int interpLimit = roadEdgeX;
        if (hasInterp) {
            const float t = static_cast<float>(y - yUp) / static_cast<float>(yDn - yUp);
            const float ex = static_cast<float>(xUp) + t * static_cast<float>(xDn - xUp);
            // 留 1 px 量化容差，严格贴合上下干净白-蓝边界的直线透视插值：
            // 既完整桥接透视斜坡上的最外侧斑马线黑条（消除红/蓝边线内凹扭曲），又一刀切净伸入蓝底的外部黑胶带。
            interpLimit = isLeft ? static_cast<int>(std::floor(ex)) - 1
                                 : static_cast<int>(std::ceil(ex)) + 1;
        } else if (yUp >= 0 || yDn >= 0) {
            // 斑马线紧贴画面上沿/下沿仅一侧可见干净白路时，用同侧相距 12..40 px 的第二条干净边推算透视斜率。
            const int y1 = (yUp >= 0) ? yUp : yDn;
            const int x1Clean = (yUp >= 0) ? xUp : xDn;
            const int dir = (yUp >= 0) ? -1 : +1;
            int y2 = -1, x2Clean = -1;
            for (int d2 = 12; d2 <= 40; d2 += 4) {
                const int yy = y1 + dir * d2;
                if (yy >= 0 && yy < rows && findCleanEdgeAtRow(yy, isLeft, x1Clean, x2Clean)) {
                    y2 = yy;
                    break;
                }
            }
            if (y2 >= 0 && y2 != y1) {
                const float slope = static_cast<float>(x2Clean - x1Clean) / static_cast<float>(y2 - y1);
                const float clampedSlope = std::clamp(slope, -1.2f, 1.2f);
                const float ex = static_cast<float>(x1Clean) + clampedSlope * static_cast<float>(y - y1);
                interpLimit = isLeft ? static_cast<int>(std::floor(ex)) - 1
                                     : static_cast<int>(std::ceil(ex)) + 1;
                hasInterp = true;
            }
        }

        auto colSupportedByWhite = [&](int xc) -> bool {
            bool whiteUp = false, blueUp = false;
            for (int yy = y - 1; yy >= std::max(0, y - kMaxVertScanPx); --yy) {
                if (origMask.at<uchar>(yy, xc)) { whiteUp = true; break; }
                if (blue.at<uchar>(yy, xc)) { blueUp = true; break; }
            }
            bool whiteDn = false, blueDn = false;
            for (int yy = y + 1; yy <= std::min(rows - 1, y + kMaxVertScanPx); ++yy) {
                if (origMask.at<uchar>(yy, xc)) { whiteDn = true; break; }
                if (blue.at<uchar>(yy, xc)) { blueDn = true; break; }
            }
            if (blueUp && blueDn) return false;
            return whiteUp || whiteDn;
        };

        if (isLeft) {
            const int maxReach = std::max(x0, x1 - kMaxEdgeStripePx + 1);
            for (int xc = x1; xc >= x0; --xc) {
                if (hasInterp) {
                    if (xc < interpLimit) break;
                } else {
                    if (xc < maxReach || !colSupportedByWhite(xc)) break;
                }
                mRow[xc] = 255;
            }
        } else {
            const int maxReach = std::min(x1, x0 + kMaxEdgeStripePx - 1);
            for (int xc = x0; xc <= x1; ++xc) {
                if (hasInterp) {
                    if (xc > interpLimit) break;
                } else {
                    if (xc > maxReach || !colSupportedByWhite(xc)) break;
                }
                mRow[xc] = 255;
            }
        }
    };

    for (int y = 0; y < rows; ++y) {
        uchar* mRow = mask.ptr<uchar>(y);
        const uchar* bRow = blue.ptr<uchar>(y);
        const cv::Vec3b* hRow = hsv.ptr<cv::Vec3b>(y);
        int bridgedInRow = 0;
        int leftEdgeStart = -1, leftEdgeEnd = -1;
        int rightEdgeStart = -1, rightEdgeEnd = -1;
        for (int x = 0; x < cols;) {
#if CV_SIMD128
            // 整块均为路面或蓝底时，没有待桥接的黑墨。跨块的黑条仍由下方完整扫描。
            while (x + 16 <= cols &&
                   cv::v_check_all(cv::v_load(mRow + x) | cv::v_load(bRow + x))) x += 16;
            if (x == cols) break;
#endif
            if (mRow[x] || bRow[x]) { ++x; continue; }
            const int x0 = x;
            int highChromaPx = 0;
            while (x < cols && !mRow[x] && !bRow[x]) {
                const int s = hRow[x][1], v = hRow[x][2];
                const int chroma = (s * v) >> 8;
                if (chroma > 52 && s > 95) ++highChromaPx;
                ++x;
            }
            const int x1 = x - 1;
            const int w = x1 - x0 + 1;
            // 允许蓝-黑交界 1..2 px 抗锯齿色溢，仍严格拦截黄/红/绿高彩度路障。
            const bool allLowSat = (highChromaPx <= 2 && highChromaPx * 5 <= w);
            if (!allLowSat) continue;
            const bool leftWhite = (x0 > 0 && mRow[x0 - 1] != 0);
            const bool rightWhite = (x1 + 1 < cols && mRow[x1 + 1] != 0);
            const bool leftBlue = (x0 > 0 && bRow[x0 - 1] != 0);
            const bool rightBlue = (x1 + 1 < cols && bRow[x1 + 1] != 0);
            if (leftWhite && rightWhite && w <= kMaxInteriorInkPx) {
                std::memset(mRow + x0, 255, static_cast<std::size_t>(w));
                ++bridgedInRow;
            } else if (leftBlue && rightWhite && w <= kMaxEdgeStripePx * 2) {
                if (leftEdgeStart < 0) { leftEdgeStart = x0; leftEdgeEnd = x1; }
            } else if (leftWhite && rightBlue && w <= kMaxEdgeStripePx * 2) {
                rightEdgeStart = x0; rightEdgeEnd = x1;
            }
        }
        if (bridgedInRow >= 3) {
            if (leftEdgeStart >= 0) bridgeValidatedEdgeStripe(y, leftEdgeStart, leftEdgeEnd, true);
            if (rightEdgeStart >= 0) bridgeValidatedEdgeStripe(y, rightEdgeStart, rightEdgeEnd, false);
        }
    }
}

// 斜着抵达断路时，车底白路在很短距离内收成尖端。两条端面不能当作纵向边线。
inline bool isPointedRoadEnd(const Observation& obs) {
    const auto& road = obs.roadMask;
    if (road.empty() || road.rows < 120 || obs.blueMask.empty()) return false;
    // 端面左右可能有阴影，不能依赖双边起点检测已经成功。
    const int bottom = road.rows - 10;
    const auto* row = road.ptr<uchar>(bottom);
    int start = 0, width = 0;
    for (int x = 0; x < road.cols;) {
        if (!row[x]) { ++x; continue; }
        const int x0 = x;
        while (x < road.cols && row[x]) ++x;
        if (x - x0 > width) { start = x0; width = x - x0; }
    }
    if (width < road.cols / 4) return false;
    if (start < 4 || start + width > road.cols - 4) return false;
    const int left = std::max(0, start - 8);
    const int right = std::min(road.cols, start + width + 8);
    int previous = width;
    for (int dy = 12; dy <= road.rows / 3; dy += 12) {
        const int y = bottom - dy;
        const int count = cv::countNonZero(road.row(y).colRange(left, right));
        if (count > previous + width / 12) return false;
        if (count < width / 10) {
            const cv::Rect ahead(road.cols / 4, y - 36, road.cols / 2, 36);
            return dy >= 36 && previous < width / 3 &&
                   cv::countNonZero(obs.blueMask(ahead)) > 0.80 * ahead.area();
        }
        previous = count;
    }
    return false;
}

// 近端起点出画时，只跟一片连续白路。分开的两条路求整体质心会把预瞄点指向蓝底。
inline std::vector<cv::Point> recoverRoadCenters(const cv::Mat& road, float recentTurnDirection) {
    constexpr int scale = 4;
    cv::Mat reduced, labels, stats, centroids;
    cv::resize(road, reduced, {}, 1.0 / scale, 1.0 / scale, cv::INTER_NEAREST);
    const int count = cv::connectedComponentsWithStats(reduced, labels, stats, centroids);
    int best = 0;
    float bestScore = -1.f;
    for (int i = 1; i < count; ++i) {
        const int* box = stats.ptr<int>(i);
        if (box[cv::CC_STAT_AREA] < 45 || box[cv::CC_STAT_HEIGHT] < 6 ||
            box[cv::CC_STAT_WIDTH] < 6) continue;
        // 断路旁的围挡、支脚常在左右边缘只露出狭窄白角。
        const bool peripheral = box[cv::CC_STAT_LEFT] > reduced.cols * 7 / 10 ||
            box[cv::CC_STAT_LEFT] + box[cv::CC_STAT_WIDTH] < reduced.cols * 3 / 10;
        const bool clipped = box[cv::CC_STAT_LEFT] <= 1 ||
            box[cv::CC_STAT_LEFT] + box[cv::CC_STAT_WIDTH] >= reduced.cols - 1;
        if (clipped && box[cv::CC_STAT_TOP] <= 1 &&
            box[cv::CC_STAT_TOP] + box[cv::CC_STAT_HEIGHT] <= reduced.rows / 4) continue;
        if (peripheral && clipped && (box[cv::CC_STAT_TOP] <= 1 || box[cv::CC_STAT_WIDTH] < reduced.cols / 5) &&
            box[cv::CC_STAT_TOP] + box[cv::CC_STAT_HEIGHT] < reduced.rows / 2) continue;
        const float lateral = static_cast<float>(centroids.at<double>(i, 0)) - reduced.cols * 0.5f;
        const float bottom = static_cast<float>(box[cv::CC_STAT_TOP] + box[cv::CC_STAT_HEIGHT]);
        const float score = bottom + 0.25f * recentTurnDirection * lateral - 0.1f * std::abs(lateral);
        if (score > bestScore) {
            bestScore = score;
            best = i;
        }
    }
    std::vector<cv::Point> centers;
    if (best == 0) return centers;
    int previous = reduced.cols / 2;
    for (int y = reduced.rows - 3; y >= 8; --y) {
        const auto* row = labels.ptr<int>(y);
        int chosen = -1;
        int nearest = reduced.cols;
        for (int x = 0; x < reduced.cols;) {
            if (row[x] != best) { ++x; continue; }
            const int start = x;
            while (x < reduced.cols && row[x] == best) ++x;
            const int mid = (start + x - 1) / 2;
            if (x - start >= 6 && std::abs(mid - previous) < nearest) {
                nearest = std::abs(mid - previous);
                chosen = mid;
            }
        }
        if (chosen < 0) continue;
        if (!centers.empty() && (nearest > 12 || centers.back().y - y * scale > 12)) break;
        centers.emplace_back(chosen * scale, y * scale);
        previous = chosen;
    }
    if (centers.size() < 5) centers.clear();
    return centers;
}

// 断路出口远距路面提取：车已完全进入蓝色断口、近端没有赛道起点（seedFound=false）时，
// 出口白路常贴着画面上沿/左沿仅露出远端一段，既不会被近端 seedTopRatio 采到，
// 也常被 recoverRoadCenters 的“顶边裁切小块”过滤误拒。这里只接受足够大、非右侧
// 围挡/标语碎片（H21 右侧蓝墙白字会落在画面右 1/3）的白色连通域，返回该连通域在
// 原图上的 4px 采样点（供上层用 IPM 查表求真实鸟瞰面积质心，而不是被近端角点带偏）。
inline std::vector<cv::Point> recoverGapExitRoadSamples(const cv::Mat& road) {
    constexpr int scale = 4;
    if (road.empty() || road.rows < 80 || road.cols < 80) return {};
    cv::Mat reduced, labels, stats, centroids;
    cv::resize(road, reduced, {}, 1.0 / scale, 1.0 / scale, cv::INTER_NEAREST);
    const int count = cv::connectedComponentsWithStats(reduced, labels, stats, centroids);
    const int rw = reduced.cols, rh = reduced.rows;
    int best = 0;
    float bestScore = -1.f;
    for (int i = 1; i < count; ++i) {
        const int* box = stats.ptr<int>(i);
        if (box[cv::CC_STAT_AREA] < 80 || box[cv::CC_STAT_WIDTH] < 9 ||
            box[cv::CC_STAT_HEIGHT] < 6) continue;
        // 质心落在右侧约 1/3 的白色多为围挡/标语（H21 右侧蓝墙白字），不是出口路面；
        // 出口路面即使右弯也会横跨画面中部，质心不会那么靠右。
        const float cx = static_cast<float>(centroids.at<double>(i, 0));
        if (cx > rw * 0.68f) continue;
        const float lateral = cx - rw * 0.5f;
        const float bottom = static_cast<float>(box[cv::CC_STAT_TOP] + box[cv::CC_STAT_HEIGHT]);
        // 优先取离车更近（画面更靠下）的一片连续白路，兼顾居中与宽度。
        const float score = bottom - 0.08f * std::abs(lateral) + 0.02f * box[cv::CC_STAT_WIDTH];
        if (score > bestScore) {
            bestScore = score;
            best = i;
        }
    }
    std::vector<cv::Point> samples;
    if (best == 0) return samples;
    samples.reserve(static_cast<std::size_t>(stats.ptr<int>(best)[cv::CC_STAT_AREA]));
    for (int y = 0; y < rh; ++y) {
        const auto* row = labels.ptr<int>(y);
        for (int x = 0; x < rw; ++x) {
            if (row[x] == best) samples.emplace_back(x * scale + scale / 2, y * scale + scale / 2);
        }
    }
    return samples;
}

// 阶段 5：把前端步骤串成单帧处理：BGR 转 HSV -> 白色候选/蓝底掩膜
// -> 形态学小修补 -> 强制排除蓝底 -> 桥接斑马线/数独黑墨迹 -> 起点搜索。返回结果供边线跟踪使用。
inline Observation segment(const cv::Mat& bgr, const FrontendConfig& c) {
    c.validate();
    Observation out;
    if (bgr.empty()) return out;
    if (bgr.type() != CV_8UC3) throw std::invalid_argument("Frontend requires CV_8UC3 BGR input");
    cv::cvtColor(bgr, out.hsv, cv::COLOR_BGR2HSV);
    const cv::Mat& hsv = out.hsv;
    const int rows = hsv.rows, cols = hsv.cols;
    const int wMaxS = c.whiteMaxS, wMinV = c.whiteMinV;
    const int bMinH = c.blueMinH, bMaxH = c.blueMaxH, bMinS = c.blueMinS, bMinV = c.blueMinV;
    int whiteMinX = cols, whiteMaxX = -1, whiteMinY = rows, whiteMaxY = -1;
    out.whiteMask.create(rows, cols, CV_8UC1);
    out.blueMask.create(rows, cols, CV_8UC1);
    // 单遍融合扫描：一次读完 HSV 同步产出 whiteMask 与 blueMask，减少一半内存带宽。
    for (int y = 0; y < rows; ++y) {
        const uchar* p = hsv.ptr<uchar>(y);
        uchar* wRow = out.whiteMask.ptr<uchar>(y);
        uchar* bRow = out.blueMask.ptr<uchar>(y);
        int rowMinX = cols, rowMaxX = -1;
        int x = 0;
#if CV_SIMD128
        // ARM64 NEON / x86 SSE：与下方标量路径共用整数阈值，不降低图像分辨率。
        const auto u8 = [](int n) { return cv::v_setall_u8(static_cast<uchar>(n)); };
        for (; x + 16 <= cols; x += 16, p += 48) {
            cv::v_uint8x16 h, s, v;
            cv::v_load_deinterleave(p, h, s, v);
            const auto white = (s <= u8(wMaxS)) & (v >= u8(wMinV));
            cv::v_store(wRow + x, white);
            if (cv::v_check_any(white)) {
                // 外接框向两侧最多多取 15 像素，只影响闭运算的工作区。
                if (x < rowMinX) rowMinX = x;
                rowMaxX = x + 15;
            }
            cv::v_uint16x8 lo, hi;
            cv::v_mul_expand(s, v, lo, hi);
            const auto chroma = cv::v_pack(cv::v_shr<8>(lo), cv::v_shr<8>(hi));
            const auto threshold = cv::v_select((v < u8(80)) & (s < u8(158)), u8(36), u8(30));
            cv::v_store(bRow + x, (h >= u8(bMinH)) & (h <= u8(bMaxH)) &
                        (s >= u8(bMinS)) & (v >= u8(bMinV)) & (chroma >= threshold));
        }
#endif
        for (; x < cols; ++x, p += 3) {
            const int h = p[0], s = p[1], v = p[2];
            const int chroma = (s * v) >> 8;
            const bool white = (s <= wMaxS && v >= wMinV);
            wRow[x] = white ? 255 : 0;
            if (white) {
                if (x < rowMinX) rowMinX = x;
                rowMaxX = x;
            }
            // 实物冷色顶灯下，带反光的黑色斑马线胶带与数独黑墨呈 H≈95..106, S≈90..150, V≈34..72
            // （彩度 chroma 可达 26..32）；而真实蓝底 PVC 在阴影暗光下仍具高饱和（S>=158, chroma>=42）
            // 或较高亮度（V>=80, chroma>=30）。分档彩度门槛彻底阻止反光黑条被误判为蓝底！
            const int minBlueChroma = (v < 80 && s < 158) ? 36 : 30;
            bRow[x] = (h >= bMinH && h <= bMaxH && s >= bMinS && v >= bMinV && chroma >= minBlueChroma) ? 255 : 0;
        }
        if (rowMaxX >= 0) {
            if (whiteMaxX < 0) whiteMinY = y;
            whiteMaxY = y;
            if (rowMinX < whiteMinX) whiteMinX = rowMinX;
            if (rowMaxX > whiteMaxX) whiteMaxX = rowMaxX;
        }
    }
    // 形态学直接写到 roadMask，省掉 whiteMask 的整帧 clone。
    // 只对白色像素外接框（外扩 >= 核半径）做闭运算，结果与整幅处理逐像素一致。
    if (c.closeKernel > 1) {
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE,
            cv::Size(c.closeKernel, c.closeKernel));
        if (whiteMaxX < 0) {
            out.roadMask = cv::Mat::zeros(rows, cols, CV_8UC1);
        } else {
            const int pad = c.closeKernel;
            const int x0 = std::max(0, whiteMinX - pad);
            const int y0 = std::max(0, whiteMinY - pad);
            const int x1 = std::min(cols, whiteMaxX + pad + 1);
            const int y1 = std::min(rows, whiteMaxY + pad + 1);
            const cv::Rect roi(x0, y0, x1 - x0, y1 - y0);
            cv::Mat closed;
            cv::morphologyEx(out.whiteMask(roi), closed, cv::MORPH_CLOSE, kernel);
            out.roadMask = cv::Mat::zeros(rows, cols, CV_8UC1);
            closed.copyTo(out.roadMask(roi));
        }
    } else {
        out.roadMask = out.whiteMask.clone();
    }
    out.roadMask.setTo(0, out.blueMask);
    bridgeOnTrackBlackInk(out.roadMask, out.blueMask, out.hsv);
    fillSmallNonBlueHoles(out.roadMask, out.blueMask, c.maxHoleArea);
    findSeed(out, c);
    return out;
}

} // namespace track
