#pragma once

#include <opencv2/opencv.hpp>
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
// 仅在“两侧均紧贴白路”或“斑马线同行已检出 >=3 条内部黑条且单侧贴蓝底”时按行桥接，
// 绝不跨越蓝底断路/蓝孔，也绝不把赛道外暗背景当白路。
inline void bridgeOnTrackBlackInk(cv::Mat& mask, const cv::Mat& blue, const cv::Mat& hsv) {
    if (mask.empty() || blue.empty() || hsv.empty()) return;
    const int rows = mask.rows, cols = mask.cols;
    constexpr int kMaxInteriorInkPx = 110;
    constexpr int kMaxEdgeStripePx = 56;
    for (int y = 0; y < rows; ++y) {
        uchar* mRow = mask.ptr<uchar>(y);
        const uchar* bRow = blue.ptr<uchar>(y);
        const cv::Vec3b* hRow = hsv.ptr<cv::Vec3b>(y);
        int bridgedInRow = 0;
        int edgeCandStart = -1, edgeCandEnd = -1;
        for (int x = 0; x < cols;) {
            if (mRow[x] || bRow[x]) { ++x; continue; }
            const int x0 = x;
            bool allLowSat = true;
            while (x < cols && !mRow[x] && !bRow[x]) {
                const int s = hRow[x][1], v = hRow[x][2];
                const int chroma = (s * v) >> 8;
                if (chroma > 52 && s > 95) allLowSat = false;
                ++x;
            }
            const int x1 = x - 1;
            const int w = x1 - x0 + 1;
            if (!allLowSat) continue;
            const bool leftWhite = (x0 > 0 && mRow[x0 - 1] != 0);
            const bool rightWhite = (x1 + 1 < cols && mRow[x1 + 1] != 0);
            const bool leftBlue = (x0 > 0 && bRow[x0 - 1] != 0);
            const bool rightBlue = (x1 + 1 < cols && bRow[x1 + 1] != 0);
            if (leftWhite && rightWhite && w <= kMaxInteriorInkPx) {
                std::memset(mRow + x0, 255, static_cast<std::size_t>(w));
                ++bridgedInRow;
            } else if (((leftWhite && rightBlue) || (leftBlue && rightWhite)) && w <= kMaxEdgeStripePx) {
                if (bridgedInRow >= 3) {
                    std::memset(mRow + x0, 255, static_cast<std::size_t>(w));
                } else if (edgeCandStart < 0) {
                    edgeCandStart = x0;
                    edgeCandEnd = x1;
                }
            }
        }
        if (bridgedInRow >= 3 && edgeCandStart >= 0) {
            std::memset(mRow + edgeCandStart, 255, static_cast<std::size_t>(edgeCandEnd - edgeCandStart + 1));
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
    out.whiteMask.create(rows, cols, CV_8UC1);
    out.blueMask.create(rows, cols, CV_8UC1);
    const int wMaxS = c.whiteMaxS, wMinV = c.whiteMinV;
    const int bMinH = c.blueMinH, bMaxH = c.blueMaxH, bMinS = c.blueMinS, bMinV = c.blueMinV;
    // 单遍融合扫描：一次读完 HSV 同步产出 whiteMask 与 blueMask，减少一半内存带宽。
    for (int y = 0; y < rows; ++y) {
        const uchar* p = hsv.ptr<uchar>(y);
        uchar* wRow = out.whiteMask.ptr<uchar>(y);
        uchar* bRow = out.blueMask.ptr<uchar>(y);
        for (int x = 0; x < cols; ++x, p += 3) {
            const int h = p[0], s = p[1], v = p[2];
            const int chroma = (s * v) >> 8;
            wRow[x] = (s <= wMaxS && v >= wMinV) ? 255 : 0;
            // 实物冷色顶灯下黑色斑马线胶带/数独黑墨呈 H≈110, S≈115, V≈36（彩度 chroma 仅 14~24），
            // 而真实蓝底 PVC 彩度在暗光/短快门下也在 28~160；使用 chroma>=26 既杜绝黑胶带误判蓝底，又兼容低曝深蓝底！
            bRow[x] = (h >= bMinH && h <= bMaxH && s >= bMinS && v >= bMinV && chroma >= 26) ? 255 : 0;
        }
    }
    // 形态学直接写到 roadMask，省掉 whiteMask 的整帧 clone。
    if (c.closeKernel > 1) {
        cv::morphologyEx(out.whiteMask, out.roadMask, cv::MORPH_CLOSE,
            cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(c.closeKernel, c.closeKernel)));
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
