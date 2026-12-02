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
    int closeKernel = 3;        // 1 disables closing; use a small odd kernel.
    int maxHoleArea = 1500;    // fill only enclosed non-blue holes; 0 disables.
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
inline void fillSmallNonBlueHoles(cv::Mat& mask, const cv::Mat& blue, int maxArea) {
    if (maxArea == 0) return;
    // 封闭的小洞一定在白色路面的外接框以内；框边上的背景直通画面边缘。
    const cv::Rect roadBounds = cv::boundingRect(mask);
    if (roadBounds.empty()) return;
    cv::Mat inverse, candidates;
    cv::bitwise_not(mask(roadBounds), inverse);
    cv::subtract(inverse, blue(roadBounds), candidates);
    const cv::Rect bounds = cv::boundingRect(candidates);
    if (bounds.empty()) return;
    // 保留候选周围一圈，才能识别与蓝底斜向相连的八邻域。
    const cv::Rect padded(bounds.x - 1, bounds.y - 1, bounds.width + 2, bounds.height + 2);
    const cv::Rect local = padded & cv::Rect(0, 0, roadBounds.width, roadBounds.height);
    const cv::Rect region = local + roadBounds.tl();
    cv::Mat roadRegion = mask(region);
    const cv::Mat blueRegion = blue(region);
    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(inverse(local), labels, stats, centroids, 8, CV_32S);
    for (int id = 1; id < count; ++id) {
        const int x = stats.at<int>(id, cv::CC_STAT_LEFT);
        const int y = stats.at<int>(id, cv::CC_STAT_TOP);
        const int w = stats.at<int>(id, cv::CC_STAT_WIDTH);
        const int h = stats.at<int>(id, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(id, cv::CC_STAT_AREA);
        // 太大（背景/断口）或贴边的连通域一律不填。
        if (area > maxArea || x <= 0 || y <= 0 || x + w >= region.width || y + h >= region.height) continue;
        const cv::Rect roi(x, y, w, h);
        cv::Mat component;
        cv::compare(labels(roi), id, component, cv::CMP_EQ);
        // 含蓝底像素（蓝底断口）不填。
        cv::Mat blueInRoi;
        cv::bitwise_and(component, blueRegion(roi), blueInRoi);
        if (cv::countNonZero(blueInRoi) != 0) continue;
        roadRegion(roi).setTo(255, component);
    }
}

// 阶段 4：从近端向前找赛道起点。候选区域须有足够宽度、未被画面边缘
// 截断，且左右邻域都能看到蓝底，减少误把白色物体当赛道的机会。
// 双边种子失败后才查找裁切的白色路面。只返回确实可见、外侧有蓝底的边。
// 对 120° 窄视野镜头进入 180° 发卡弯时底部全白占满画框的情况，确认近端确实为满屏白路后，
// 再向上或沿左右画框边界向上寻找“白路 -> 蓝背景”跳变点作为单边起爬点。
inline void findClippedSeed(Observation& out, const FrontendConfig& c) {
    const int width = out.roadMask.cols, height = out.roadMask.rows;
    const int margin = std::max(c.seedMargin, c.blueProbe);
    const int minWidth = std::max(3, static_cast<int>(width * c.minRunRatio));
    const int yBottom = height - 1 - c.seedMargin;
    const int yNearTop = static_cast<int>(height * c.seedTopRatio);
    const int yHairpinTop = std::max(margin, static_cast<int>(height * 0.25));
    if (width <= 2 * margin || height <= 2 * c.seedMargin) return;

    auto tryRowSingleClipped = [&](int y) -> bool {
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
            return true;
        }
        return false;
    };

    bool bottomFullWhite = false;
    for (int y = yBottom; y >= yNearTop; --y) {
        if (tryRowSingleClipped(y)) return;
        const auto* road = out.roadMask.ptr<uchar>(y);
        for (int x = 0; x < width;) {
            if (!road[x]) { ++x; continue; }
            const int left = x;
            while (x < width && road[x]) ++x;
            const int right = x - 1;
            if (left < margin && right >= width - margin) {
                bottomFullWhite = true;
                break;
            }
        }
    }

    if (!bottomFullWhite) return;

    // 底部确认为满屏白路（120° 窄视野压进大角度发卡弯），继续向上搜单边裁切起点。
    for (int y = yNearTop - 1; y >= yHairpinTop; --y) {
        if (tryRowSingleClipped(y)) return;
    }

    // 整段发卡弯横切占满画框时，沿左右画框内侧竖直向上找第一处“白路 -> 蓝背景”跳变点。
    auto climbBorder = [&](int xBorder) -> int {
        bool sawNearRoad = false;
        for (int y = yBottom; y >= yHairpinTop; --y) {
            if (out.roadMask.at<uchar>(y, xBorder)) {
                if (y >= yNearTop) sawNearRoad = true;
            } else if (sawNearRoad) {
                int blueCnt = 0;
                for (int k = 0; k < c.blueProbe && y - k >= 0; ++k)
                    blueCnt += (out.blueMask.at<uchar>(y - k, xBorder) != 0);
                if (static_cast<double>(blueCnt) / c.blueProbe >= c.minBlueRatio)
                    return y + 1;
                sawNearRoad = false;
            }
        }
        return -1;
    };

    const int yL = climbBorder(margin);
    const int yR = climbBorder(width - 1 - margin);
    if (yL < 0 && yR < 0) return;
    if (yL >= yR) {
        out.seedFound = true;
        out.seedY = yL;
        out.leftX = margin - 1;
        out.rightX = -1;
    } else {
        out.seedFound = true;
        out.seedY = yR;
        out.leftX = -1;
        out.rightX = width - margin;
    }
    out.blueSupport = c.minBlueRatio;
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

// 阶段 5：把前端步骤串成单帧处理：BGR 转 HSV -> 白色候选/蓝底掩膜
// -> 形态学小修补 -> 强制排除蓝底 -> 起点搜索。返回结果供边线跟踪使用。
inline Observation segment(const cv::Mat& bgr, const FrontendConfig& c) {
    c.validate();
    Observation out;
    if (bgr.empty()) return out;
    if (bgr.type() != CV_8UC3) throw std::invalid_argument("Frontend requires CV_8UC3 BGR input");
    cv::cvtColor(bgr, out.hsv, cv::COLOR_BGR2HSV);
    const cv::Mat& hsv = out.hsv;
    cv::inRange(hsv, cv::Scalar(0, 0, c.whiteMinV), cv::Scalar(179, c.whiteMaxS, 255), out.whiteMask);
    cv::inRange(hsv, cv::Scalar(c.blueMinH, c.blueMinS, c.blueMinV),
                cv::Scalar(c.blueMaxH, 255, 255), out.blueMask);
    // 形态学直接写到 roadMask，省掉 whiteMask 的整帧 clone。
    if (c.closeKernel > 1) {
        cv::morphologyEx(out.whiteMask, out.roadMask, cv::MORPH_CLOSE,
            cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(c.closeKernel, c.closeKernel)));
    } else {
        out.roadMask = out.whiteMask.clone();
    }
    out.roadMask.setTo(0, out.blueMask);
    fillSmallNonBlueHoles(out.roadMask, out.blueMask, c.maxHoleArea);
    findSeed(out, c);
    return out;
}

} // namespace track
