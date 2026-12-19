#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/core/hal/intrin.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace obstacle {

// 路障颜色类别。Unknown 表示候选形状通过筛选，但无法归入三种目标颜色。
enum class Color { Unknown, Green, Yellow, Red };

// 检测参数集中在这里，便于按相机和现场灯光调节，不需要改算法代码。
struct Config {
    // HSV 色相 H 的范围是 0..179；以下颜色阈值都是初值，尚未用实物校准。
    int redLowMaxH = 10;
    int redHighMinH = 170;
    int yellowMinH = 12;
    int yellowMaxH = 42;
    int greenMinH = 43;
    int greenMaxH = 90;
    int minS = 80;
    int yellowMinS = 36; // 顶灯强反光/高速运动模糊下黄盘饱和度易跌到 40~65，放宽至 36 防漏检碾压（白路 S<30 不误触发）
    int greenMinS = 36;  // 绿盘在顶灯反光/运动模糊下同样会掉到 40~65，放宽至 36（白路 S<30 不误触发）
    double maxAspectRatio = 4.0; // 平贴圆盘远处透视投影为扁椭圆，与 POST_DEBUG 保持一致；长条色块仍由圆形度/长宽比拒绝
    int minV = 60;
    int morphKernel = 3;
    int minAreaPx = 25;
    int maxAreaPx = 20000;
    double minCircularity = 0.20;
    double minExtent = 0.20;
    double maxCenterXRatio = 0.45; // reserve a margin for frame-edge false positives
    double minCenterYRatio = 0.08;
    int confirmationFrames = 3;
    int maxMissedFrames = 12; // 60fps 下约 200 ms，容忍反光短闪不断轨
    double associationDistancePx = 45;
    float minForwardDistanceMm = 0.f;
    float maxForwardDistanceMm = 2500.f;
    float maxLateralFromVehicleMm = 600.f;

    // 检查阈值范围和形态学参数是否合法，避免错误配置导致 OpenCV 异常或结果失真。
    bool valid() const {
        return redLowMaxH >= 0 && redLowMaxH < 30 && redHighMinH > 150 && redHighMinH <= 179 &&
            yellowMinH >= 0 && yellowMaxH <= 179 && yellowMinH < yellowMaxH &&
            greenMinH >= 0 && greenMaxH <= 179 && greenMinH < greenMaxH && yellowMaxH < greenMinH &&
            minS >= 0 && minS <= 255 && yellowMinS >= 0 && yellowMinS <= 255 &&
            greenMinS >= 0 && greenMinS <= 255 && minV >= 0 && minV <= 255 &&
            morphKernel >= 1 && morphKernel <= 11 && morphKernel % 2 == 1 &&
            minAreaPx > 0 && maxAreaPx >= minAreaPx && maxAreaPx <= 1000000 &&
            std::isfinite(minCircularity) && minCircularity > 0 && minCircularity <= 1 &&
            std::isfinite(minExtent) && minExtent > 0 && minExtent <= 1 &&
            std::isfinite(maxAspectRatio) && maxAspectRatio >= 1 && maxAspectRatio <= 10 &&
            std::isfinite(maxCenterXRatio) && maxCenterXRatio >= 0.1 && maxCenterXRatio < 0.5 &&
            std::isfinite(minCenterYRatio) && minCenterYRatio >= 0 && minCenterYRatio < 1 &&
            confirmationFrames > 0 && confirmationFrames <= 30 && maxMissedFrames >= 0 && maxMissedFrames <= 60 &&
            std::isfinite(associationDistancePx) && associationDistancePx > 0 &&
            std::isfinite(minForwardDistanceMm) && std::isfinite(maxForwardDistanceMm) &&
            minForwardDistanceMm >= 0.f && maxForwardDistanceMm > minForwardDistanceMm &&
            std::isfinite(maxLateralFromVehicleMm) && maxLateralFromVehicleMm > 0.f;
    }
};

// 单个路障候选的测量结果。坐标和面积都是图像像素单位，不是车辆坐标或米。
struct Detection {
    Color color = Color::Unknown; // 识别出的颜色类别。
    cv::Point2f center;            // 轮廓质心，原图像素坐标；原点在左上角。
    cv::Rect bbox;                 // 候选轮廓的外接矩形，单位为像素。
    double areaPx = 0;             // 轮廓面积，单位为像素平方。
    double circularity = 0;        // 圆形度，越接近 1 越像圆；受透视和轮廓噪声影响。
    double extent = 0;             // 轮廓面积 / 外接框面积，用于排除稀疏或细长形状。
    double colorPurity = 0;        // 轮廓区域中命中颜色掩膜的比例。
    double confidence = 0;         // 由形状、颜色和大小特征加权得到的启发式分数，不是概率。
    bool stable = false;           // 是否已连续多帧关联确认。
    int hits = 0;                  // 当前轨迹连续匹配到的帧数。
    int missed = 0;                // 当前轨迹连续未匹配的帧数。
    cv::Point2f birdCenter{0.f, 0.f}; // 逆透视鸟瞰坐标（像素）；仅 distanceValid=true 时有效。
    float forwardDistanceMm = 0.f;    // 相对车辆参考点的前向物理距离（毫米，沿鸟瞰 -y 方向）。
    float lateralOffsetMm = 0.f;      // 相对车辆参考点的横向物理偏移（毫米，鸟瞰右正）。
    bool distanceValid = false;       // 逆透视标定距离是否有效且在赛道/前向合理范围内。
    bool onTrack = true;              // 是否落在赛道走廊范围内（用于过滤场外杂色干扰）。
};

// 单帧的路障检测汇总：候选列表、当前主目标、三种颜色掩膜和可视化叠加图。
struct Observation {
    std::vector<Detection> candidates; // 本帧当前可见且通过形状筛选的候选。
    Detection primary;                 // 画面中最靠近车辆的候选；按图像纵坐标近似排序。
    bool hasPrimary = false;           // primary 是否有效。
    cv::Mat redMask, yellowMask, greenMask, overlay; // 调试用掩膜和标注图。
};

// 将颜色枚举转换成日志使用的稳定英文短名。
inline const char* colorName(Color color) {
    switch (color) {
    case Color::Green: return "GREEN";
    case Color::Yellow: return "YELLOW";
    case Color::Red: return "RED";
    default: return "UNKNOWN";
    }
}

// 清理颜色分割产生的孤立噪点和小缺口，返回新掩膜，不修改传入图像。
inline cv::Mat cleanMask(const cv::Mat& source, int kernel) {
    if (kernel <= 1) return source.clone();
    cv::Mat result;
    const auto element = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(kernel, kernel));
    cv::morphologyEx(source, result, cv::MORPH_OPEN, element);
    cv::morphologyEx(result, result, cv::MORPH_CLOSE, element);
    return result;
}

// 从一种颜色的二值掩膜中提取轮廓，依次按大小、圆形度、长宽比和位置过滤。
// 合格候选会追加到 output；本函数不负责跨帧确认。
// roi 非空时仅在该紧致外接框内搜轮廓并用 roi.tl() 还原原图坐标，结果与整图逐像素一致。
inline void addColorCandidates(const cv::Mat& hsv, const cv::Mat& mask, Color color,
                               const Config& c, std::vector<Detection>& output,
                               const cv::Rect& roi = cv::Rect()) {
    std::vector<std::vector<cv::Point>> contours;
    if (roi.width > 0 && roi.height > 0) {
        cv::findContours(mask(roi), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE, roi.tl());
    } else {
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    }
    for (const auto& contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < c.minAreaPx || area > c.maxAreaPx || contour.size() < 5) continue;
        const cv::Rect box = cv::boundingRect(contour);
        if (box.width <= 0 || box.height <= 0) continue;
        const double perimeter = cv::arcLength(contour, true);
        if (perimeter <= 1e-6) continue;
        const double circularity = std::clamp(4.0 * CV_PI * area / (perimeter * perimeter), 0.0, 1.0);
        const double extent = area / static_cast<double>(box.area());
        const double aspect = static_cast<double>(std::max(box.width, box.height)) /
            static_cast<double>(std::min(box.width, box.height));
        if (circularity < c.minCircularity || extent < c.minExtent || aspect > c.maxAspectRatio) continue;
        const cv::Moments moments = cv::moments(contour);
        if (std::abs(moments.m00) <= 1e-6) continue;
        const cv::Point2f center(static_cast<float>(moments.m10 / moments.m00),
                                 static_cast<float>(moments.m01 / moments.m00));
        if (std::abs(center.x / hsv.cols - 0.5) > c.maxCenterXRatio ||
            center.y / hsv.rows < c.minCenterYRatio) continue;
        // 纯度只需轮廓外接框中的像素。平移轮廓到 ROI，避免每个目标创建整幅掩膜。
        cv::Mat contourMask = cv::Mat::zeros(box.size(), CV_8UC1);
        std::vector<cv::Point> localContour;
        localContour.reserve(contour.size());
        for (const auto& p : contour) localContour.emplace_back(p - box.tl());
        cv::drawContours(contourMask, std::vector<std::vector<cv::Point>>{localContour}, 0, 255, cv::FILLED);
        const double purity = cv::mean(mask(box), contourMask)[0] / 255.0;
        const double sizeScore = std::clamp(std::sqrt(area / 500.0), 0.0, 1.0);
        Detection d;
        d.color = color; d.center = center; d.bbox = box; d.areaPx = area;
        d.circularity = circularity; d.extent = extent; d.colorPurity = purity;
        d.confidence = std::clamp(0.35 * purity + 0.35 * circularity + 0.20 * extent + 0.10 * sizeScore, 0.0, 1.0);
        output.push_back(d);
    }
}

// 单帧检测入口：BGR 转 HSV，生成红/黄/绿掩膜，提取形状候选并画调试框。
// 返回的坐标仍是相机像素；本函数不估算实际距离，也不决定绕行/停车。
inline Observation detect(const cv::Mat& bgr, const Config& c = {}, const cv::Mat& sharedHsv = {},
                          bool renderOverlay = true) {
    if (!c.valid()) throw std::invalid_argument("Invalid obstacle detector configuration");
    Observation out;
    if (bgr.empty()) return out;
    if (bgr.type() != CV_8UC3) throw std::invalid_argument("Obstacle detector requires CV_8UC3 BGR input");
    cv::Mat hsv;
    if (!sharedHsv.empty() && sharedHsv.type() == CV_8UC3 &&
        sharedHsv.size() == bgr.size()) hsv = sharedHsv;
    else cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    // 第一遍只统计三色像素数与紧致外接框，不创建/清零整幅掩膜；
    // 无目标颜色（障碍物 NONE 的常见帧）直接返回，避免 3×(640×480) 零掩膜分配与写入。
    // 有目标颜色时才按需分配整幅掩膜，并只在对应外接框内回填像素（与整图结果逐像素一致）。
    const int rows = hsv.rows, cols = hsv.cols;
    struct ColorBounds {
        int minX = std::numeric_limits<int>::max(), maxX = -1;
        int minY = std::numeric_limits<int>::max(), maxY = -1;
        int count = 0;
        void add(int x, int y) {
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;
            ++count;
        }
    } redB, yellowB, greenB;
    const int minAnyS = std::min(std::min(c.minS, c.yellowMinS), c.greenMinS);
    auto classify = [&](const uchar* p, bool& isRed, bool& isYellow, bool& isGreen) {
        isRed = isYellow = isGreen = false;
        if (p[1] < minAnyS || p[2] < c.minV) return;
        const int h = p[0], s = p[1];
        if (s >= c.minS && (h <= c.redLowMaxH || h >= c.redHighMinH)) isRed = true;
        if (s >= c.yellowMinS && h >= c.yellowMinH && h <= c.yellowMaxH) isYellow = true;
        if (s >= c.greenMinS && h >= c.greenMinH && h <= c.greenMaxH) isGreen = true;
    };
    for (int y = 0; y < rows; ++y) {
        const uchar* p = hsv.ptr<uchar>(y);
        for (int x = 0; x < cols;) {
            int end = cols;
#if CV_SIMD128
            // 蓝底、白路占多数。只跳过绝无红黄绿候选的块，混色块仍逐像素分类。
            if (x + 16 <= cols) {
                cv::v_uint8x16 h, s, v;
                cv::v_load_deinterleave(p, h, s, v);
                const auto possible = (s >= cv::v_setall_u8(minAnyS)) & (v >= cv::v_setall_u8(c.minV)) &
                    ((h <= cv::v_setall_u8(std::max(c.redLowMaxH, c.greenMaxH))) |
                     (h >= cv::v_setall_u8(c.redHighMinH)));
                end = x + 16;
                if (!cv::v_check_any(possible)) {
                    x = end;
                    p += 48;
                    continue;
                }
            }
#endif
            for (; x < end; ++x, p += 3) {
                bool isRed, isYellow, isGreen;
                classify(p, isRed, isYellow, isGreen);
                if (isRed) redB.add(x, y);
                if (isYellow) yellowB.add(x, y);
                if (isGreen) greenB.add(x, y);
            }
        }
    }
    if (redB.count + yellowB.count + greenB.count > 0) {
        if (redB.count) out.redMask = cv::Mat::zeros(rows, cols, CV_8UC1);
        if (yellowB.count) out.yellowMask = cv::Mat::zeros(rows, cols, CV_8UC1);
        if (greenB.count) out.greenMask = cv::Mat::zeros(rows, cols, CV_8UC1);
        int ux0 = cols, ux1 = -1, uy0 = rows, uy1 = -1;
        auto include = [&](const ColorBounds& b) {
            if (b.count == 0) return;
            if (b.minX < ux0) ux0 = b.minX;
            if (b.maxX > ux1) ux1 = b.maxX;
            if (b.minY < uy0) uy0 = b.minY;
            if (b.maxY > uy1) uy1 = b.maxY;
        };
        include(redB); include(yellowB); include(greenB);
        for (int y = uy0; y <= uy1; ++y) {
            const uchar* p = hsv.ptr<uchar>(y) + 3 * ux0;
            uchar* rRow = redB.count ? out.redMask.ptr<uchar>(y) : nullptr;
            uchar* yRow = yellowB.count ? out.yellowMask.ptr<uchar>(y) : nullptr;
            uchar* gRow = greenB.count ? out.greenMask.ptr<uchar>(y) : nullptr;
            for (int x = ux0; x <= ux1; ++x, p += 3) {
                bool isRed, isYellow, isGreen;
                classify(p, isRed, isYellow, isGreen);
                if (isRed && rRow) rRow[x] = 255;
                if (isYellow && yRow) yRow[x] = 255;
                if (isGreen && gRow) gRow[x] = 255;
            }
        }
    }
    auto processColor = [&](cv::Mat& mask, const ColorBounds& b, Color color) {
        if (b.count == 0) return;
        const bool glareClose = (color == Color::Yellow && c.morphKernel > 1);
        const int pad = c.morphKernel + (glareClose ? 3 : 1);
        const int x0 = std::max(0, b.minX - pad);
        const int y0 = std::max(0, b.minY - pad);
        const int x1 = std::min(cols, b.maxX + pad + 1);
        const int y1 = std::min(rows, b.maxY + pad + 1);
        const cv::Rect roi(x0, y0, x1 - x0, y1 - y0);
        if (c.morphKernel > 1) {
            cv::Mat cleaned = cleanMask(mask(roi), c.morphKernel);
            if (glareClose) {
                // 黄色盘顶部常出现白色反光斑把盘面打成月牙/空心环：额外做 5x5 闭运算桥接反光斑。
                static const cv::Mat kGlareClose = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
                cv::morphologyEx(cleaned, cleaned, cv::MORPH_CLOSE, kGlareClose);
            }
            cleaned.copyTo(mask(roi));
        }
        addColorCandidates(hsv, mask, color, c, out.candidates, roi);
    };
    processColor(out.greenMask, greenB, Color::Green);
    processColor(out.yellowMask, yellowB, Color::Yellow);
    processColor(out.redMask, redB, Color::Red);
    if (!out.candidates.empty()) {
        out.primary = *std::max_element(out.candidates.begin(), out.candidates.end(), [](const Detection& a, const Detection& b) {
            if (a.center.y != b.center.y) return a.center.y < b.center.y; // nearest image target first
            return a.confidence < b.confidence;
        });
        out.hasPrimary = true;
    }
    if (renderOverlay) {
    out.overlay = bgr.clone();
    for (const auto& d : out.candidates) {
        const cv::Scalar color = d.color == Color::Red ? cv::Scalar(0, 0, 255) :
            d.color == Color::Yellow ? cv::Scalar(0, 220, 220) : cv::Scalar(0, 220, 0);
        cv::rectangle(out.overlay, d.bbox, color, 2);
        cv::putText(out.overlay, std::string(colorName(d.color)) + cv::format(" %.2f", d.confidence),
                    d.bbox.tl() + cv::Point(0, -5), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    }
    }
    return out;
}

// 跨帧稳定器：把相邻帧中颜色相同、位置接近的候选关联成同一个目标。
// 它用于去掉单帧误检；目标是否绕行或停车由任务/控制层另行决定。
class Stabilizer {
public:
    // 使用同一套面积、颜色和关联距离参数构造稳定器。
    explicit Stabilizer(Config config = {}) : config_(config) {}

    // 新一段视频或任务开始时清除旧轨迹，防止上一段目标残留。
    void reset() {
        tracks_.clear(); // 删除所有历史轨迹，下一帧从新目标开始累计命中数。
    }

    // 更新本帧检测结果：增加命中/漏检计数、标记稳定目标并移除过期轨迹。
    // 返回列表只包含当前帧仍能看见的目标，不会把短暂消失的目标伪装成可见。
    Observation update(Observation observation) {
        if (!config_.valid()) throw std::invalid_argument("Invalid obstacle stabilizer configuration");
        for (auto& track : tracks_) track.missed++;
        const double maxDistance2 = static_cast<double>(config_.associationDistancePx) *
                                    static_cast<double>(config_.associationDistancePx);
        for (auto& candidate : observation.candidates) {
            // 每条旧轨迹一帧最多匹配一次；本帧刚创建的轨迹 missed 为 0，不会再次命中。
            auto found = tracks_.end();
            double bestDistance2 = maxDistance2;
            for (auto it = tracks_.begin(); it != tracks_.end(); ++it) {
                if (it->missed == 0 || it->color != candidate.color) continue;
                const auto delta = it->center - candidate.center;
                const double distance2 = static_cast<double>(delta.x) * delta.x + static_cast<double>(delta.y) * delta.y;
                if (distance2 <= maxDistance2 && (found == tracks_.end() || distance2 < bestDistance2)) {
                    found = it;
                    bestDistance2 = distance2;
                }
            }
            if (found == tracks_.end()) {
                // 没找到附近同色旧轨迹：将其作为新目标，从第 1 次命中开始。
                candidate.hits = 1;
                candidate.missed = 0;
                tracks_.push_back(candidate);
            } else {
                // 找到同一目标：延续命中计数，并在达到帧数门槛后标记稳定。
                candidate.hits = found->hits + 1;
                candidate.missed = 0;
                candidate.stable = candidate.hits >= config_.confirmationFrames;
                *found = candidate;
            }
        }
        tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Detection& t) {
            return t.missed > config_.maxMissedFrames;
        }), tracks_.end());
        observation.candidates.clear();
        for (const auto& track : tracks_) if (track.missed == 0) observation.candidates.push_back(track);
        if (!observation.candidates.empty()) {
            // 优先选已稳定的目标，防止单帧近处杂色噪声顶掉连续跟踪中的红/黄路障。
            observation.primary = *std::max_element(observation.candidates.begin(), observation.candidates.end(), [](const Detection& a, const Detection& b) {
                if (a.stable != b.stable) return !a.stable && b.stable;
                if (a.center.y != b.center.y) return a.center.y < b.center.y;
                return a.confidence < b.confidence;
            });
            observation.hasPrimary = true;
        }
        return observation;
    }
private:
    Config config_;                  // 当前筛选和关联参数。
    std::vector<Detection> tracks_;  // 最近几帧仍有效的目标轨迹。
};

} // namespace obstacle
