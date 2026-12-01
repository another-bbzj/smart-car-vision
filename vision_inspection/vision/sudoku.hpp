#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <algorithm>
#include <array>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace sudoku {

using Grid3 = std::array<std::uint8_t, 9>;
using Grid6 = std::array<std::uint8_t, 36>;

struct Config {
    int outputSize = 300;
    int cellMargin = 8;
    double minTagPerimeter = 20;
    int threshold = 150;
    bool adaptiveThreshold = true;
    double blankInkRatio = 0.018;
    double minTemplateScore = 0.42;
    double minScoreMargin = 0.035;
    int templateFont = cv::FONT_HERSHEY_SIMPLEX;
    double templateScale = 1.4;
    int templateThickness = 2;
    // 识别前抹掉格子四周这一比例的墨迹（格线、Tag 黑边贴边时可用）。
    // 默认 0 = 关闭：尚未在实物样本上验证，开启可能切掉笔画。
    double borderTrimRatio = 0.0;
    bool valid() const {
        return outputSize >= 90 && cellMargin >= 0 && cellMargin < outputSize / 6 && minTagPerimeter > 0 &&
            blankInkRatio >= 0 && blankInkRatio < 0.5 && minTemplateScore >= 0 && minTemplateScore <= 1 &&
            minScoreMargin >= 0 && minScoreMargin <= 1 && templateScale > 0 && templateThickness > 0 &&
            borderTrimRatio >= 0 && borderTrimRatio < 0.4;
    }
};

struct TileObservation {
    int tileIndex = -1;
    int tagTopLeft = -1;
    int tagBottomRight = -1;
    std::array<cv::Point2f, 4> corners{};
    cv::Mat rectified;
    Grid3 cells{};
    std::array<bool, 9> recognized{}; // false 表示低置信度/未知，不能当作空格发送。
    std::array<double, 9> cellConfidence{};
    double confidence = 0;
    bool localized = false;
    bool recognizedAll = false;
    // 本帧是否用了格线检测，以及检测到的网格矩形；用于现场区分"切偏"和"认错"。
    bool gridFound = false;
    cv::Rect gridRect{};
};

inline int tileIndexForTags(int a, int b) {
    if (a == 0 && b == 1) return 0;
    if (a == 2 && b == 3) return 1;
    if (a == 4 && b == 5) return 2;
    if (a == 6 && b == 7) return 3;
    return -1;
}

inline cv::Mat tileMask(const cv::Mat& gray, const Config& c) {
    cv::Mat binary;
    if (c.adaptiveThreshold) cv::adaptiveThreshold(gray, binary, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                                                     cv::THRESH_BINARY_INV, 31, 8);
    else cv::threshold(gray, binary, c.threshold, 255, cv::THRESH_BINARY_INV);
    return binary;
}

// 一帧内只检测一次 Tag 的结果，供四块定位复用，避免重复调用 ArUco 检测。
struct DetectedMarkers {
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
};

inline DetectedMarkers detectTags(const cv::Mat& bgr) {
    DetectedMarkers found;
    if (bgr.empty() || bgr.type() != CV_8UC3) return found;
    const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    cv::aruco::detectMarkers(bgr, dictionary, found.corners, found.ids);
    return found;
}

// 用两个对角 Tag 自身的边向量重建子块四边形。
// 不能对"两个对角小方块的全部角点"直接调 minAreaRect：那样会得到一条面积更小的
// 窄斜条（实测 140x932），透视矫正会把整个子块压扁成斜带，切格全部错位。
// 正确做法是用 Tag 的边定义子块坐标轴，再用两个 Tag 的外角确定对角线。
// corners 顺序沿用 ArUco 输出：0→1、1→2、2→3、3→0 依次相邻。
inline bool buildTileQuad(const std::array<cv::Point2f, 4>& tagA,
                          const std::array<cv::Point2f, 4>& tagB,
                          std::array<cv::Point2f, 4>& quad,
                          float* outWidth = nullptr, float* outHeight = nullptr,
                          float* outRatio = nullptr) {
    // 用 Tag A 的两条相邻边作为子块坐标轴（Tag 与子块对齐）。
    cv::Point2f u = tagA[1] - tagA[0];
    cv::Point2f v = tagA[3] - tagA[0];
    const float uLen = static_cast<float>(cv::norm(u));
    const float vLen = static_cast<float>(cv::norm(v));
    if (!std::isfinite(uLen) || !std::isfinite(vLen) || uLen < 1e-3f || vLen < 1e-3f) return false;
    u *= 1.f / uLen;
    v *= 1.f / vLen;

    // 两张标签可能以相反朝向印刷（例如右下角那张转了 180°），
    // 所以不能假设 B 一定在 A 的 +u/+v 方向：用 A→B 的实际方向来定子块坐标轴。
    cv::Point2f centerA(0.f, 0.f), centerB(0.f, 0.f);
    for (const auto& p : tagA) centerA += p;
    for (const auto& p : tagB) centerB += p;
    centerA *= 0.25f;
    centerB *= 0.25f;
    const cv::Point2f toB = centerB - centerA;
    cv::Point2f uAxis = (toB.dot(u) >= 0.f) ? u : -u;
    cv::Point2f vAxis = (toB.dot(v) >= 0.f) ? v : -v;
    const auto toAxes = [&](const cv::Point2f& p) {
        const cv::Point2f d = p - tagA[0];
        return cv::Point2f(d.dot(uAxis), d.dot(vAxis));
    };
    // 沿指向 B 的轴取投影：外角用于参考，内角才是数字区边界（Tag 在数字区外侧）。
    cv::Point2f aMin(1e18f, 1e18f), aMax(-1e18f, -1e18f), bMin(1e18f, 1e18f), bMax(-1e18f, -1e18f);
    for (const auto& p : tagA) {
        const cv::Point2f q = toAxes(p);
        if (q.x + q.y < aMin.x + aMin.y) aMin = q;
        if (q.x + q.y > aMax.x + aMax.y) aMax = q;
    }
    for (const auto& p : tagB) {
        const cv::Point2f q = toAxes(p);
        if (q.x + q.y > bMax.x + bMax.y) bMax = q;
        if (q.x + q.y < bMin.x + bMin.y) bMin = q;
    }
    // 数字区 = A 的内角 到 B 的内角；Tag 整块留在外面，不会污染角格。
    const float width = bMin.x - aMax.x;
    const float height = bMin.y - aMax.y;
    const float outerWidth = bMax.x - aMin.x;
    const float outerHeight = bMax.y - aMin.y;
    const float ratio = height > 1e-6f ? width / height : 0.f;
    if (outWidth) *outWidth = width;
    if (outHeight) *outHeight = height;
    if (outRatio) *outRatio = ratio;
    if (!(width > 1e-3f) || !(height > 1e-3f)) return false;
    // 内区必须明显小于外框，否则说明 Tag 没在数字区之外，退回外框更好。
    if (!(outerWidth > 1e-3f) || !(outerHeight > 1e-3f)) return false;
    if (width > outerWidth * 0.98f || height > outerHeight * 0.98f) return false;
    // 大范围放宽：数字区在斜视角下会被明显压缩（实测 172x83 ≈ 2.08），
    // 而每格识别前都会归一化到固定尺寸，不需要世界坐标系里的严格正方形。
    // 真正能排除错配的是上面的外框/内区关系和 Tag 编号配对，不是这里的比例。
    if (ratio < 0.3f || ratio > 3.3f) return false;

    const cv::Point2f origin = tagA[0] + aMax.x * uAxis + aMax.y * vAxis;
    quad[0] = origin;                                   // 左上
    quad[1] = origin + width * uAxis;                   // 右上
    quad[2] = origin + width * uAxis + height * vAxis;  // 右下
    quad[3] = origin + height * vAxis;                  // 左下
    return true;
}

// 诊断用：两个 Tag 都在画面里却定位失败时，报告重建出的宽高与被拒原因。
// 不含图像处理，只复算几何，便于现场区分"标签配对错/朝向错/透视过强"。
inline std::string quadRejectReason(const DetectedMarkers& markers, int idA, int idB) {
    int ia = -1, ib = -1;
    for (std::size_t i = 0; i < markers.ids.size(); ++i) {
        if (markers.ids[i] == idA) ia = static_cast<int>(i);
        if (markers.ids[i] == idB) ib = static_cast<int>(i);
    }
    if (ia < 0 || ib < 0) return "tag index lookup failed";
    const std::array<cv::Point2f, 4> a{markers.corners[static_cast<std::size_t>(ia)][0],
                                       markers.corners[static_cast<std::size_t>(ia)][1],
                                       markers.corners[static_cast<std::size_t>(ia)][2],
                                       markers.corners[static_cast<std::size_t>(ia)][3]};
    const std::array<cv::Point2f, 4> b{markers.corners[static_cast<std::size_t>(ib)][0],
                                       markers.corners[static_cast<std::size_t>(ib)][1],
                                       markers.corners[static_cast<std::size_t>(ib)][2],
                                       markers.corners[static_cast<std::size_t>(ib)][3]};
    std::array<cv::Point2f, 4> quad{};
    float w = 0.f, h = 0.f, ratio = 0.f;
    const bool ok = buildTileQuad(a, b, quad, &w, &h, &ratio);
    std::ostringstream text;
    text << (ok ? "quad ok" : "quad rejected") << " w=" << std::lround(w)
         << " h=" << std::lround(h) << " ratio=" << std::fixed << std::setprecision(2) << ratio;
    return text.str();
}

// 用一帧内已检测到的 Tag 定位指定子块并做透视矫正。
inline bool locateTile(const cv::Mat& bgr, const DetectedMarkers& markers, int tileIndex,
                       TileObservation& out, const Config& c = {}) {
    if (!c.valid() || bgr.empty() || bgr.type() != CV_8UC3) return false;
    const auto& ids = markers.ids;
    if (ids.size() != markers.corners.size()) return false;
    int first = -1, second = -1;
    for (std::size_t i = 0; i < ids.size(); ++i) {
        for (std::size_t j = i + 1; j < ids.size(); ++j) {
            if (tileIndexForTags(ids[i], ids[j]) == tileIndex) { first = static_cast<int>(i); second = static_cast<int>(j); }
            if (tileIndexForTags(ids[j], ids[i]) == tileIndex) { first = static_cast<int>(j); second = static_cast<int>(i); }
        }
    }
    if (first < 0 || second < 0) return false;
    const std::array<cv::Point2f, 4> tagA{markers.corners[static_cast<std::size_t>(first)][0],
                                          markers.corners[static_cast<std::size_t>(first)][1],
                                          markers.corners[static_cast<std::size_t>(first)][2],
                                          markers.corners[static_cast<std::size_t>(first)][3]};
    const std::array<cv::Point2f, 4> tagB{markers.corners[static_cast<std::size_t>(second)][0],
                                          markers.corners[static_cast<std::size_t>(second)][1],
                                          markers.corners[static_cast<std::size_t>(second)][2],
                                          markers.corners[static_cast<std::size_t>(second)][3]};
    std::array<cv::Point2f, 4> ordered{};
    if (!buildTileQuad(tagA, tagB, ordered)) return false;
    out.tileIndex = tileIndex; out.tagTopLeft = ids[first]; out.tagBottomRight = ids[second]; out.corners = ordered;
    std::array<cv::Point2f,4> dst{{{0,0},{static_cast<float>(c.outputSize-1),0},{static_cast<float>(c.outputSize-1),static_cast<float>(c.outputSize-1)},{0,static_cast<float>(c.outputSize-1)}}};
    const auto H = cv::getPerspectiveTransform(ordered.data(), dst.data());
    cv::warpPerspective(bgr, out.rectified, H, cv::Size(c.outputSize, c.outputSize));
    out.localized = true;
    return true;
}

// Detect the two Tag36h11 markers for one tile and warp their enclosing quadrilateral.
inline bool locateTile(const cv::Mat& bgr, int tileIndex, TileObservation& out, const Config& c = {}) {
    if (!c.valid() || bgr.empty() || bgr.type() != CV_8UC3) return false;
    return locateTile(bgr, detectTags(bgr), tileIndex, out, c);
}

// 去掉贯穿整幅图像的横竖表格线（OpenCV 常用的形态学开运算取线法）。
// 关键点：在整块矫正图上做，核长度取图像尺寸的一半，
// 这样只有贯穿整块的格线会被减掉，长度有限的数字笔画不会。
// 输入/输出都是"墨迹为 255"的二值图。
inline cv::Mat removeLongGridLines(const cv::Mat& ink, double minLengthRatio = 0.5) {
    if (ink.empty() || ink.type() != CV_8UC1) return ink;
    const int hLength = std::max(12, static_cast<int>(ink.cols * minLengthRatio));
    const int vLength = std::max(12, static_cast<int>(ink.rows * minLengthRatio));
    cv::Mat horizontal, vertical;
    const auto hKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(hLength, 1));
    const auto vKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(1, vLength));
    cv::erode(ink, horizontal, hKernel);
    cv::dilate(horizontal, horizontal, hKernel); // 只剩横线
    cv::erode(ink, vertical, vKernel);
    cv::dilate(vertical, vertical, vKernel);     // 只剩竖线
    cv::Mat out;
    cv::subtract(ink, horizontal, out);          // 减掉横线
    cv::subtract(out, vertical, out);            // 再减掉竖线
    return out;
}

// 把一整块矫正图转成"墨迹为 255"的二值图。
// removeLines 只在确认存在格线时才置 true：无格线的板子上去线会误伤，
// 例如把同一行相邻数字的笔画连成长条一并削掉，最后每格只剩细竖条。
inline cv::Mat tileInkMask(const cv::Mat& rectified, const Config& c, bool removeLines = true) {
    cv::Mat gray;
    if (rectified.channels() == 3) cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);
    else gray = rectified;
    cv::Mat binary;
    if (c.adaptiveThreshold) cv::adaptiveThreshold(gray, binary, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                                                    cv::THRESH_BINARY_INV, 31, 8);
    else cv::threshold(gray, binary, c.threshold, 255, cv::THRESH_BINARY_INV);
    return removeLines ? removeLongGridLines(binary) : binary;
}

// 从已二值化的格掩膜（墨迹 255）归一化成固定大小字形，不再重复阈值化。
inline cv::Mat normalizeGlyphFromMask(const cv::Mat& binary) {
    std::vector<cv::Point> points;
    cv::findNonZero(binary, points);
    if (points.empty()) return cv::Mat::zeros(32, 24, CV_8UC1);
    const cv::Rect box = cv::boundingRect(points);
    cv::Mat glyph = binary(box).clone();
    const int targetW = 20, targetH = 28;
    const double scale = std::min(targetW / static_cast<double>(glyph.cols), targetH / static_cast<double>(glyph.rows));
    cv::Mat resized;
    cv::resize(glyph, resized, cv::Size(std::max(1, cvRound(glyph.cols * scale)), std::max(1, cvRound(glyph.rows * scale))), 0, 0, cv::INTER_AREA);
    cv::Mat canvas = cv::Mat::zeros(32, 24, CV_8UC1);
    resized.copyTo(canvas(cv::Rect((24-resized.cols)/2, (32-resized.rows)/2, resized.cols, resized.rows)));
    return canvas;
}

// 将格子转成固定大小的前景掩膜，并去掉周围空白，使数字大小差异较小。
inline cv::Mat normalizeGlyph(const cv::Mat& cell, const Config& c) {
    cv::Mat gray, binary;
    if (cell.channels() == 3) cv::cvtColor(cell, gray, cv::COLOR_BGR2GRAY);
    else gray = cell.clone();
    if (c.adaptiveThreshold) cv::adaptiveThreshold(gray, binary, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                                                    cv::THRESH_BINARY_INV, 31, 8);
    else cv::threshold(gray, binary, c.threshold, 255, cv::THRESH_BINARY_INV);
    // 先抹掉贴边的墨迹（格线、Tag 黑边），否则空白格也会被当成有数字。
    if (c.borderTrimRatio > 0) {
        const int bandX = cvRound(binary.cols * c.borderTrimRatio);
        const int bandY = cvRound(binary.rows * c.borderTrimRatio);
        if (bandX > 0 && bandY > 0 && 2 * bandX < binary.cols && 2 * bandY < binary.rows) {
            binary(cv::Rect(0, 0, binary.cols, bandY)).setTo(0);
            binary(cv::Rect(0, binary.rows - bandY, binary.cols, bandY)).setTo(0);
            binary(cv::Rect(0, 0, bandX, binary.rows)).setTo(0);
            binary(cv::Rect(binary.cols - bandX, 0, bandX, binary.rows)).setTo(0);
        }
    }
    return normalizeGlyphFromMask(binary);
}

// 为 1 到 6 分别生成归一化字形模板。可以在配置中更改字体、字号和笔画。
inline std::array<std::vector<cv::Mat>, 7> makeDigitTemplates(const Config& c = {}) {
    std::array<std::vector<cv::Mat>, 7> templates;
    for (int digit = 0; digit <= 6; ++digit) templates[digit] = {};
    for (int digit = 1; digit <= 6; ++digit) {
        for (const double scale : {c.templateScale * 0.9, c.templateScale, c.templateScale * 1.1}) {
            for (const int thickness : {std::max(1, c.templateThickness - 1), c.templateThickness, c.templateThickness + 1}) {
                cv::Mat canvas(64, 48, CV_8UC1, cv::Scalar(255));
                const std::string text(1, static_cast<char>('0' + digit));
                int baseline = 0;
                const cv::Size size = cv::getTextSize(text, c.templateFont, scale, thickness, &baseline);
                cv::putText(canvas, text, cv::Point((canvas.cols-size.width)/2, (canvas.rows+size.height)/2),
                            c.templateFont, scale, cv::Scalar(0), thickness, cv::LINE_AA);
                templates[digit].push_back(normalizeGlyph(canvas, c));
            }
        }
    }
    return templates;
}

// 用归一化字形做空白判断和 1..6 模板匹配，识别失败返回 255。
// 抽成公共函数，使"直接阈值化"和"先去掉格线"两条路径共用同一套判定。
inline std::uint8_t classifyGlyph(const cv::Mat& glyph, const Config& c,
                                  const std::array<std::vector<cv::Mat>,7>& templates, double& confidence) {
    confidence = 0;
    if (glyph.empty()) return 255;
    const double inkRatio = cv::countNonZero(glyph) / static_cast<double>(glyph.total());
    if (inkRatio < c.blankInkRatio) { confidence = 1.0; return 0; }
    std::array<std::pair<double,int>,6> scores{};
    for (int digit = 1; digit <= 6; ++digit) {
        double best = -1;
        for (const auto& templ : templates[digit]) {
            cv::Mat diff;
            cv::absdiff(glyph, templ, diff);
            best = std::max(best, 1.0 - cv::countNonZero(diff) / static_cast<double>(glyph.total()));
        }
        scores[digit-1] = {best, digit};
    }
    std::sort(scores.begin(), scores.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    confidence = std::clamp(scores[0].first, 0.0, 1.0);
    if (scores[0].first < c.minTemplateScore || scores[0].first - scores[1].first < c.minScoreMargin) return 255;
    return static_cast<std::uint8_t>(scores[0].second);
}

// 对一个格子做空白判断，再与 1..6 模板匹配；低分或候选差异太小时返回 0/低置信度。
inline std::uint8_t recognizeCell(const cv::Mat& bgrCell, const Config& c,
                                  const std::array<std::vector<cv::Mat>,7>& templates, double& confidence) {
    confidence = 0;
    return classifyGlyph(normalizeGlyph(bgrCell, c), c, templates, confidence);
}

// 从"已去掉格线"的格掩膜识别单格；掩膜中墨迹为 255。
inline std::uint8_t recognizeCellMask(const cv::Mat& cellMask, const Config& c,
                                      const std::array<std::vector<cv::Mat>,7>& templates, double& confidence) {
    confidence = 0;
    return classifyGlyph(normalizeGlyphFromMask(cellMask), c, templates, confidence);
}

// 在矫正后的子块里找 3×3 网格的实际范围。
// Tag 外接框可能比格子区域大（Tag 印在棋盘四角外侧或带白边），
// 直接三等分外接框会把 Tag 黑块和边距切进格子。
// 这里用形态学长核开运算提取"贯穿整幅的横线/竖线"，取其外接框作为网格。
// 格线又细又长，Tag 是紧凑方块，两者能被长度核可靠分开；
// 这比按行/列暗像素比例找峰值更耐受透视矫正后的细线变灰。
// 返回 false 表示没找到可信网格，调用方应退回"按外接框三等分"。
inline bool detectGridRect(const cv::Mat& rectified, cv::Rect& grid) {
    if (rectified.empty()) return false;
    cv::Mat gray;
    if (rectified.channels() == 3) cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);
    else gray = rectified;
    if (gray.cols < 30 || gray.rows < 30) return false;
    cv::Mat ink;
    cv::adaptiveThreshold(gray, ink, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, cv::THRESH_BINARY_INV, 31, 8);

    const int width = ink.cols, height = ink.rows;
    // 核长取半幅：只有贯穿大半幅的线才算格线，数字笔画远达不到这个长度。
    const auto hKernel = cv::getStructuringElement(cv::MORPH_RECT,
        cv::Size(std::max(12, width / 2), 1));
    const auto vKernel = cv::getStructuringElement(cv::MORPH_RECT,
        cv::Size(1, std::max(12, height / 2)));
    cv::Mat horizontal, vertical;
    cv::erode(ink, horizontal, hKernel);
    cv::dilate(horizontal, horizontal, hKernel);
    cv::erode(ink, vertical, vKernel);
    cv::dilate(vertical, vertical, vKernel);
    cv::Mat lines;
    cv::bitwise_or(horizontal, vertical, lines);

    std::vector<cv::Point> points;
    cv::findNonZero(lines, points);
    if (points.empty()) return false;
    const cv::Rect box = cv::boundingRect(points);
    // 网格必须覆盖画面的主要部分，否则宁可当作没找到。
    if (box.width < width * 0.45f || box.height < height * 0.45f) return false;
    if (box.width > width || box.height > height) return false;
    grid = box;
    return true;
}

// 按检测到的网格范围裁剪单个格子；grid 无效时按整块三等分。
inline cv::Mat cropCellIn(const cv::Mat& rectified, const cv::Rect& grid, int row, int col, const Config& c) {
    const cv::Rect area = grid.width > 0 && grid.height > 0 ? grid : cv::Rect(0, 0, rectified.cols, rectified.rows);
    const int cellW = area.width / 3, cellH = area.height / 3;
    const int m = std::max(1, std::min(c.cellMargin, std::min(cellW, cellH) / 4));
    const int x = area.x + col * cellW + m;
    const int y = area.y + row * cellH + m;
    const int w = std::max(1, cellW - 2 * m), h = std::max(1, cellH - 2 * m);
    return rectified(cv::Rect(x, y, w, h)).clone();
}

inline cv::Mat cropCell(const cv::Mat& rectified, int row, int col, const Config& c) {
    return cropCellIn(rectified, cv::Rect(), row, col, c);
}

// 用默认模板库识别单格；0 表示空格或低置信度，需查看 confidence 区分。
inline std::uint8_t recognizeCell(const cv::Mat& bgrCell, const Config& c = {}) {
    const auto templates = makeDigitTemplates(c);
    double confidence = 0;
    return recognizeCell(bgrCell, c, templates, confidence);
}

inline bool recognizeGrid(TileObservation& tile, const Config& c = {},
                          const std::function<std::uint8_t(const cv::Mat&, int, int)>& recognizer = {}) {
    if (!tile.localized || tile.rectified.empty()) return false;
    int good = 0;
    const auto templates = makeDigitTemplates(c);
    cv::Rect grid;
    const bool haveGrid = detectGridRect(tile.rectified, grid);
    // 走内置识别时，先在整块矫正图上去掉贯穿的格线，再按格切掩膜。
    // 只有真的检测到格线才去线：无格线的板子上强出去线会把相邻数字的笔画
    // 连成长条削掉，反而让每格只剩细竖条。
    const cv::Mat ink = recognizer ? cv::Mat() : tileInkMask(tile.rectified, c, haveGrid);
    const bool useMask = !recognizer && !ink.empty();
    for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) {
        const int index = r * 3 + col;
        double score = 0;
        std::uint8_t value = 255;
        if (recognizer) {
            const auto cell = haveGrid ? cropCellIn(tile.rectified, grid, r, col, c)
                                       : cropCell(tile.rectified, r, col, c);
            value = recognizer(cell, r, col);
        } else if (useMask) {
            const auto cellMask = haveGrid ? cropCellIn(ink, grid, r, col, c)
                                           : cropCell(ink, r, col, c);
            value = recognizeCellMask(cellMask, c, templates, score);
        } else {
            const auto cell = haveGrid ? cropCellIn(tile.rectified, grid, r, col, c)
                                       : cropCell(tile.rectified, r, col, c);
            value = recognizeCell(cell, c, templates, score);
        }
        tile.cells[index] = value <= 6 ? value : 0;
        tile.recognized[index] = value != 255;
        tile.cellConfidence[index] = recognizer ? (value <= 6 ? 1.0 : 0.0) : score;
        good += tile.recognized[index];
    }
    tile.confidence = good / 9.0;
    tile.recognizedAll = good == 9;
    return tile.recognizedAll;
}

inline bool mergeTiles(const std::array<TileObservation,4>& tiles, Grid6& full) {
    full.fill(0);
    for (int tile = 0; tile < 4; ++tile) {
        if (tiles[tile].tileIndex != tile || !tiles[tile].recognizedAll) return false;
        const int baseRow = tile >= 2 ? 3 : 0;
        const int baseCol = tile % 2 == 1 ? 3 : 0;
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) full[(baseRow+r)*6 + baseCol+c] = tiles[tile].cells[r*3+c];
    }
    return true;
}

inline bool validPlacement(const Grid6& g, int pos, int value) {
    const int r = pos / 6, c = pos % 6;
    for (int i = 0; i < 6; ++i) if (g[r*6+i] == value || g[i*6+c] == value) return false;
    const int br = (r / 2) * 2, bc = (c / 3) * 3;
    for (int y = br; y < br+2; ++y) for (int x = bc; x < bc+3; ++x) if (g[y*6+x] == value) return false;
    return true;
}

inline bool solve(Grid6& grid) {
    int best = -1, choices = 7;
    for (int p = 0; p < 36; ++p) if (grid[p] == 0) {
        int count = 0; for (int v = 1; v <= 6; ++v) if (validPlacement(grid, p, v)) ++count;
        if (count < choices) { choices = count; best = p; }
    }
    if (best < 0) return true;
    for (int v = 1; v <= 6; ++v) if (validPlacement(grid, best, v)) { grid[best] = static_cast<std::uint8_t>(v); if (solve(grid)) return true; }
    grid[best] = 0; return false;
}

} // namespace sudoku
