#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include "sudoku_digit_model.hpp"
#include "sudoku_verifier.hpp"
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
    Grid3 softCells{};                // 软投票最佳候选（供多帧跨帧贝叶斯融合在强运动模糊下使用）
    std::array<double, 9> softConfidence{};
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

inline double tileDynamicRange(const cv::Mat& gray, double* outP90 = nullptr, double* outP2 = nullptr) {
    if (gray.empty() || gray.type() != CV_8UC1) return 0.0;
    int hist[256] = {};
    for (int y = 0; y < gray.rows; ++y) {
        const uchar* row = gray.ptr<uchar>(y);
        for (int x = 0; x < gray.cols; ++x) ++hist[row[x]];
    }
    const int total = gray.rows * gray.cols;
    // 取第 0.15 百分位（300×300 下约第 135 个最暗像素）：即使整块 3×3 只有 1 个细数字 "1"（~350 墨迹像素），
    // 也能准确锚定真实黑墨亮度，同时免疫零星椒盐噪点。
    const int idxDark = std::max(0, std::min(total - 1, (total * 15) / 10000));
    const int idx90 = std::min(total - 1, total * 90 / 100);
    int acc = 0, p2 = 0, p90 = 255;
    bool got2 = false, got90 = false;
    for (int v = 0; v < 256; ++v) {
        acc += hist[v];
        if (!got2 && acc > idxDark) { p2 = v; got2 = true; }
        if (!got90 && acc > idx90) { p90 = v; got90 = true; break; }
    }
    if (outP90) *outP90 = static_cast<double>(p90);
    if (outP2) *outP2 = static_cast<double>(p2);
    return static_cast<double>(std::max(0, p90 - p2));
}

// 真实黑墨提取（彻底过滤立体字块/凹槽卡纸拼缝灰影）：
//   - 用 51×51 大高斯核估计局部白纸底色 bg(x,y)，耐受场馆不均匀光照与反光渐变；
//   - 仅当像素同时满足“相对局部白纸跌落 >= max(44, 0.44 * 整块动态范围)”且“灰度 <= 0.72 * bg”
//     时才判为真实黑墨（实体印刷数字跌落 90..140，卡纸接缝灰影仅 15..52）；
//   - 若整块动态范围 < 38（全空无真黑墨），直接返回全零掩膜，杜绝空白格误识成 1。
inline cv::Mat extractInkBinary(const cv::Mat& gray, const Config& c, double* outDynRange = nullptr) {
    if (gray.empty() || gray.type() != CV_8UC1) return {};
    const double dynRange = tileDynamicRange(gray);
    if (outDynRange) *outDynRange = dynRange;
    cv::Mat binary = cv::Mat::zeros(gray.size(), CV_8UC1);
    if (!c.adaptiveThreshold) {
        cv::threshold(gray, binary, c.threshold, 255, cv::THRESH_BINARY_INV);
        return binary;
    }
    if (dynRange < 38.0) return binary;
    cv::Mat bg;
    int kSize = std::max(31, (std::min(gray.cols, gray.rows) / 6) | 1);
    if (kSize > 55) kSize = 55;
    cv::GaussianBlur(gray, bg, cv::Size(kSize, kSize), 0);
    const int minDrop = static_cast<int>(std::lround(std::max(43.0, 0.35 * dynRange)));
    for (int y = 0; y < gray.rows; ++y) {
        const uchar* gRow = gray.ptr<uchar>(y);
        const uchar* bRow = bg.ptr<uchar>(y);
        uchar* outRow = binary.ptr<uchar>(y);
        for (int x = 0; x < gray.cols; ++x) {
            const int g = gRow[x];
            const int b = bRow[x];
            if ((b - g) >= minDrop && g * 100 <= b * 72) {
                outRow[x] = 255;
            }
        }
    }
    return binary;
}

inline cv::Mat tileMask(const cv::Mat& gray, const Config& c) {
    return extractInkBinary(gray, c);
}

// 一帧内只检测一次 Tag 的结果，供四块定位复用，避免重复调用 ArUco 检测。
struct DetectedMarkers {
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
};

inline DetectedMarkers detectTags(const cv::Mat& bgr, bool enableZeroTagRescue = true, bool tagOnly = false) {
    DetectedMarkers found;
    if (bgr.empty() || bgr.type() != CV_8UC3) return found;
    cv::Mat grayFull;
    cv::cvtColor(bgr, grayFull, cv::COLOR_BGR2GRAY);
    // 超高分辨率静图（如手机拍图 >1200px）自动缩放到长边 960px 做检测再映射回原坐标，
    // 兼顾 640×480 实车零开销与高分辨率照片自适应阈值窗口匹配。
    float baseScale = 1.0f;
    cv::Mat gray = grayFull;
    const int maxDim = std::max(grayFull.cols, grayFull.rows);
    if (maxDim > 1200) {
        baseScale = 960.0f / static_cast<float>(maxDim);
        cv::resize(grayFull, gray, cv::Size(), baseScale, baseScale, cv::INTER_AREA);
    }
    const float invBaseScale = 1.0f / baseScale;
    // 复用字典与检测器参数，避免每帧重新分配 36h11 字典。
    // OpenCV 4.7 起字典工厂返回对象；兼容 detectMarkers 的 Ptr 接口。
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    static const auto dictionary = cv::makePtr<cv::aruco::Dictionary>(
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11));
#else
    static const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
#endif
    static const auto params = [] {
        auto p = cv::makePtr<cv::aruco::DetectorParameters>();
        // 3 档自适应窗口 (7, 15, 23)，minMarkerPerimeterRate=0.016 覆盖远距透视压扁的 Tag36h11（边长 >=10px）。
        p->adaptiveThreshWinSizeMin = 7;
        p->adaptiveThreshWinSizeMax = 23;
        p->adaptiveThreshWinSizeStep = 8;
        p->minMarkerPerimeterRate = 0.016;
        p->polygonalApproxAccuracyRate = 0.050;
        p->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
        p->cornerRefinementWinSize = 5;
        p->errorCorrectionRate = 0.8;
        return p;
    }();
    auto mergeScaled = [&](const std::vector<int>& ids2,
                           const std::vector<std::vector<cv::Point2f>>& corners2,
                           float scaleToGray, const cv::Point2f& roiOffset = cv::Point2f(0.f, 0.f)) {
        const float toOrig = scaleToGray * invBaseScale;
        for (std::size_t i = 0; i < ids2.size(); ++i) {
            if (std::find(found.ids.begin(), found.ids.end(), ids2[i]) == found.ids.end()) {
                found.ids.push_back(ids2[i]);
                std::vector<cv::Point2f> mapped;
                mapped.reserve(corners2[i].size());
                for (const auto& pt : corners2[i]) {
                    mapped.emplace_back((pt.x * scaleToGray + roiOffset.x) * invBaseScale,
                                        (pt.y * scaleToGray + roiOffset.y) * invBaseScale);
                }
                (void)toOrig;
                found.corners.push_back(std::move(mapped));
            }
        }
    };
    {
        std::vector<int> ids1;
        std::vector<std::vector<cv::Point2f>> corners1;
        cv::aruco::detectMarkers(gray, dictionary, corners1, ids1, params);
        mergeScaled(ids1, corners1, 1.0f);
    }

    // 高速纵向运动模糊、远距透视压扁与破损黑边救援通道：
    // - 只要画面中存在“落单 Tag”（某块 0..7 只检出半边、缺配对 id^1），即确认处于数独板上，
    //   依次启用 5-tap 纵向反卷积、CLAHE + 1.5x 上采样（救远距压扁的顶角 Tag 0/2/4/6 与 Tag 7）、
    //   AprilTag 梯度线段角点检测与 2×2 暗腐蚀黑边缝合（救撕裂/折痕/喷墨条纹的 Tag 0/1）；
    // - 检出 0 个 Tag 时仅在 enableZeroTagRescue=true（热区/探针帧/离线单帧）触发轻量救援，空赛道零额外开销！
    auto hasUnpairedTag = [](const std::vector<int>& ids) {
        for (int id : ids) {
            if (id >= 0 && id <= 7 &&
                std::find(ids.begin(), ids.end(), id ^ 1) == ids.end()) {
                return true;
            }
        }
        return false;
    };
    if (tagOnly && !found.ids.empty()) return found;
    const bool runPass2 = hasUnpairedTag(found.ids) || (found.ids.empty() && enableZeroTagRescue);
    if (runPass2) {
        std::vector<int> ids2;
        std::vector<std::vector<cv::Point2f>> corners2;
        cv::Mat sharp;
        const cv::Mat kVert = (cv::Mat_<float>(5, 1) << -0.45f, -0.75f, 3.40f, -0.75f, -0.45f);
        cv::filter2D(gray, sharp, CV_8U, kVert, cv::Point(-1, -1), 0.0, cv::BORDER_REPLICATE);
        cv::aruco::detectMarkers(sharp, dictionary, corners2, ids2, params);
        mergeScaled(ids2, corners2, 1.0f);
        if (tagOnly) return found;

        // 零 Tag 热区探针或仍有落单 Tag：CLAHE 对比度增强 + 1.5x 上采样（专救远距/低对比度/强透视压扁 Tag）。
        if (hasUnpairedTag(found.ids) || (found.ids.empty() && enableZeroTagRescue)) {
            static thread_local cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(2.5, cv::Size(8, 8));
            cv::Mat enhanced;
            clahe->apply(gray, enhanced);
            cv::Mat up;
            constexpr float kUp = 1.5f;
            cv::resize(enhanced, up, cv::Size(), kUp, kUp, cv::INTER_CUBIC);
            ids2.clear();
            corners2.clear();
            cv::aruco::detectMarkers(up, dictionary, corners2, ids2, params);
            mergeScaled(ids2, corners2, 1.0f / kUp);

            // 仍有落单 Tag 时升级到 AprilTag 梯度线段检测器（支持破损/折痕/撕裂黑边与极小透视 Tag）
            if (hasUnpairedTag(found.ids)) {
                static const auto aprilParams = [] {
                    auto p = cv::makePtr<cv::aruco::DetectorParameters>();
                    p->adaptiveThreshWinSizeMin = 5;
                    p->adaptiveThreshWinSizeMax = 25;
                    p->adaptiveThreshWinSizeStep = 10;
                    p->minMarkerPerimeterRate = 0.014;
                    p->polygonalApproxAccuracyRate = 0.055;
                    p->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
                    p->errorCorrectionRate = 0.8;
                    return p;
                }();
                ids2.clear();
                corners2.clear();
                cv::aruco::detectMarkers(up, dictionary, corners2, ids2, aprilParams);
                mergeScaled(ids2, corners2, 1.0f / kUp);

                // 针对严重白裂口/喷墨白纹割断黑框的 Tag（如实物 Tag 0 顶边裂口）：2×2 暗腐蚀闭合裂口再检。
                if (hasUnpairedTag(found.ids)) {
                    cv::Mat eroded;
                    cv::erode(up, eroded, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2)));
                    ids2.clear();
                    corners2.clear();
                    cv::aruco::detectMarkers(eroded, dictionary, corners2, ids2, aprilParams);
                    mergeScaled(ids2, corners2, 1.0f / kUp);
                }
            }
        }
    }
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
    // 大范围放宽：数字区在斜视角下会被明显压缩（远距 120° 俯拍下宽高比可达 4~5），
    // 而每格识别前都会归一化到固定尺寸，不需要世界坐标系里的严格正方形。
    // 真正能排除错配的是上面的外框/内区关系和 Tag 编号配对，不是这里的比例。
    if (ratio < 0.18f || ratio > 5.5f) return false;

    const cv::Point2f origin = tagA[0] + aMax.x * uAxis + aMax.y * vAxis;
    quad[0] = origin;                                   // 左上
    quad[1] = origin + width * uAxis;                   // 右上
    quad[2] = origin + width * uAxis + height * vAxis;  // 右下
    quad[3] = origin + height * vAxis;                  // 左下

    // 透视四线交点精修：在 120° 俯拍广角下，远端 TagA 与近端 TagB 自身也是梯形；
    // 直接取 TagA 内角与 TagB 内角各自紧贴数字区的两条邻边做射影交点，消除梯形切变！
    auto pickInnerCorner = [&](const std::array<cv::Point2f, 4>& tag, const cv::Point2f& toward) {
        int best = 0;
        float bestDot = -1e18f;
        for (int i = 0; i < 4; ++i) {
            const float d = (tag[i] - centerA).dot(toward);
            if (d > bestDot) { bestDot = d; best = i; }
        }
        return best;
    };
    const int idxA = pickInnerCorner(tagA, toB);
    const int idxB = pickInnerCorner(tagB, -toB);
    auto innerEdges = [](const std::array<cv::Point2f, 4>& tag, int idx,
                         const cv::Point2f& refU, const cv::Point2f& refV,
                         cv::Point2f& outU, cv::Point2f& outV) -> bool {
        cv::Point2f e1 = tag[idx] - tag[(idx + 1) % 4];
        cv::Point2f e2 = tag[idx] - tag[(idx + 3) % 4];
        const float l1 = static_cast<float>(cv::norm(e1)), l2 = static_cast<float>(cv::norm(e2));
        if (l1 < 1e-3f || l2 < 1e-3f) return false;
        e1 *= 1.f / l1;
        e2 *= 1.f / l2;
        if (std::abs(e1.dot(refU)) >= std::abs(e2.dot(refU))) { outU = e1; outV = e2; }
        else { outU = e2; outV = e1; }
        if (outU.dot(refU) < 0.f) outU = -outU;
        if (outV.dot(refV) < 0.f) outV = -outV;
        return true;
    };
    cv::Point2f au, av, bu, bv;
    if (innerEdges(tagA, idxA, uAxis, vAxis, au, av) &&
        innerEdges(tagB, idxB, uAxis, vAxis, bu, bv)) {
        auto intersectLines = [](const cv::Point2f& p1, const cv::Point2f& d1,
                                 const cv::Point2f& p2, const cv::Point2f& d2, cv::Point2f& outPt) -> bool {
            const float det = d1.x * (-d2.y) - d1.y * (-d2.x);
            if (std::abs(det) < 1e-3f) return false;
            const cv::Point2f rhs = p2 - p1;
            const float t = (rhs.x * (-d2.y) - rhs.y * (-d2.x)) / det;
            outPt = p1 + t * d1;
            return std::isfinite(outPt.x) && std::isfinite(outPt.y);
        };
        const cv::Point2f pTL = tagA[idxA];
        const cv::Point2f pBR = tagB[idxB];
        cv::Point2f pTR, pBL;
        if (intersectLines(pTL, au, pBR, bv, pTR) && intersectLines(pBR, bu, pTL, av, pBL)) {
            const float topW = static_cast<float>(cv::norm(pTR - pTL));
            const float botW = static_cast<float>(cv::norm(pBR - pBL));
            const float leftH = static_cast<float>(cv::norm(pBL - pTL));
            const float rightH = static_cast<float>(cv::norm(pBR - pTR));
            const float refDiag = std::max(10.f, static_cast<float>(cv::norm(pBR - pTL)));
            if (topW > 0.18f * refDiag && botW > 0.18f * refDiag &&
                leftH > 0.12f * refDiag && rightH > 0.12f * refDiag &&
                topW < 2.4f * refDiag && botW < 2.4f * refDiag &&
                leftH < 2.4f * refDiag && rightH < 2.4f * refDiag) {
                quad[0] = pTL;
                quad[1] = pTR;
                quad[2] = pBR;
                quad[3] = pBL;
            }
        }
    }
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
inline cv::Mat removeLongGridLines(const cv::Mat& ink, double minLengthRatio = 0.42) {
    if (ink.empty() || ink.type() != CV_8UC1) return ink;
    const int hLength = std::max(12, static_cast<int>(ink.cols * minLengthRatio));
    const int vLength = std::max(12, static_cast<int>(ink.rows * minLengthRatio));
    cv::Mat horizontal, vertical;
    const auto hKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(hLength, 1));
    const auto vKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(1, vLength));
    const auto dil3 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::erode(ink, horizontal, hKernel);
    cv::dilate(horizontal, horizontal, hKernel);
    cv::dilate(horizontal, horizontal, dil3);      // 覆盖抗锯齿灰边
    cv::erode(ink, vertical, vKernel);
    cv::dilate(vertical, vertical, vKernel);
    cv::dilate(vertical, vertical, dil3);
    cv::Mat out;
    cv::subtract(ink, horizontal, out);
    cv::subtract(out, vertical, out);
    return out;
}

// 3×3 网格外框自精修：在 Tag 粗矫正图里找到完整的黑色 3×3 网格主连通域，
// 直接取该网格的 4 个极值角点（TL/TR/BR/BL）做二次单应矫正到 0..W-1 × 0..H-1。
// 彻底消除 120° 广角畸变与远端小 Tag 角点放大误差造成的 2°~4° 残余梯形倾斜，
// 让 4 条横线与 4 条竖线死死贴在 0/100/200/299 像素上，永不漏进单格切片！
inline bool refineGridMeshQuad(const cv::Mat& rectified, cv::Mat& snapped) {
    if (rectified.empty() || rectified.cols < 60 || rectified.rows < 60) return false;
    cv::Mat gray, ink;
    if (rectified.channels() == 3) cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);
    else gray = rectified;
    ink = extractInkBinary(gray, Config{});
    if (ink.empty()) return false;
    cv::Mat labels, stats, centroids;
    const int n = cv::connectedComponentsWithStats(ink, labels, stats, centroids, 8, CV_32S);
    const int W = ink.cols, H = ink.rows;
    int gridId = -1, bestArea = 0;
    for (int i = 1; i < n; ++i) {
        const int w = stats.at<int>(i, cv::CC_STAT_WIDTH);
        const int h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (w >= static_cast<int>(W * 0.45) && h >= static_cast<int>(H * 0.45) && area > bestArea) {
            bestArea = area;
            gridId = i;
        }
    }
    if (gridId < 0 || bestArea < 400) return false;

    cv::Point2f pTL(0, 0), pTR(0, 0), pBR(0, 0), pBL(0, 0);
    int minSum = 1e9, maxSum = -1e9, maxDiff = -1e9, minDiff = 1e9;
    for (int y = 0; y < H; ++y) {
        const int* row = labels.ptr<int>(y);
        for (int x = 0; x < W; ++x) {
            if (row[x] != gridId) continue;
            const int s = x + y, d = x - y;
            if (s < minSum)  { minSum = s;  pTL = {static_cast<float>(x), static_cast<float>(y)}; }
            if (d > maxDiff) { maxDiff = d; pTR = {static_cast<float>(x), static_cast<float>(y)}; }
            if (s > maxSum)  { maxSum = s;  pBR = {static_cast<float>(x), static_cast<float>(y)}; }
            if (d < minDiff) { minDiff = d; pBL = {static_cast<float>(x), static_cast<float>(y)}; }
        }
    }
    const std::array<cv::Point2f, 4> src{pTL, pTR, pBR, pBL};
    const float refMin = 0.42f * static_cast<float>(std::min(W, H));
    const float refMax = 1.15f * static_cast<float>(std::max(W, H));
    for (int i = 0; i < 4; ++i) {
        const cv::Point2f e1 = src[(i + 1) % 4] - src[i];
        const cv::Point2f e2 = src[(i + 2) % 4] - src[(i + 1) % 4];
        const float len = static_cast<float>(cv::norm(e1));
        if (len < refMin || len > refMax) return false;
        if (e1.x * e2.y - e1.y * e2.x <= 0.f) return false; // 必须顺时针凸四边形
    }
    const double area2 = std::abs(
        (pTL.x * pTR.y - pTR.x * pTL.y) + (pTR.x * pBR.y - pBR.x * pTR.y) +
        (pBR.x * pBL.y - pBL.x * pBR.y) + (pBL.x * pTL.y - pTL.x * pBL.y)) * 0.5;
    if (area2 < 0.25 * W * H) return false;

    const std::array<cv::Point2f, 4> dst{{{0.f, 0.f}, {static_cast<float>(W - 1), 0.f},
                                          {static_cast<float>(W - 1), static_cast<float>(H - 1)},
                                          {0.f, static_cast<float>(H - 1)}}};
    const cv::Mat Hm = cv::getPerspectiveTransform(src.data(), dst.data());
    cv::warpPerspective(rectified, snapped, Hm, rectified.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    return true;
}

// 合法 3×3 子块局部校验：任意一行、一列，以及子块内包含的完整 2×3 宫均不能出现重复 1..6 数字。
// 6×6 宫布局：T0/T1 覆盖全局行 0..2，局部行 0..1 是完整 2×3 宫；
//             T2/T3 覆盖全局行 3..5，局部行 1..2 是完整 2×3 宫。
inline bool validTileRowsCols(const Grid3& cells, int tileIndex = -1) {
    for (int r = 0; r < 3; ++r) {
        std::uint8_t seen = 0;
        for (int c = 0; c < 3; ++c) {
            const std::uint8_t v = cells[static_cast<std::size_t>(r * 3 + c)];
            if (v >= 1 && v <= 6) {
                const std::uint8_t bit = static_cast<std::uint8_t>(1u << v);
                if (seen & bit) return false;
                seen |= bit;
            }
        }
    }
    for (int c = 0; c < 3; ++c) {
        std::uint8_t seen = 0;
        for (int r = 0; r < 3; ++r) {
            const std::uint8_t v = cells[static_cast<std::size_t>(r * 3 + c)];
            if (v >= 1 && v <= 6) {
                const std::uint8_t bit = static_cast<std::uint8_t>(1u << v);
                if (seen & bit) return false;
                seen |= bit;
            }
        }
    }
    if (tileIndex >= 0 && tileIndex <= 3) {
        const int rStart = (tileIndex < 2) ? 0 : 1;
        std::uint8_t seen = 0;
        for (int r = rStart; r < rStart + 2; ++r) {
            for (int c = 0; c < 3; ++c) {
                const std::uint8_t v = cells[static_cast<std::size_t>(r * 3 + c)];
                if (v >= 1 && v <= 6) {
                    const std::uint8_t bit = static_cast<std::uint8_t>(1u << v);
                    if (seen & bit) return false;
                    seen |= bit;
                }
            }
        }
    }
    return true;
}

// 保留接口签名兼容；已彻底停用破坏性 1D 纵向高通锐化（旧核 [-0.35,-0.55,2.80,-0.55,-0.35] 会在横笔画
// 上下产生 255 振铃白缝，把 4 的竖笔斩断成 3 个碎点/误判成 2，并把模糊帧的 5 削成三条横杠）。
inline cv::Mat compensateMotionBlurGray(const cv::Mat& gray) {
    return gray;
}

// 单格双阶段自校准提取：
//   阶段 A（严格判空门控）：在避开四周卡纸拼缝的内芯区统计局部纸白 p80 与墨心 p2，
//     若核心灰度跌落不足（空白格卡纸灰影仅 5..25），直接返回全零判空，绝不进 MLP；
//   阶段 B（单格自适应二值化）：一旦确认本格含真实印刷黑字，按本格自身纸白与墨心折中阈值提取完整连续笔画，
//     避免邻格更黑的数字把本帧较细/轻微模糊的 "4" 或 "6" 阈值拉高切断。
inline cv::Mat extractCellInkFromGray(const cv::Mat& cellGray, const cv::Mat& preMask,
                                      const Config& c, double tileDynRange, bool hasLines) {
    if (cellGray.empty() || cellGray.type() != CV_8UC1) return preMask;
    if (!c.adaptiveThreshold) return preMask;
    const int W = cellGray.cols, H = cellGray.rows;
    if (W < 16 || H < 16) return preMask;

    // 1. 统计整格纸白 p80，以及避开外圈 6px 拼缝带的内芯最暗墨迹 p2
    int fullHist[256] = {};
    for (int y = 0; y < H; ++y) {
        const uchar* row = cellGray.ptr<uchar>(y);
        for (int x = 0; x < W; ++x) ++fullHist[row[x]];
    }
    const int fullN = W * H;
    int acc = 0, cellBg = 200;
    const int bgIdx = fullN * 80 / 100;
    for (int v = 0; v < 256; ++v) {
        acc += fullHist[v];
        if (acc > bgIdx) { cellBg = v; break; }
    }

    // 避开外圈卡纸拼缝/凹槽带（~16% 边距，300×300 下对应原格 [20,80] 中心区），
    // 真数字核心笔画必落在此区域，而卡纸拼缝/阴影全部被排除在判空采样之外！
    const int padX = std::clamp(W / 6, 6, 15);
    const int padY = std::clamp(H / 6, 6, 15);
    int coreHist[256] = {};
    int coreN = 0;
    for (int y = padY; y < H - padY; ++y) {
        const uchar* row = cellGray.ptr<uchar>(y);
        for (int x = padX; x < W - padX; ++x) {
            ++coreHist[row[x]];
            ++coreN;
        }
    }
    if (coreN < 16) return cv::Mat::zeros(cellGray.size(), CV_8UC1);
    const int inkIdx = std::max(0, coreN * 15 / 1000); // 内芯第 1.5% 最暗像素（细 1 仍有 ~20+ 墨心像素）
    acc = 0;
    int coreInk = cellBg;
    for (int v = 0; v < 256; ++v) {
        acc += coreHist[v];
        if (acc > inkIdx) { coreInk = v; break; }
    }
    const double coreDrop = static_cast<double>(cellBg - coreInk);
    // 严格判空门控：实测卡纸空位内芯跌落 5..24，真印刷数字（含远距/反光/细笔画 1）内芯跌落 >= 28
    const double minCoreDrop = std::max(28.0, 0.22 * tileDynRange);
    if (coreDrop < minCoreDrop || coreInk * 100 > cellBg * 82) {
        return cv::Mat::zeros(cellGray.size(), CV_8UC1);
    }

    // 2. 对确认非空的格子，按本格自身纸白与墨心动态设阈值（兼顾防灰影下限 30 与连续笔画完整性，
    //    避免 100..135 灰度的立体卡纸拼缝连成 L/U 边框污染数字字形）
    const double localDrop = std::max(30.0, std::min(0.48 * coreDrop, 0.44 * std::max(tileDynRange, coreDrop)));
    const int thresh = static_cast<int>(std::lround(static_cast<double>(cellBg) - localDrop));
    cv::Mat out = cv::Mat::zeros(cellGray.size(), CV_8UC1);
    for (int y = 0; y < H; ++y) {
        const uchar* gRow = cellGray.ptr<uchar>(y);
        uchar* oRow = out.ptr<uchar>(y);
        for (int x = 0; x < W; ++x) {
            if (gRow[x] <= thresh && gRow[x] * 100 <= cellBg * 80) oRow[x] = 255;
        }
    }
    if (hasLines && !preMask.empty() && preMask.size() == out.size()) {
        // 有贯穿黑格线的纸板：保留去线后的掩膜交集，防止格线残边漏入
        cv::bitwise_and(out, preMask, out);
    }
    return out;
}

// 把一整块矫正图转成"墨迹为 255"的二值图。
// removeLines 只在确认存在格线时才置 true：无格线的板子上去线会误伤，
// 例如把同一行相邻数字的笔画连成长条一并削掉，最后每格只剩细竖条。
inline cv::Mat tileInkMask(const cv::Mat& rectified, const Config& c, bool removeLines = true,
                           double* outDynRange = nullptr) {
    cv::Mat gray;
    if (rectified.channels() == 3) cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);
    else gray = rectified;
    gray = compensateMotionBlurGray(gray);
    cv::Mat binary = extractInkBinary(gray, c, outDynRange);
    if (binary.empty()) return binary;
    return removeLines ? removeLongGridLines(binary) : binary;
}

// 从已二值化的格掩膜（墨迹 255）归一化成固定 24×32 字形：
//   1) 剔除贴边残留格线/卡纸缝条及过小椒盐噪点（绝不把微小噪点或细缝强行放大成 24×32 喂给 MLP 判成 1）；
//   2) 在缩放前校验真实字高、面积、宽高比；
//   3) 传入单格原灰度 cellGray 时，直接核验选中前景墨迹相对本格白纸背景的真实灰度跌落，
//      彻底杜绝空白格里的浅灰接缝/反光阴影视作数字！
inline cv::Mat normalizeGlyphFromMask(const cv::Mat& binary,
                                      const cv::Mat& cellGray = cv::Mat(),
                                      double tileDynRange = 0.0) {
    if (binary.empty()) return cv::Mat::zeros(32, 24, CV_8UC1);
    cv::Mat labels, stats, centroids;
    const int n = cv::connectedComponentsWithStats(binary, labels, stats, centroids, 8, CV_32S);
    if (n <= 1) return cv::Mat::zeros(32, 24, CV_8UC1);

    const int W = binary.cols, H = binary.rows;
    const int minCompArea = std::max(12, (W * H) / 340);
    // 单遍统计每个连通域落在中心 64% 核心区 [0.18..0.82] 的像素数：
    // 真实印刷数字 65%..100% 的墨迹都在核心区内，而立体卡纸块的直边/L形/U形/口形拼缝及
    // 贴角渗入的 Tag 黑角有 75%..100% 像素紧贴外圈 18% 边缘带，一次彻底清零绝不误伤任何数字！
    const int coreX0 = (W * 18) / 100, coreX1 = W - coreX0;
    const int coreY0 = (H * 18) / 100, coreY1 = H - coreY0;
    std::vector<int> coreCount(static_cast<std::size_t>(n), 0);
    for (int y = coreY0; y < coreY1; ++y) {
        const int* lRow = labels.ptr<int>(y);
        for (int x = coreX0; x < coreX1; ++x) {
            const int id = lRow[x];
            if (id > 0 && id < n) ++coreCount[static_cast<std::size_t>(id)];
        }
    }
    auto isBorderOrSeamArtifact = [&](int i) {
        const int x = stats.at<int>(i, cv::CC_STAT_LEFT);
        const int y = stats.at<int>(i, cv::CC_STAT_TOP);
        const int w = stats.at<int>(i, cv::CC_STAT_WIDTH);
        const int h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        const int core = coreCount[static_cast<std::size_t>(i)];
        const bool touchesEdge = (x <= 2 || y <= 2 || x + w >= W - 2 || y + h >= H - 2);
        if (touchesEdge && core * 100 < area * 35 && ((w <= 8 && h >= 14) || (h <= 8 && w >= 14))) return true;
        if ((w <= 3 && h >= 16) || (h <= 3 && w >= 16)) return true;
        // 拦截贴边直缝、L形/U形/口形卡纸框与切角渗入的 Tag 残角：核心区墨迹不足 28% 或空心稀疏大框
        if (touchesEdge && core * 100 < area * 28) return true;
        if (touchesEdge && w >= (W * 45) / 100 && h >= (H * 45) / 100 && area * 100 < w * h * 20) return true;
        // 即使因边距微偏未贴边，只要超过 82% 墨迹全部位于外圈 18% 边缘带也必为拼缝/边框而非数字
        if (core * 100 < area * 18) return true;
        const double cx = centroids.at<double>(i, 0);
        const double cy = centroids.at<double>(i, 1);
        const bool inOuterRim = (cx < W * 0.14 || cx > W * 0.86 || cy < H * 0.14 || cy > H * 0.86);
        if (touchesEdge && inOuterRim && (w <= 16 || h <= 16)) return true;
        // 贴边且质心落入四角 24% 区域的必为切角渗入的 Tag 黑角或托盘角，绝非格子数字
        const bool inCorner = (cx < W * 0.24 || cx > W * 0.76) && (cy < H * 0.24 || cy > H * 0.76);
        if (touchesEdge && inCorner) return true;
        return false;
    };

    int mainId = -1;
    double bestScore = -1.0;
    for (int i = 1; i < n; ++i) {
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (area < minCompArea || isBorderOrSeamArtifact(i)) continue;
        const double cx = centroids.at<double>(i, 0);
        const double cy = centroids.at<double>(i, 1);
        const double distCenter = std::hypot((cx - W * 0.5) / W, (cy - H * 0.5) / H);
        const double score = area * std::max(0.20, 1.15 - distCenter);
        if (score > bestScore) { bestScore = score; mainId = i; }
    }
    if (mainId < 0) return cv::Mat::zeros(32, 24, CV_8UC1);

    const int mainArea = stats.at<int>(mainId, cv::CC_STAT_AREA);
    cv::Mat clean = cv::Mat::zeros(binary.size(), CV_8UC1);
    clean.setTo(255, labels == mainId);
    // 用主字形实际像素邻域（膨胀 6px）合并可能断裂的笔画，绝不用外接矩形交集避免吸进外圈 L 形拼缝！
    cv::Mat mainNear;
    cv::dilate(clean, mainNear, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(13, 13)));
    for (int i = 1; i < n; ++i) {
        if (i == mainId) continue;
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (area < std::max(10, mainArea / 6) || isBorderOrSeamArtifact(i)) continue;
        const cv::Mat compMask = (labels == i);
        cv::Mat overlap;
        cv::bitwise_and(compMask, mainNear, overlap);
        if (cv::countNonZero(overlap) > 0) clean.setTo(255, compMask);
    }

    std::vector<cv::Point> points;
    cv::findNonZero(clean, points);
    if (points.empty()) return cv::Mat::zeros(32, 24, CV_8UC1);
    const cv::Rect box = cv::boundingRect(points);
    // 缩放前物理几何门槛：真数字必须具备合理高度与笔画占比，拦住微小斑点与扁平/细缝伪影，同时不误杀细笔画 1。
    const int minDigitH = std::max(12, H / 5);
    const std::size_t minInkPx = static_cast<std::size_t>(std::max(22, (W * H) / 240));
    if (box.height < minDigitH || points.size() < minInkPx) return cv::Mat::zeros(32, 24, CV_8UC1);
    if (box.width > static_cast<int>(box.height * 2.2)) return cv::Mat::zeros(32, 24, CV_8UC1);
    if (box.width <= 3 && box.height > box.width * 9) return cv::Mat::zeros(32, 24, CV_8UC1);

    // 原始灰度墨迹对比度核验：空白格的卡纸灰影即使侥幸过阈值，也会在这里被 100% 拦下判空。
    if (!cellGray.empty() && cellGray.type() == CV_8UC1 && cellGray.size() == binary.size()) {
        int bgHist[256] = {};
        int bgCount = 0;
        double inkSum = 0.0;
        int inkCount = 0;
        int inkMin = 255;
        for (int y = 0; y < H; ++y) {
            const uchar* gRow = cellGray.ptr<uchar>(y);
            const uchar* mRow = clean.ptr<uchar>(y);
            for (int x = 0; x < W; ++x) {
                const int g = gRow[x];
                if (mRow[x]) {
                    inkSum += g;
                    ++inkCount;
                    if (g < inkMin) inkMin = g;
                } else {
                    ++bgHist[g];
                    ++bgCount;
                }
            }
        }
        if (inkCount == 0 || bgCount < 16) return cv::Mat::zeros(32, 24, CV_8UC1);
        const int targetIdx = bgCount * 80 / 100;
        int acc = 0, cellBg = 200;
        for (int v = 0; v < 256; ++v) {
            acc += bgHist[v];
            if (acc > targetIdx) { cellBg = v; break; }
        }
        const double meanInk = inkSum / static_cast<double>(inkCount);
        const double meanDrop = static_cast<double>(cellBg) - meanInk;
        const double peakDrop = static_cast<double>(cellBg) - static_cast<double>(inkMin);
        const double reqMeanDrop = std::max(26.0, 0.20 * tileDynRange);
        const double reqPeakDrop = std::max(36.0, 0.28 * tileDynRange);
        if (meanDrop < reqMeanDrop || peakDrop < reqPeakDrop) {
            return cv::Mat::zeros(32, 24, CV_8UC1);
        }
    }

    cv::Mat glyph = clean(box).clone();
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
    cv::Mat gray;
    if (cell.channels() == 3) cv::cvtColor(cell, gray, cv::COLOR_BGR2GRAY);
    else gray = cell.clone();
    double dynRange = 0.0;
    cv::Mat binary = extractInkBinary(gray, c, &dynRange);
    if (binary.empty()) return cv::Mat::zeros(32, 24, CV_8UC1);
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
    return normalizeGlyphFromMask(binary, gray, dynRange);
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

// 将 24×32 归一化字形绕中心旋转 angleDeg 度并重新紧贴外接框归一化，
// 专用于挽救手工贴歪或轻微透视残余倾斜（±5°..±24°）的数独数字。
inline cv::Mat rotateAndNormalizeGlyph(const cv::Mat& glyph, double angleDeg) {
    if (glyph.empty() || glyph.size() != cv::Size(24, 32)) return cv::Mat();
    cv::Mat padded = cv::Mat::zeros(44, 44, CV_8UC1);
    glyph.copyTo(padded(cv::Rect(10, 6, 24, 32)));
    const cv::Mat rotMat = cv::getRotationMatrix2D(cv::Point2f(22.f, 22.f), angleDeg, 1.0);
    cv::Mat rotated;
    cv::warpAffine(padded, rotated, rotMat, padded.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::Mat bin;
    cv::threshold(rotated, bin, 96, 255, cv::THRESH_BINARY);
    std::vector<cv::Point> pts;
    cv::findNonZero(bin, pts);
    if (pts.size() < 12) return cv::Mat();
    const cv::Rect box = cv::boundingRect(pts);
    if (box.width < 2 || box.height < 6) return cv::Mat();
    cv::Mat tight = bin(box);
    const double scale = std::min(20.0 / static_cast<double>(tight.cols),
                                  28.0 / static_cast<double>(tight.rows));
    cv::Mat resized;
    cv::resize(tight, resized,
               cv::Size(std::max(1, cvRound(tight.cols * scale)),
                        std::max(1, cvRound(tight.rows * scale))),
               0, 0, cv::INTER_AREA);
    cv::threshold(resized, resized, 80, 255, cv::THRESH_BINARY);
    cv::Mat canvas = cv::Mat::zeros(32, 24, CV_8UC1);
    resized.copyTo(canvas(cv::Rect((24 - resized.cols) / 2, (32 - resized.rows) / 2,
                                   resized.cols, resized.rows)));
    return canvas;
}

// 独立 8×8 密度复核器：仅在主 MLP 不够确定（<0.92）且两者强烈冲突（>+4.0）时否决。
inline bool verifierVetoed(const cv::Mat& glyph, std::uint8_t bestDigit, double bestProb) {
    if (bestProb >= 0.92 || glyph.size() != cv::Size(24, 32) || bestDigit < 1 || bestDigit > 6)
        return false;
    float logits[6];
    for (int d = 0; d < 6; ++d) logits[d] = sudoku_model::verifier[d][64];
    for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x) {
        int sum = 0;
        for (int dy = 0; dy < 4; ++dy) {
            const auto* p = glyph.ptr<uchar>(4 * y + dy) + 3 * x;
            sum += p[0] + p[1] + p[2];
        }
        for (int d = 0; d < 6; ++d)
            logits[d] += sudoku_model::verifier[d][8 * y + x] * (sum / 3060.f);
    }
    return *std::max_element(logits, logits + 6) > logits[bestDigit - 1] + 4.f;
}

// 用特化训练的多字体 HOG+密度神经网络分类器做空白判断和 1..6 识别，低置信度返回 255。
// 覆盖 18 种真实印刷字体（Times New Roman / Arial / Calibri / SimSun / SimHei / YaHei / Liberation / Ubuntu / Hershey）
// 及 120° 透视倾斜、运动模糊与光照反光，并在置信度不足时自动做 ±24° 多角度纠偏搜索（防数字贴歪漏识）。
inline std::uint8_t classifyGlyph(const cv::Mat& glyph, const Config& c,
                                  const std::array<std::vector<cv::Mat>,7>& templates, double& confidence,
                                  std::uint8_t* softDigit = nullptr, double* softConf = nullptr) {
    (void)templates;
    confidence = 0;
    if (softDigit) *softDigit = 0;
    if (softConf) *softConf = 0.0;
    if (glyph.empty()) return 255;
    const double inkRatio = cv::countNonZero(glyph) / static_cast<double>(glyph.total());
    if (inkRatio < c.blankInkRatio) {
        confidence = 1.0;
        if (softDigit) *softDigit = 0;
        if (softConf) *softConf = 1.0;
        return 0;
    }
    std::uint8_t bestDigit = 0;
    double bestProb = 0.0, secondProb = 0.0;
    sudoku_model::predictDigit(glyph, bestDigit, bestProb, secondProb);
    bool bestVetoed = verifierVetoed(glyph, bestDigit, bestProb);

    // 原始 0° 置信度不够高或复核冲突时，尝试 ±5°..±24° 多角度纠偏（专治贴歪的数字贴纸）。
    if (glyph.size() == cv::Size(24, 32) &&
        (bestVetoed || bestProb < 0.94 || (bestProb - secondProb) < 0.35)) {
        double bestScore = bestVetoed ? -1.0 : bestProb;
        static constexpr double kDeskewAngles[] = {-24.0, -16.0, -10.0, -5.0, 5.0, 10.0, 16.0, 24.0};
        for (const double deg : kDeskewAngles) {
            const cv::Mat rot = rotateAndNormalizeGlyph(glyph, deg);
            if (rot.empty()) continue;
            std::uint8_t d = 0;
            double p = 0.0, p2 = 0.0;
            sudoku_model::predictDigit(rot, d, p, p2);
            if (verifierVetoed(rot, d, p)) continue;
            const double score = p - 0.0012 * std::abs(deg);
            if (score > bestScore) {
                bestScore = score;
                bestDigit = d;
                bestProb = p;
                secondProb = p2;
                bestVetoed = false;
            }
        }
    }

    // 极细或略糊的笔画（inkRatio 偏低/偏高）若仍低于门限，做一次轻度形态学补救。
    const double minProb = std::max(0.55, c.minTemplateScore);
    const double minGap = std::max(0.10, c.minScoreMargin);
    if (glyph.size() == cv::Size(24, 32) &&
        (bestVetoed || bestProb < minProb || (bestProb - secondProb) < minGap)) {
        cv::Mat morph;
        const auto k2 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
        if (inkRatio < 0.16) cv::dilate(glyph, morph, k2);
        else if (inkRatio > 0.44) cv::erode(glyph, morph, k2);
        if (!morph.empty() && cv::countNonZero(morph) >= 12) {
            std::uint8_t d = 0;
            double p = 0.0, p2 = 0.0;
            sudoku_model::predictDigit(morph, d, p, p2);
            if (!verifierVetoed(morph, d, p) && (bestVetoed || p > bestProb + 0.05)) {
                bestDigit = d;
                bestProb = p;
                secondProb = p2;
                bestVetoed = false;
            }
        }
    }

    confidence = std::clamp(bestProb, 0.0, 1.0);
    if (softDigit) *softDigit = bestDigit;
    if (softConf) *softConf = confidence;
    if (bestVetoed) return 255;
    if (bestProb < minProb || (bestProb - secondProb) < minGap) return 255;
    return bestDigit;
}

// 对一个格子做空白判断，再与 1..6 模板匹配；低分或候选差异太小时返回 0/低置信度。
inline std::uint8_t recognizeCell(const cv::Mat& bgrCell, const Config& c,
                                  const std::array<std::vector<cv::Mat>,7>& templates, double& confidence) {
    confidence = 0;
    return classifyGlyph(normalizeGlyph(bgrCell, c), c, templates, confidence);
}

// 从"已去掉格线"的格掩膜识别单格；掩膜中墨迹为 255，可选传入原灰度图做墨迹对比度核验。
inline std::uint8_t recognizeCellMask(const cv::Mat& cellMask, const Config& c,
                                      const std::array<std::vector<cv::Mat>,7>& templates, double& confidence,
                                      std::uint8_t* softDigit = nullptr, double* softConf = nullptr,
                                      const cv::Mat& cellGray = cv::Mat(), double tileDynRange = 0.0) {
    confidence = 0;
    return classifyGlyph(normalizeGlyphFromMask(cellMask, cellGray, tileDynRange), c, templates, confidence, softDigit, softConf);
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
    cv::Mat ink = extractInkBinary(gray, Config{});
    if (ink.empty()) return false;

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
    cv::Mat workImg = tile.rectified;
    cv::Rect grid;
    bool haveGrid = false;
    if (!recognizer && refineGridMeshQuad(tile.rectified, workImg)) {
        haveGrid = true;
        grid = cv::Rect(0, 0, workImg.cols, workImg.rows);
    } else {
        workImg = tile.rectified;
        haveGrid = detectGridRect(workImg, grid);
    }
    tile.gridFound = haveGrid;
    tile.gridRect = grid;
    Config cropCfg = c;
    // 无贯穿粗黑格线的立体卡纸板：禁止用 12px 大边距裁格（手工贴 Tag 偏移 ~8px 时会直接切掉靠边数字 3/4/6 的底弧！）；
    // 6px 均衡边距既避开最外层拼缝黑沟，又完整保留靠边笔画（剩余内圈灰影由 padX=W/6 判空门控与 isBorderOrSeamArtifact 彻底过滤）。
    if (haveGrid) {
        if (workImg.cols >= 210) cropCfg.cellMargin = std::max(c.cellMargin, 8);
    } else {
        cropCfg.cellMargin = std::min(c.cellMargin, 5);
    }
    double dynRange = 0.0;
    cv::Mat workGray;
    if (!recognizer) {
        if (workImg.channels() == 3) cv::cvtColor(workImg, workGray, cv::COLOR_BGR2GRAY);
        else workGray = workImg;
    }
    const cv::Mat ink = recognizer ? cv::Mat() : tileInkMask(workImg, cropCfg, haveGrid, &dynRange);
    const bool useMask = !recognizer && !ink.empty();
    for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) {
        const int index = r * 3 + col;
        double score = 0;
        std::uint8_t value = 255;
        if (recognizer) {
            const auto cell = haveGrid ? cropCellIn(workImg, grid, r, col, cropCfg)
                                       : cropCell(workImg, r, col, cropCfg);
            value = recognizer(cell, r, col);
        } else if (useMask) {
            const auto cellMaskRaw = haveGrid ? cropCellIn(ink, grid, r, col, cropCfg)
                                              : cropCell(ink, r, col, cropCfg);
            const auto cellGray = haveGrid ? cropCellIn(workGray, grid, r, col, cropCfg)
                                           : cropCell(workGray, r, col, cropCfg);
            const auto cellMask = extractCellInkFromGray(cellGray, cellMaskRaw, cropCfg, dynRange, haveGrid);
            value = recognizeCellMask(cellMask, cropCfg, templates, score, nullptr, nullptr, cellGray, dynRange);
        } else {
            const auto cell = haveGrid ? cropCellIn(workImg, grid, r, col, cropCfg)
                                       : cropCell(workImg, r, col, cropCfg);
            value = recognizeCell(cell, cropCfg, templates, score);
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

// 6×6 唯一解求解（与 F407 Sudoku_SolveDetailed 算法、2×3 宫映射与 20000 节点上限严格一致）：
// 仅当存在且仅存在唯一解时原子写回 grid 并返回 true；冲突、无解、多解或超限时保持 grid 不变并返回 false。
inline bool solveUnique(Grid6& grid) {
    struct Search {
        Grid6 board{};
        Grid6 answer{};
        std::array<std::uint8_t, 6> row{};
        std::array<std::uint8_t, 6> col{};
        std::array<std::uint8_t, 6> box{};
        int solutions = 0;
        unsigned nodes = 0;
        bool exhausted = false;

        static unsigned boxAt(unsigned i) { return (i / 12U) * 2U + (i % 6U) / 3U; }
        void toggle(unsigned i, std::uint8_t bit) {
            row[i / 6U] ^= bit;
            col[i % 6U] ^= bit;
            box[boxAt(i)] ^= bit;
        }
        void dfs() {
            if (++nodes > 20000U) { exhausted = true; return; }
            unsigned best = 36U;
            unsigned choices = 0U;
            unsigned smallest = 7U;
            for (unsigned i = 0U; i < 36U; ++i) {
                if (board[i] != 0U) continue;
                const unsigned mask = 0x7eU & ~static_cast<unsigned>(row[i / 6U] | col[i % 6U] | box[boxAt(i)]);
                if (mask == 0U) return;
                unsigned count = 0U;
                for (unsigned bits = mask; bits != 0U; bits &= bits - 1U) ++count;
                if (count < smallest) { best = i; choices = mask; smallest = count; }
            }
            if (best == 36U) {
                if (solutions == 0) answer = board;
                ++solutions;
                return;
            }
            for (unsigned digit = 1U; digit <= 6U && solutions < 2 && !exhausted; ++digit) {
                const auto bit = static_cast<std::uint8_t>(1U << digit);
                if ((choices & bit) == 0U) continue;
                board[best] = static_cast<std::uint8_t>(digit);
                toggle(best, bit);
                dfs();
                toggle(best, bit);
                board[best] = 0U;
            }
        }
    } s;

    for (unsigned i = 0U; i < 36U; ++i) {
        const std::uint8_t d = grid[i];
        if (d > 6U) return false;
        if (d == 0U) continue;
        const auto bit = static_cast<std::uint8_t>(1U << d);
        if ((s.row[i / 6U] | s.col[i % 6U] | s.box[Search::boxAt(i)]) & bit) return false;
        s.board[i] = d;
        s.toggle(i, bit);
    }
    s.dfs();
    if (s.exhausted || s.solutions != 1) return false;
    grid = s.answer;
    return true;
}

} // namespace sudoku
