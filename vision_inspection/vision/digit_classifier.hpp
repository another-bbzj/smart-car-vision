#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>
#include "digit_fonts.hpp"

// 数独数字识别：kNN 分类器，思路与 OpenCV 官方 digits OCR 示例一致
// （把字形归一化成 20x20、居中放到 28x28、展平成 784 维特征，再用 kNN 分类）。
//
// 为什么替换掉原来的"9 张 putText 模板逐像素相减"：
//   模板匹配对字体、字号、笔画粗细极其敏感，实测打印体只要字重差一点，
//   最高分就掉到阈值以下直接返回"无法识别"（实车九格经常整体识别失败）。
//   kNN 用多字体、多字号、多字重的合成样本训练，对字形差异容忍度高得多，
//   而且不需要外部数据集——训练样本在首次使用时现场渲染生成（约几十毫秒）。
namespace sudoku {

// 训练与推理共用的特征：墨迹图 -> 20x20 等比缩放 -> 居中贴到 28x28 -> 归一化。
// 保持长宽比很重要："1" 很窄，强行拉伸会和 "4"、"7" 混淆。
inline cv::Mat digitFeature(const cv::Mat& inkMask) {
    if (inkMask.empty()) return {};
    std::vector<cv::Point> points;
    cv::findNonZero(inkMask, points);
    if (points.empty()) return {};
    const cv::Rect box = cv::boundingRect(points);
    if (box.width < 2 || box.height < 4) return {};
    const cv::Mat glyph = inkMask(box).clone();
    const double scale = std::min(20.0 / glyph.cols, 20.0 / glyph.rows);
    cv::Mat resized;
    cv::resize(glyph, resized,
               cv::Size(std::max(1, static_cast<int>(std::lround(glyph.cols * scale))),
                        std::max(1, static_cast<int>(std::lround(glyph.rows * scale)))),
               0, 0, cv::INTER_AREA);
    cv::Mat canvas = cv::Mat::zeros(28, 28, CV_32F);
    const int x = (28 - resized.cols) / 2, y = (28 - resized.rows) / 2;
    resized.copyTo(canvas(cv::Rect(x, y, resized.cols, resized.rows)));
    canvas /= 255.0;
    return canvas.reshape(1, 1);
}

// 渲染一个数字并转成特征。shear 模拟相机斜视/透视矫正后的倾斜。
inline cv::Mat renderDigitFeature(int digit, int font, double scale, int thickness, double shear) {
    cv::Mat canvas(64, 64, CV_8UC1, cv::Scalar(0));
    const std::string text(1, static_cast<char>('0' + digit));
    int baseline = 0;
    const cv::Size size = cv::getTextSize(text, font, scale, thickness, &baseline);
    cv::putText(canvas, text, cv::Point((canvas.cols - size.width) / 2,
                                        (canvas.rows + size.height) / 2 + baseline / 2),
                font, scale, cv::Scalar(255), thickness, cv::LINE_AA);
    if (std::abs(shear) > 1e-6) {
        const cv::Mat M = (cv::Mat_<double>(2, 3) << 1.0, shear, -shear * canvas.cols * 0.5,
                                                    0.0, 1.0, 0.0);
        cv::Mat warped;
        cv::warpAffine(canvas, warped, M, canvas.size(), cv::INTER_LINEAR,
                       cv::BORDER_CONSTANT, cv::Scalar(0));
        canvas = warped;
    }
    return digitFeature(canvas);
}

// kNN 分类器：首次构造时现场生成训练集。
class DigitClassifier {
public:
    DigitClassifier() {
        const std::array<int, 7> fonts{
            cv::FONT_HERSHEY_SIMPLEX, cv::FONT_HERSHEY_PLAIN, cv::FONT_HERSHEY_DUPLEX,
            cv::FONT_HERSHEY_COMPLEX, cv::FONT_HERSHEY_TRIPLEX, cv::FONT_HERSHEY_COMPLEX_SMALL,
            cv::FONT_HERSHEY_SCRIPT_SIMPLEX};
        std::vector<cv::Mat> samples;
        std::vector<int> labels;
        for (int digit = 1; digit <= 6; ++digit) {
            for (const int font : fonts) {
                for (const double scale : {1.0, 1.4, 1.8, 2.2}) {
                    for (const int thickness : {1, 2, 3, 4}) {
                        for (const double shear : {-0.18, 0.0, 0.18}) {
                            const cv::Mat feature = renderDigitFeature(digit, font, scale, thickness, shear);
                            if (feature.empty()) continue;
                            samples.push_back(feature);
                            labels.push_back(digit);
                        }
                    }
                }
            }
        }
        // 打印体样本（Arial/Calibri 粗体等，由 tools/gen_digit_fonts.py 生成）。
        // 实车数独是打印的粗体数字，和 Hershey 笔画字体差别很大，只用合成笔画
        // 训练会把 6 认成 1、2 认成 1，所以必须把真实字体族的字形也编进来。
        for (int i = 0; i < kFontDigitCount; ++i) {
            cv::Mat row(1, kFontDigitFeatureSize, CV_32F);
            for (int k = 0; k < kFontDigitFeatureSize; ++k)
                row.at<float>(0, k) = kFontDigitSamples[i][k] / 255.0f;
            samples.push_back(row);
            labels.push_back(kFontDigitLabels[i]);
        }
        if (samples.empty()) return;
        cv::Mat data;
        cv::vconcat(samples, data);
        cv::Mat labelMat(labels.size(), 1, CV_32S);
        for (std::size_t i = 0; i < labels.size(); ++i) labelMat.at<int>(static_cast<int>(i), 0) = labels[i];
        knn_ = cv::ml::KNearest::create();
        knn_->setDefaultK(kNeighbors);
        knn_->setIsClassifier(true);
        knn_->train(data, cv::ml::ROW_SAMPLE, labelMat);
        ready_ = true;
    }

    bool ready() const { return ready_; }

    // 返回 1..6；无法判定返回 255。confidence = 近邻中同类的比例。
    std::uint8_t classify(const cv::Mat& inkMask, double& confidence) const {
        confidence = 0.0;
        if (!ready_) return 255;
        const cv::Mat feature = digitFeature(inkMask);
        if (feature.empty()) return 255;
        cv::Mat neighborLabels, distances;
        const float predicted = knn_->findNearest(feature, kNeighbors, cv::noArray(),
                                                  neighborLabels, distances);
        const int label = static_cast<int>(std::lround(predicted));
        if (label < 1 || label > 6) return 255;
        int votes = 0;
        const int total = std::min(kNeighbors, neighborLabels.cols);
        for (int i = 0; i < total; ++i)
            if (static_cast<int>(neighborLabels.at<float>(0, i)) == label) ++votes;
        confidence = total > 0 ? static_cast<double>(votes) / total : 0.0;
        return static_cast<std::uint8_t>(label);
    }

    static constexpr int kNeighbors = 5;

private:
    cv::Ptr<cv::ml::KNearest> knn_;
    bool ready_ = false;
};

// 进程内单例：训练只做一次。
inline const DigitClassifier& digitClassifier() {
    static const DigitClassifier classifier;
    return classifier;
}

} // namespace sudoku
