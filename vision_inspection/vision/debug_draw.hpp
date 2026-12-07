#pragma once

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include "bird_view.hpp"
#include "cross_state.hpp"
#include "pure_pursuit.hpp"
#include "ring_state.hpp"
#include "vision_link.hpp"
//本文件中定义了调试绘制函数，包括绘制中线、预瞄点、十字路口状态、Pure Pursuit 结果和环形赛道状态
namespace debug_draw {

// 调试可视化阶段：将候选中线、车辆参考点、预瞄目标与状态叠加到鸟瞰图。
inline void drawCenterLines(cv::Mat& canvas, const std::vector<cv::Point2f>& centerL,
    const std::vector<cv::Point2f>& centerR)
{
    // 左侧推算中线：绿色
    bird::drawPoints(canvas, centerL, cv::Scalar(0, 255, 0));

    // 右侧推算中线：黄色
    bird::drawPoints(canvas, centerR, cv::Scalar(0, 255, 255));
}

inline void drawPreview(cv::Mat& canvas, bool hasPreview,
    const cv::Point2f& vehiclePoint, const cv::Point2f& previewPoint,
    float previewAngle)
{
    if (!hasPreview) {
        return;
    }

    cv::circle(canvas, cv::Point(cvRound(vehiclePoint.x), cvRound(vehiclePoint.y)),
        5, cv::Scalar(255, 255, 255), cv::FILLED);
    cv::circle(canvas, cv::Point(cvRound(previewPoint.x), cvRound(previewPoint.y)),
        6, cv::Scalar(0, 255, 255), cv::FILLED);
    cv::line(canvas, cv::Point(cvRound(vehiclePoint.x), cvRound(vehiclePoint.y)),
        cv::Point(cvRound(previewPoint.x), cvRound(previewPoint.y)), cv::Scalar(0, 255, 255), 2);
    cv::putText(canvas, cv::format("angle: %.1f deg", previewAngle),
        cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
}

inline void drawCross(cv::Mat& canvas, bool crossFound,
    const cv::Point2f& leftCorner, const cv::Point2f& rightCorner)
{
    if (!crossFound) {
        return;
    }

    cv::circle(canvas, cv::Point(cvRound(leftCorner.x), cvRound(leftCorner.y)),
        7, cv::Scalar(0, 255, 0), cv::FILLED);
    cv::circle(canvas, cv::Point(cvRound(rightCorner.x), cvRound(rightCorner.y)),
        7, cv::Scalar(0, 255, 0), cv::FILLED);
    cv::putText(canvas, "CROSS", cv::Point(10, 60),
        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
}

inline void drawState(cv::Mat& canvas, bird::CrossState state)
{
    const char* text = "UNKNOWN";

    switch (state) {
    case bird::CrossState::None:
        text = "CROSS_NONE";
        break;
    case bird::CrossState::Begin:
        text = "CROSS_BEGIN";
        break;
    case bird::CrossState::In:
        text = "CROSS_IN";
        break;
    }

    cv::putText(canvas, text, cv::Point(10, 90),
        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);
}
inline void drawPurePursuit(cv::Mat& canvas, const control::PurePursuitResult& pp,
    bool hasPreview, bool calibrated)
{
    cv::String text = "PP: uncalibrated";

    if (!hasPreview) {
        text = "PP: no preview";
    } else if (calibrated) {
        text = pp.valid
            ? cv::format("PP: k=%.3f  steer=%.1f deg", pp.curvature, pp.steeringDegrees)
            : "PP: invalid target";
    }

    cv::putText(canvas, text, cv::Point(10, 120),
        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
}
inline void drawRingState(cv::Mat& canvas, bird::RingState state)
{
    cv::putText(canvas, bird::ringStateName(state), cv::Point(10, 150),
        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 200, 0), 2);
}

// 在原图/maze调试画面上显示控制调试信息；曲率是内部 Pure Pursuit 符号约定：右转为正。
inline void drawMazeStatus(cv::Mat& canvas, bird::CrossState cross, bird::RingState ring,
                            const control::PurePursuitResult& pp, bool previewFound,
                            const std::vector<cv::Point>& selectedCenterImage = {},
                            const cv::Point& previewImage = cv::Point(-1, -1),
                            const vision_link::TrackObservation* wire = nullptr,
                            const char* path = nullptr,
                            const std::string& virtualEdgeInfo = {},
                            const cv::Point2f& previewRelBird = cv::Point2f(0.f, 0.f))
{
    if (canvas.empty()) return;
    if (!selectedCenterImage.empty()) {
        int previousValid = -2;
        for (std::size_t i = 0; i < selectedCenterImage.size(); ++i) {
            const auto& point = selectedCenterImage[i];
            const bool valid = point.x >= 0 && point.x < canvas.cols && point.y >= 0 && point.y < canvas.rows;
            if (!valid) { previousValid = -2; continue; }
            if (previousValid >= 0 && static_cast<int>(i) == previousValid + 1)
                cv::line(canvas, selectedCenterImage[static_cast<std::size_t>(previousValid)], point,
                         cv::Scalar(255, 0, 255), 2, cv::LINE_AA);
            previousValid = static_cast<int>(i);
        }
    }
    if (previewImage.x >= 0 && previewImage.x < canvas.cols && previewImage.y >= 0 && previewImage.y < canvas.rows) {
        cv::circle(canvas, previewImage, 8, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::circle(canvas, previewImage, 6, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
        cv::putText(canvas, "PREVIEW", previewImage + cv::Point(8, -8), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                    cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::putText(canvas, "PREVIEW", previewImage + cv::Point(8, -8), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                    cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    } else if (previewFound && pp.valid && std::abs(previewRelBird.x) * config::kMetersPerPixel >= 0.14f) {
        // 预瞄点已补到摄像头 120° 视野外（鸟瞰系继续有效驱动 Pure Pursuit）：在画面对应边缘显示指向箭头与横向厘米数。
        const bool toLeft = previewRelBird.x < 0.f;
        const int yPos = canvas.rows * 55 / 100;
        const int xEdge = toLeft ? 14 : (canvas.cols - 14);
        const int xTail = toLeft ? 62 : (canvas.cols - 62);
        cv::arrowedLine(canvas, cv::Point(xTail, yPos), cv::Point(xEdge, yPos),
                        cv::Scalar(0, 0, 0), 5, cv::LINE_AA, 0, 0.35);
        cv::arrowedLine(canvas, cv::Point(xTail, yPos), cv::Point(xEdge, yPos),
                        cv::Scalar(255, 0, 255), 3, cv::LINE_AA, 0, 0.35);
        const float dxCm = previewRelBird.x * config::kMetersPerPixel * 100.f;
        const std::string tag = cv::format(toLeft ? "<< OFF-CAM PREVIEW (dx=%.0fcm)" : "OFF-CAM PREVIEW (dx=%+.0fcm) >>", dxCm);
        const int tx = toLeft ? 10 : std::max(10, canvas.cols - 265);
        cv::putText(canvas, tag, cv::Point(tx, yPos - 12), cv::FONT_HERSHEY_SIMPLEX, 0.48,
                    cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::putText(canvas, tag, cv::Point(tx, yPos - 12), cv::FONT_HERSHEY_SIMPLEX, 0.48,
                    cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    }
    const char* crossText = cross == bird::CrossState::Begin ? "BEGIN" :
        cross == bird::CrossState::In ? "IN" : "NONE";
    const cv::Scalar white(255, 255, 255), black(0, 0, 0);
    auto label = [&](const std::string& text, const cv::Point& pos, double scale, const cv::Scalar& color) {
        cv::putText(canvas, text, pos, cv::FONT_HERSHEY_SIMPLEX, scale, black, 3, cv::LINE_AA);
        cv::putText(canvas, text, pos, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
    };
    label(previewFound && pp.valid ? cv::format("Pure Pursuit k=%.3f 1/m (right+), steer=%.1f deg",
          pp.curvature, pp.steeringDegrees) : "Pure Pursuit: INVALID", cv::Point(10, 28), 0.55,
          previewFound && pp.valid ? white : cv::Scalar(0, 180, 255));
    label(std::string("Cross: ") + crossText, cv::Point(10, 53), 0.55,
          cross == bird::CrossState::None ? white : cv::Scalar(0, 255, 0));
    label(std::string("Ring: ") + bird::ringStateName(ring), cv::Point(10, 78), 0.55,
          ring == bird::RingState::None ? white : cv::Scalar(255, 200, 0));
    // 串口实际要发出去的曲率值：BLOCKED 表示本帧被门禁挡掉，
    // 现场就能一眼看出"画面有预瞄但控制端拿不到曲率"。
    if (wire != nullptr) {
        if (wire->validMask & vision_link::CurvatureValid) {
            const bool est = (wire->validMask & vision_link::EstimatedCurvature) != 0;
            const std::string txText = cv::format("TX: k_wire=%+.3f 1/m%s",
                static_cast<double>(wire->curvatureMilli) * 0.001, est ? " [EST]" : "");
            label(txText, cv::Point(10, 103), 0.55,
                  est ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 255, 0));
        } else {
            label(cv::format("TX: BLOCKED (mask=%u)", static_cast<unsigned>(wire->validMask)),
                  cv::Point(10, 103), 0.55, cv::Scalar(0, 0, 255));
        }
        if (wire->element == vision_link::Element::GreenObstacle ||
            wire->element == vision_link::Element::YellowObstacle ||
            wire->element == vision_link::Element::RedObstacle) {
            const char* elName = wire->element == vision_link::Element::RedObstacle ? "RED" :
                wire->element == vision_link::Element::YellowObstacle ? "YELLOW" : "GREEN";
            const cv::Scalar elColor = wire->element == vision_link::Element::RedObstacle ? cv::Scalar(60, 80, 255) :
                wire->element == vision_link::Element::YellowObstacle ? cv::Scalar(0, 240, 255) : cv::Scalar(80, 255, 80);
            const bool distOk = (wire->validMask & vision_link::DistanceValid) != 0;
            const std::string obsText = distOk
                ? cv::format("Obs: %s d=%u mm (%.2f m) [VALID]", elName,
                             static_cast<unsigned>(wire->distanceMm),
                             static_cast<double>(wire->distanceMm) * 0.001)
                : cv::format("Obs: %s d=N/A [NO_DIST]", elName);
            label(obsText, cv::Point(10, 153), 0.55, elColor);
        }
    }
    if ((ring != bird::RingState::None ||
         (path != nullptr && (std::string(path).rfind("YELLOW_BEZIER", 0) == 0 ||
                              std::string(path).rfind("CROSS_FAR_BRIDGE", 0) == 0))) &&
        path != nullptr)
        label(std::string("Path: ") + path, cv::Point(10, 128), 0.55, cv::Scalar(255, 0, 255));
    if (!virtualEdgeInfo.empty())
        label(std::string("VEdge: TRACKING ") + virtualEdgeInfo, cv::Point(10, 178), 0.55, cv::Scalar(80, 255, 140));
}
} // namespace debug_draw
