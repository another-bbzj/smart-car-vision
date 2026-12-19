#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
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
        } else if (wire->element == vision_link::Element::FinishCandidate ||
                   wire->element == vision_link::Element::Zebra) {
            const bool distOk = (wire->validMask & vision_link::DistanceValid) != 0;
            const std::string zText = distOk
                ? cv::format("Zebra: far=%u mm (%.2f m) [TX]", static_cast<unsigned>(wire->distanceMm),
                             static_cast<double>(wire->distanceMm) * 0.001)
                : "Zebra: CONFIRMED [TX]";
            label(zText, cv::Point(10, 153), 0.55, cv::Scalar(0, 255, 255));
        } else if (wire->element == vision_link::Element::Tag) {
            const bool distOk = (wire->validMask & vision_link::DistanceValid) != 0;
            const std::string tText = distOk
                ? cv::format("SudokuZone 100rpm: TAG#%u d=%u mm",
                             static_cast<unsigned>(wire->tagId),
                             static_cast<unsigned>(wire->distanceMm))
                : cv::format("SudokuZone 100rpm: TAG#%u [FAR]",
                             static_cast<unsigned>(wire->tagId));
            label(tText, cv::Point(10, 153), 0.55, cv::Scalar(255, 230, 80));
        } else if (wire->element == vision_link::Element::Gap) {
            label("Element: GAP (160cm BLIND)", cv::Point(10, 153), 0.55, cv::Scalar(60, 160, 255));
        }
    }
    if (path != nullptr && path[0] != '\0') {
        const std::string ps(path);
        const bool highlight = (ring != bird::RingState::None ||
                                ps.rfind("YELLOW_BEZIER", 0) == 0 ||
                                ps.rfind("CROSS_FAR_BRIDGE", 0) == 0 ||
                                ps.rfind("DRIFT_RECOVER", 0) == 0);
        label(std::string("Path: ") + ps, cv::Point(10, 128), 0.55,
              highlight ? cv::Scalar(255, 0, 255) : cv::Scalar(220, 235, 255));
    }
    if (!virtualEdgeInfo.empty())
        label(std::string("VEdge: TRACKING ") + virtualEdgeInfo, cv::Point(10, 178), 0.55, cv::Scalar(80, 255, 140));
}

// 实时仿真级复合图传仪表盘（1000x528）：
// 顶部全宽遥测栏 + 左侧 640x480 真彩色原视角（含补线/路障/斑马线/AprilTag）+
// 右上 360x260 鸟瞰 IPM 与虚拟车道 + 右下 6x6 实时数独盘面与控制条形仪。
struct DashboardTelemetry {
    double fps = 0.0;
    double processingMs = 0.0;
    double sudokuAsyncMs = 0.0;
    std::string linkPhase = "OFFLINE";
    int lap = 0;
    float odomM = 0.f;
    float speedMps = 0.f;
    bool speedKnown = false;
    float recSpeedMps = 0.f;
    std::string pathName = "NONE";
    bird::RingState ring = bird::RingState::None;
    bird::CrossState cross = bird::CrossState::None;
    bool ppValid = false;
    float ppCurvature = 0.f;
    float ppSteerDeg = 0.f;
    vision_link::TrackObservation wire{};
    int zebraLaps = 0;
    bool zebraConfirmed = false;
    bool zebraEarlyDecel = false;
    float zebraFarMm = 0.f;
    std::string obsColor = "NONE";
    bool obsStable = false;
    float obsDistMm = 0.f;
    // 数独实时状态（4 块 3x3 + 完整 6x6 题面/求解）
    bool sudokuEnabled = false;
    std::array<bool, 4> tileLatched{};
    std::array<bool, 4> tileLocalized{};
    std::uint8_t f407TileMask = 0;
    std::array<std::uint8_t, 36> puzzle{};
    std::array<std::uint8_t, 36> previewPuzzle{}; // 未锁存前的单帧实时识别预览数字
    std::array<std::uint8_t, 36> solution{};
    bool hasSolution = false;
    std::vector<int> visibleTagIds;
    std::vector<std::vector<cv::Point2f>> visibleTagCorners;
};

inline cv::Mat composeSimDashboard(const cv::Mat& povFrame,
                                   const cv::Mat& birdFrame,
                                   const DashboardTelemetry& t) {
    constexpr int kBannerH = 48;
    constexpr int kLeftW = 640;
    constexpr int kLeftH = 480;
    constexpr int kRightW = 360;
    constexpr int kTotalW = kLeftW + kRightW;   // 1000
    constexpr int kTotalH = kBannerH + kLeftH;  // 528
    constexpr int kBirdPanelH = 252;
    constexpr int kBottomH = kLeftH - kBirdPanelH; // 228
    constexpr int kSudokuW = 204;
    constexpr int kGaugeW = kRightW - kSudokuW;    // 156

    cv::Mat canvas(kTotalH, kTotalW, CV_8UC3, cv::Scalar(18, 20, 24));

    // ---- 1. 顶部双行全宽遥测状态栏 ----
    cv::rectangle(canvas, cv::Rect(0, 0, kTotalW, kBannerH), cv::Scalar(22, 26, 32), cv::FILLED);
    cv::line(canvas, cv::Point(0, kBannerH - 1), cv::Point(kTotalW, kBannerH - 1), cv::Scalar(65, 75, 90), 1);

    int confirmedTiles = 0;
    for (bool ok : t.tileLatched) if (ok) ++confirmedTiles;

    const std::string line1 = cv::format(
        "SMART CAR LIVE POV | Link: %s | FPS: %.1f (%.1fms) | Lap: %d | Odom: %.1fm | v: %s",
        t.linkPhase.c_str(), t.fps, t.processingMs, t.lap, t.odomM,
        t.speedKnown ? cv::format("%.2fm/s", t.speedMps).c_str() : "--");
    cv::putText(canvas, line1, cv::Point(10, 19), cv::FONT_HERSHEY_SIMPLEX, 0.48,
                cv::Scalar(160, 225, 255), 1, cv::LINE_AA);

    const std::string obsShort = (t.obsColor != "NONE")
        ? cv::format("%s %.0fmm%s", t.obsColor.c_str(), t.obsDistMm, t.obsStable ? "*" : "")
        : "NONE";
    const std::string sudShort = !t.sudokuEnabled ? "OFF"
        : (t.hasSolution ? "4/4 SOLVED!"
           : cv::format("%d/4 (ack=0x%X)", confirmedTiles, static_cast<unsigned>(t.f407TileMask)));
    const bool debugPost = t.pathName == "POST_DEBUG";
    const bool postValid = debugPost && t.wire.tagId == 7 && (t.wire.validMask & vision_link::DistanceValid);
    const std::string txShort = debugPost
        ? (postValid ? cv::format("POST F%umm L%+dmm", static_cast<unsigned>(t.wire.distanceMm),
                                   static_cast<int>(t.wire.lateralMm)) : "WAIT POST")
        : (t.wire.validMask & vision_link::CurvatureValid)
        ? cv::format("k=%+.2f mask=%u", static_cast<double>(t.wire.curvatureMilli) * 0.001,
                     static_cast<unsigned>(t.wire.validMask))
        : cv::format("BLOCKED(m=%u)", static_cast<unsigned>(t.wire.validMask));
    const std::string line2 = cv::format(
        "Path: %s | Zebra: #%d%s | Obs: %s | Sudoku: %s | TX: %s",
        t.pathName.c_str(), t.zebraLaps, t.zebraConfirmed ? "[OK]" : (t.zebraEarlyDecel ? "[DECEL]" : ""),
        obsShort.c_str(), sudShort.c_str(), txShort.c_str());
    cv::putText(canvas, line2, cv::Point(10, 40), cv::FONT_HERSHEY_SIMPLEX, 0.46,
                cv::Scalar(135, 245, 165), 1, cv::LINE_AA);

    // ---- 2. 左侧 640x480 真彩色原视角 POV + AprilTag 实时边框 ----
    cv::Mat leftRoi = canvas(cv::Rect(0, kBannerH, kLeftW, kLeftH));
    if (!povFrame.empty()) {
        if (povFrame.cols == kLeftW && povFrame.rows == kLeftH) povFrame.copyTo(leftRoi);
        else cv::resize(povFrame, leftRoi, cv::Size(kLeftW, kLeftH));
    }
    const float sx = povFrame.empty() ? 1.f : (static_cast<float>(kLeftW) / static_cast<float>(povFrame.cols));
    const float sy = povFrame.empty() ? 1.f : (static_cast<float>(kLeftH) / static_cast<float>(povFrame.rows));
    for (std::size_t i = 0; i < t.visibleTagCorners.size() && i < t.visibleTagIds.size(); ++i) {
        const auto& q = t.visibleTagCorners[i];
        if (q.size() != 4) continue;
        std::array<cv::Point, 4> pts;
        cv::Point center(0, 0);
        for (int k = 0; k < 4; ++k) {
            pts[static_cast<std::size_t>(k)] = cv::Point(cvRound(q[static_cast<std::size_t>(k)].x * sx),
                                                         cvRound(q[static_cast<std::size_t>(k)].y * sy));
            center += pts[static_cast<std::size_t>(k)];
        }
        center.x /= 4; center.y /= 4;
        for (int k = 0; k < 4; ++k) {
            cv::line(leftRoi, pts[static_cast<std::size_t>(k)], pts[static_cast<std::size_t>((k + 1) % 4)],
                     cv::Scalar(255, 240, 40), 2, cv::LINE_AA);
        }
        const std::string tagLbl = cv::format("T%d", t.visibleTagIds[i]);
        cv::putText(leftRoi, tagLbl, center + cv::Point(-10, 5), cv::FONT_HERSHEY_SIMPLEX, 0.50,
                    cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::putText(leftRoi, tagLbl, center + cv::Point(-10, 5), cv::FONT_HERSHEY_SIMPLEX, 0.50,
                    cv::Scalar(255, 245, 60), 1, cv::LINE_AA);
    }
    if (t.wire.element == vision_link::Element::Tag) {
        const bool distOk = (t.wire.validMask & vision_link::DistanceValid) != 0;
        const std::string capTxt = distOk
            ? cv::format("SUDOKU 100RPM | TAG#%u %.2fm",
                         static_cast<unsigned>(t.wire.tagId),
                         static_cast<double>(t.wire.distanceMm) * 0.001)
            : cv::format("SUDOKU 100RPM | TAG#%u FAR",
                         static_cast<unsigned>(t.wire.tagId));
        const cv::Rect pill(kLeftW - 252, 8, 244, 26);
        cv::rectangle(leftRoi, pill, cv::Scalar(15, 115, 225), cv::FILLED);
        cv::rectangle(leftRoi, pill, cv::Scalar(80, 240, 255), 2);
        cv::putText(leftRoi, capTxt, cv::Point(pill.x + 8, pill.y + 18),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    } else if (t.wire.element == vision_link::Element::Ring) {
        const cv::Rect pill(kLeftW - 220, 8, 212, 26);
        cv::rectangle(leftRoi, pill, cv::Scalar(160, 80, 15), cv::FILLED);
        cv::rectangle(leftRoi, pill, cv::Scalar(255, 215, 70), 2);
        cv::putText(leftRoi, cv::format("RING PID/RPM | %s", bird::ringStateName(t.ring)),
                    cv::Point(pill.x + 8, pill.y + 18),
                    cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    } else if (t.pathName.find("YELLOW_BEZIER_VEDGE") != std::string::npos) {
        const cv::Rect pill(kLeftW - 216, 8, 208, 26);
        cv::rectangle(leftRoi, pill, cv::Scalar(18, 125, 165), cv::FILLED);
        cv::rectangle(leftRoi, pill, cv::Scalar(60, 230, 255), 2);
        cv::putText(leftRoi, "MEM-YEL COORD ACTIVE", cv::Point(pill.x + 8, pill.y + 18),
                    cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    }

    // ---- 3. 右上 360x252 鸟瞰 IPM + 虚拟车道（放大聚焦车前关键区）----
    cv::Mat birdRoi = canvas(cv::Rect(kLeftW, kBannerH, kRightW, kBirdPanelH));
    birdRoi.setTo(cv::Scalar(8, 10, 14));
    if (!birdFrame.empty()) {
        // 聚焦以车体与车前赛道为核心的 460x410 鸟瞰区，画面饱满清晰不空旷
        const int bx0 = std::clamp(90, 0, std::max(0, birdFrame.cols - 1));
        const int by0 = std::clamp(130, 0, std::max(0, birdFrame.rows - 1));
        const int bw = std::min(460, birdFrame.cols - bx0);
        const int bh = std::min(410, birdFrame.rows - by0);
        if (bw > 20 && bh > 20) {
            cv::Mat cropped = birdFrame(cv::Rect(bx0, by0, bw, bh));
            cv::resize(cropped, birdRoi, cv::Size(kRightW, kBirdPanelH), 0, 0, cv::INTER_AREA);
        } else {
            cv::resize(birdFrame, birdRoi, cv::Size(kRightW, kBirdPanelH));
        }
    }
    cv::rectangle(birdRoi, cv::Rect(0, 0, kRightW, 20), cv::Scalar(16, 20, 26), cv::FILLED);
    cv::putText(birdRoi, "BIRD-EYE IPM + VIRTUAL LANE", cv::Point(8, 14),
                cv::FONT_HERSHEY_SIMPLEX, 0.43, cv::Scalar(185, 225, 255), 1, cv::LINE_AA);

    // ---- 4. 右下左 204x228：6x6 实时数独盘面 + T0..T3 状态条 ----
    const int sudX0 = kLeftW;
    const int sudY0 = kBannerH + kBirdPanelH;
    cv::Mat sudRoi = canvas(cv::Rect(sudX0, sudY0, kSudokuW, kBottomH));
    sudRoi.setTo(cv::Scalar(16, 18, 22));
    bool anyLocalized = false;
    for (bool loc : t.tileLocalized) if (loc) anyLocalized = true;
    const std::string sudHdr = !t.sudokuEnabled ? "6x6 SUDOKU: OFF"
        : (t.hasSolution ? "6x6 SUDOKU: SOLVED!"
           : (confirmedTiles > 0 ? cv::format("6x6 SUDOKU: %d/4 LIVE", confirmedTiles)
              : (anyLocalized ? "6x6 SUDOKU: READING..." : "6x6 SUDOKU: 0/4 TILES")));
    const cv::Scalar sudHdrCol = t.hasSolution ? cv::Scalar(90, 255, 110)
        : ((confirmedTiles > 0 || anyLocalized) ? cv::Scalar(80, 230, 255) : cv::Scalar(170, 180, 195));
    cv::putText(sudRoi, sudHdr, cv::Point(10, 18), cv::FONT_HERSHEY_SIMPLEX, 0.44, sudHdrCol, 1, cv::LINE_AA);

    constexpr int kCell = 28;
    constexpr int kGridSize = kCell * 6; // 168
    const int gx0 = (kSudokuW - kGridSize) / 2;
    const int gy0 = 26;
    cv::rectangle(sudRoi, cv::Rect(gx0, gy0, kGridSize, kGridSize), cv::Scalar(30, 34, 40), cv::FILLED);
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
            const int idx = r * 6 + c;
            const std::uint8_t given = t.puzzle[static_cast<std::size_t>(idx)];
            const std::uint8_t prev = t.previewPuzzle[static_cast<std::size_t>(idx)];
            const std::uint8_t ans = t.hasSolution ? t.solution[static_cast<std::size_t>(idx)] : 0;
            const int cx = gx0 + c * kCell;
            const int cy = gy0 + r * kCell;
            if (given >= 1 && given <= 6) {
                cv::putText(sudRoi, std::to_string(given), cv::Point(cx + 8, cy + 21),
                            cv::FONT_HERSHEY_SIMPLEX, 0.62, cv::Scalar(245, 248, 255), 2, cv::LINE_AA);
            } else if (ans >= 1 && ans <= 6) {
                cv::putText(sudRoi, std::to_string(ans), cv::Point(cx + 8, cy + 21),
                            cv::FONT_HERSHEY_SIMPLEX, 0.62, cv::Scalar(90, 255, 105), 2, cv::LINE_AA);
            } else if (prev >= 1 && prev <= 6) {
                cv::putText(sudRoi, std::to_string(prev), cv::Point(cx + 8, cy + 21),
                            cv::FONT_HERSHEY_SIMPLEX, 0.60, cv::Scalar(255, 235, 95), 1, cv::LINE_AA);
            } else {
                cv::circle(sudRoi, cv::Point(cx + kCell / 2, cy + kCell / 2), 1, cv::Scalar(80, 88, 98), cv::FILLED);
            }
        }
    }
    for (int i = 0; i <= 6; ++i) {
        const bool major = (i == 0 || i == 3 || i == 6);
        const cv::Scalar col = major ? cv::Scalar(160, 210, 235) : cv::Scalar(70, 78, 90);
        const int th = major ? 2 : 1;
        cv::line(sudRoi, cv::Point(gx0 + i * kCell, gy0), cv::Point(gx0 + i * kCell, gy0 + kGridSize), col, th);
        cv::line(sudRoi, cv::Point(gx0, gy0 + i * kCell), cv::Point(gx0 + kGridSize, gy0 + i * kCell), col, th);
    }
    // T0..T3 状态胶囊标签
    const char* tileNames[4] = {"T0", "T1", "T2", "T3"};
    const int badgeY = gy0 + kGridSize + 8;
    const int badgeW = 44;
    for (int i = 0; i < 4; ++i) {
        const int bx = 8 + i * 48;
        const bool acked = (t.f407TileMask & (1U << i)) != 0;
        const bool latched = t.tileLatched[static_cast<std::size_t>(i)];
        const bool loc = t.tileLocalized[static_cast<std::size_t>(i)];
        const cv::Scalar bg = acked ? cv::Scalar(40, 145, 55)
            : (latched ? cv::Scalar(150, 130, 35)
               : (loc ? cv::Scalar(35, 120, 170) : cv::Scalar(42, 46, 54)));
        cv::rectangle(sudRoi, cv::Rect(bx, badgeY, badgeW, 18), bg, cv::FILLED);
        cv::putText(sudRoi, cv::format("%s%s", tileNames[i], acked ? "*" : (latched ? "+" : "")),
                    cv::Point(bx + 8, badgeY + 13), cv::FONT_HERSHEY_SIMPLEX, 0.40,
                    cv::Scalar(245, 250, 255), 1, cv::LINE_AA);
    }

    // ---- 5. 右下右 156x228：转向/横偏/航向实时条形仪 + 关键控制读数 ----
    cv::Mat gRoi = canvas(cv::Rect(kLeftW + kSudokuW, sudY0, kGaugeW, kBottomH));
    gRoi.setTo(cv::Scalar(20, 23, 28));
    auto drawBar = [&](int y, const std::string& lbl, float val, float maxAbs, const cv::Scalar& col) {
        cv::putText(gRoi, lbl, cv::Point(6, y), cv::FONT_HERSHEY_SIMPLEX, 0.37, cv::Scalar(215, 222, 232), 1, cv::LINE_AA);
        const int bx = 6, by = y + 4, bw = kGaugeW - 12, bh = 8;
        cv::rectangle(gRoi, cv::Rect(bx, by, bw, bh), cv::Scalar(42, 48, 56), cv::FILLED);
        const int mid = bx + bw / 2;
        cv::line(gRoi, cv::Point(mid, by), cv::Point(mid, by + bh), cv::Scalar(115, 125, 138), 1);
        const float norm = std::clamp(val / std::max(1e-4f, maxAbs), -1.f, 1.f);
        const int len = static_cast<int>(std::lround(norm * (bw * 0.5f)));
        if (len >= 0) cv::rectangle(gRoi, cv::Rect(mid, by + 1, std::max(1, len), bh - 2), col, cv::FILLED);
        else cv::rectangle(gRoi, cv::Rect(mid + len, by + 1, std::max(1, -len), bh - 2), col, cv::FILLED);
    };
    const float kShow = t.ppValid ? t.ppCurvature : 0.f;
    const float latCm = (postValid || (t.wire.validMask & vision_link::LateralValid))
        ? (static_cast<float>(t.wire.lateralMm) * 0.1f) : 0.f;
    const float hdgDeg = (t.wire.validMask & vision_link::HeadingValid)
        ? (static_cast<float>(t.wire.headingMrad) * 0.0572958f) : 0.f;
    drawBar(16, cv::format("Vis k: %+.2f /m", kShow), kShow, 4.0f, cv::Scalar(255, 80, 240));
    drawBar(42, cv::format("Lat: %+.1f cm", latCm), latCm, 25.f, cv::Scalar(255, 220, 60));
    drawBar(68, cv::format("Hdg: %+.1f deg", hdgDeg), hdgDeg, 35.f, cv::Scalar(70, 195, 255));

    int ty = 100;
    auto infoRow = [&](const std::string& txt, const cv::Scalar& col) {
        cv::putText(gRoi, txt, cv::Point(6, ty), cv::FONT_HERSHEY_SIMPLEX, 0.38, col, 1, cv::LINE_AA);
        ty += 18;
    };
    infoRow(cv::format("Ring: %s", bird::ringStateName(t.ring)),
            t.ring == bird::RingState::None ? cv::Scalar(185, 195, 208) : cv::Scalar(60, 225, 255));
    const char* cStr = t.cross == bird::CrossState::Begin ? "BEGIN" : (t.cross == bird::CrossState::In ? "IN" : "NONE");
    infoRow(cv::format("Cross: %s", cStr),
            t.cross == bird::CrossState::None ? cv::Scalar(185, 195, 208) : cv::Scalar(90, 255, 110));
    infoRow(cv::format("RecV: %.2f m/s", t.recSpeedMps), cv::Scalar(160, 235, 255));
    infoRow(cv::format("Zebra: #%d %.0fmm", t.zebraLaps, t.zebraFarMm),
            t.zebraConfirmed ? cv::Scalar(0, 255, 255) : cv::Scalar(185, 195, 208));
    infoRow(cv::format("Sud: %.1f ms", t.sudokuAsyncMs), cv::Scalar(180, 230, 190));
    const bool txOk = postValid || (t.wire.validMask & vision_link::CurvatureValid) != 0;
    infoRow(cv::format("TX: %s (m=%u)", txOk ? "VALID" : (debugPost ? "WAIT" : "BLOCK"), static_cast<unsigned>(t.wire.validMask)),
            txOk ? cv::Scalar(90, 255, 120) : cv::Scalar(70, 90, 255));
    infoRow(cv::format("Link: %s", t.linkPhase.c_str()),
            t.linkPhase == "BOUND" ? cv::Scalar(90, 255, 140) : cv::Scalar(80, 200, 255));

    // 面板分割细线
    cv::line(canvas, cv::Point(kLeftW, kBannerH), cv::Point(kLeftW, kTotalH), cv::Scalar(65, 75, 90), 1);
    cv::line(canvas, cv::Point(kLeftW, sudY0), cv::Point(kTotalW, sudY0), cv::Scalar(65, 75, 90), 1);
    cv::line(canvas, cv::Point(kLeftW + kSudokuW, sudY0), cv::Point(kLeftW + kSudokuW, kTotalH), cv::Scalar(65, 75, 90), 1);

    return canvas;
}
} // namespace debug_draw
