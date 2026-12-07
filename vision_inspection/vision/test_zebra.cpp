#include "img_handle.hpp"
#include "sudoku.hpp"
#include <iostream>
#include <stdexcept>
#include <string>

void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
    std::cout << "PASS: " << msg << '\n';
}

// 构造标准 45cm 赛道 + 9 条黑色斑马线（含贴边黑条，复现赛题实物图 1）。
cv::Mat makeZebraScene(double brightness = 1.0, bool touchRightEdge = true) {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
    cv::rectangle(frame, cv::Rect(150, 0, 340, 480), cv::Scalar(225, 225, 225), cv::FILLED);
    // 9 条黑条 + 9 条白条，纵跨 y=240..360
    const int xStart = 165;
    const int stride = 36;
    const int barW = 19;
    for (int i = 0; i < 9; ++i) {
        const int x0 = xStart + i * stride;
        const int w = (touchRightEdge && i == 8) ? (490 - x0) : barW;
        cv::rectangle(frame, cv::Rect(x0, 240, w, 120), cv::Scalar(28, 28, 30), cv::FILLED);
    }
    if (std::abs(brightness - 1.0) > 1e-3) frame.convertTo(frame, -1, brightness, 0.0);
    return frame;
}

// 构造 30x30cm 数独子块（4 条细格线 + 数字 + 对角 Tag36h11），必须不误报斑马线且白路不破洞。
cv::Mat makeSudokuOnRoadScene() {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
    cv::rectangle(frame, cv::Rect(150, 0, 340, 480), cv::Scalar(225, 225, 225), cv::FILLED);
    // 3x3 网格居中（留左右白边）
    const int g0 = 210, g1 = 430, y0 = 150, y1 = 370;
    const int stepX = (g1 - g0) / 3, stepY = (y1 - y0) / 3;
    for (int i = 0; i <= 3; ++i) {
        cv::line(frame, {g0 + i * stepX, y0}, {g0 + i * stepX, y1}, cv::Scalar(20, 20, 20), 3);
        cv::line(frame, {g0, y0 + i * stepY}, {g1, y0 + i * stepY}, cv::Scalar(20, 20, 20), 3);
    }
    const auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    cv::Mat m0, m1;
    cv::aruco::drawMarker(dict, 0, 44, m0, 1);
    cv::aruco::drawMarker(dict, 1, 44, m1, 1);
    cv::cvtColor(m0, m0, cv::COLOR_GRAY2BGR);
    cv::cvtColor(m1, m1, cv::COLOR_GRAY2BGR);
    m0.copyTo(frame(cv::Rect(162, 130, 44, 44)));
    m1.copyTo(frame(cv::Rect(434, 346, 44, 44)));
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
        const std::string txt(1, static_cast<char>('1' + ((r * 3 + c) % 6)));
        cv::putText(frame, txt, {g0 + c * stepX + 20, y0 + r * stepY + 52},
                    cv::FONT_HERSHEY_SIMPLEX, 1.3, cv::Scalar(20, 20, 20), 3, cv::LINE_AA);
    }
    return frame;
}

int main() {
    try {
        ProcessOptions opt;
        opt.mode = TrackMode::Hsv;
        opt.renderDiagnostics = false;
        opt.curvature = {true, true, true};
        opt.vehiclePoint = {285.f, 510.f};
        opt.lookaheadPx = 108.f;
        opt.frameDtSec = 1.f / 60.f;

        // 1. 斑马线（含贴边黑条）：必须两帧确认上报 FinishCandidate(7) + 保持直道巡线不断边、不误报十字/环岛/断路。
        const auto zebraImg = makeZebraScene(1.0, true);
        resetVisionState();
        const auto z1 = img_handle(zebraImg, false, opt);
        check(z1.seedFound && z1.pursuit.valid && z1.zebra.rawDetected && !z1.zebra.confirmed &&
              z1.cross == bird::CrossState::None && z1.ring == bird::RingState::None,
              "first zebra frame detects raw stripes while keeping road seed and straight pursuit intact");
        const auto z2 = img_handle(zebraImg, false, opt);
        check(z2.seedFound && z2.pursuit.valid && z2.zebra.confirmed && z2.zebra.risingEdge &&
              z2.zebra.lapCount == 1 &&
              z2.wireObservation.element == vision_link::Element::FinishCandidate &&
              (z2.wireObservation.validMask & vision_link::CurvatureValid) != 0 &&
              (z2.wireObservation.validMask & vision_link::DistanceValid) != 0,
              "second zebra frame confirms FinishCandidate(7) with distance and preserves CurvatureValid");
        // 冷却期内同一条斑马线不重复计圈
        const auto z3 = img_handle(zebraImg, false, opt);
        check(z3.zebra.confirmed && !z3.zebra.risingEdge && z3.zebra.lapCount == 1,
              "zebra lap counter respects cooldown and never double-counts one crossing");

        // 2. 暗光 0.65x 斑马线依然稳检且不断线
        resetVisionState();
        const auto dimZebra = makeZebraScene(0.65, true);
        (void)img_handle(dimZebra, false, opt);
        const auto dz2 = img_handle(dimZebra, false, opt);
        check(dz2.seedFound && dz2.pursuit.valid && dz2.zebra.confirmed,
              "dim 0.65x zebra crossing still bridges road mask and confirms FinishCandidate");

        // 3. 30x30cm 数独（格线 + 数字 + Tag36h11）：绝不可误报斑马线，同时白路种子与巡线保持完好
        resetVisionState();
        const auto sudokuRoad = makeSudokuOnRoadScene();
        FrameResult sr;
        for (int i = 0; i < 3; ++i) sr = img_handle(sudokuRoad, false, opt);
        check(sr.seedFound && sr.pursuit.valid && !sr.zebra.rawDetected && !sr.zebra.confirmed &&
              sr.wireObservation.element != vision_link::Element::FinishCandidate,
              "30x30cm Sudoku board with Tag36h11 bridges road mask cleanly and never false-triggers zebra");

        // 4. 冷却结束后（>3s）再次经过斑马线应计第 2 圈
        zebra::Stabilizer stab;
        zebra::Observation raw;
        raw.rawDetected = true;
        stab.update(raw, 0.05f);
        auto lap1 = stab.update(raw, 0.05f);
        check(lap1.confirmed && lap1.risingEdge && lap1.lapCount == 1, "stabilizer counts lap 1");
        zebra::Observation none;
        for (int i = 0; i < 65; ++i) stab.update(none, 0.05f); // 3.25s clear
        stab.update(raw, 0.05f);
        auto lap2 = stab.update(raw, 0.05f);
        check(lap2.confirmed && lap2.risingEdge && lap2.lapCount == 2, "stabilizer counts lap 2 after cooldown");

        std::cout << "All zebra crossing tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
