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

// 构造带左右两侧外部黑色固定胶带的斑马线场景（复现现场图：蓝底上粘黑胶带与斑马线相连/融合）。
cv::Mat makeZebraWithSideTapeScene(bool fusedWithOuterBars, int numBars = 7) {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
    // 带真实透视梯形的白色赛道（上窄下宽），两侧蓝底
    const std::vector<cv::Point> roadPoly{{150, 0}, {490, 0}, {540, 480}, {100, 480}};
    cv::fillConvexPoly(frame, roadPoly, cv::Scalar(225, 225, 225));
    // 斑马线纵跨 y=220..330
    for (int y = 220; y <= 330; ++y) {
        const double t = static_cast<double>(y) / 480.0;
        const int roadL = static_cast<int>(std::lround(150.0 + (100.0 - 150.0) * t));
        const int roadR = static_cast<int>(std::lround(490.0 + (540.0 - 490.0) * t));
        const int roadW = roadR - roadL + 1;
        const int margin = fusedWithOuterBars ? 0 : (roadW / 18);
        const int span = roadW - 2 * margin;
        const int slots = numBars * 2 - 1;
        for (int b = 0; b < numBars; ++b) {
            const int x0 = roadL + margin + (span * (b * 2)) / slots;
            const int x1 = roadL + margin + (span * (b * 2 + 1)) / slots;
            cv::line(frame, {x0, y}, {x1, y}, cv::Scalar(24, 24, 26), 1);
        }
    }
    // 左右赛道外侧蓝底上粘贴横向黑色固定胶带（纵跨 y=250..290，伸出赛道外 42 px）
    for (int y = 250; y <= 290; ++y) {
        const double t = static_cast<double>(y) / 480.0;
        const int roadL = static_cast<int>(std::lround(150.0 + (100.0 - 150.0) * t));
        const int roadR = static_cast<int>(std::lround(490.0 + (540.0 - 490.0) * t));
        cv::line(frame, {std::max(0, roadL - 42), y}, {roadL + (fusedWithOuterBars ? 4 : -1), y},
                 cv::Scalar(24, 24, 26), 1);
        cv::line(frame, {roadR - (fusedWithOuterBars ? 4 : -1), y}, {std::min(639, roadR + 42), y},
                 cv::Scalar(24, 24, 26), 1);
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

        // 1b. 现场回归：赛道左右两侧黑胶带（分离型与与最外侧黑条融合型）绝不能误触发 Cross，必须稳定检出斑马线且不外凸路掩膜！
        for (const bool fused : {false, true}) {
            resetVisionState();
            const auto tapeImg = makeZebraWithSideTapeScene(fused, 7);
            const auto t1 = img_handle(tapeImg, false, opt);
            const auto t2 = img_handle(tapeImg, false, opt);
            const int midY = 270;
            const double tr = static_cast<double>(midY) / 480.0;
            const int trueL = static_cast<int>(std::lround(150.0 + (100.0 - 150.0) * tr));
            const int trueR = static_cast<int>(std::lround(490.0 + (540.0 - 490.0) * tr));
            // 外部黑胶带中点（赛道外 25 px 处）绝不可被桥接成白色路掩膜
            const bool tapeNotBridged =
                t2.mask.at<uchar>(midY, trueL - 25) == 0 &&
                t2.mask.at<uchar>(midY, trueR + 25) == 0;
            check(t1.seedFound && t2.seedFound && t2.pursuit.valid &&
                  t1.cross == bird::CrossState::None && t2.cross == bird::CrossState::None &&
                  t2.ring == bird::RingState::None &&
                  t1.zebra.rawDetected && t2.zebra.confirmed &&
                  t2.wireObservation.element == vision_link::Element::FinishCandidate &&
                  tapeNotBridged,
                  fused ? "fused side black tape does not bulge mask, never triggers Cross, and confirms zebra"
                        : "side black tape tabs do not bulge mask, never triggers Cross, and confirms zebra");
        }

        // 2. 暗光 0.65x 斑马线依然稳检且不断线
        resetVisionState();
        const auto dimZebra = makeZebraScene(0.65, true);
        (void)img_handle(dimZebra, false, opt);
        const auto dz2 = img_handle(dimZebra, false, opt);
        check(dz2.seedFound && dz2.pursuit.valid && dz2.zebra.confirmed,
              "dim 0.65x zebra crossing still bridges road mask and confirms FinishCandidate");

        // 3. 30x30cm 数独（格线 + 数字 + Tag36h11）：绝不可误报斑马线，同时白路种子与巡线保持完好；
        //    数独状态开启时即使启用 MPC 也发布双边横向/航向位姿（bit0|bit1）供 F407 保持车身居中。
        resetVisionState();
        const auto sudokuRoad = makeSudokuOnRoadScene();
        ProcessOptions sudokuOpt = opt;
        sudokuOpt.enableMpc = true;
        sudokuOpt.sudokuZoneActive = true;
        sudokuOpt.curvature.publishPose = true;
        sudokuOpt.curvature.publishTrackCurvature = true;
        FrameResult sr;
        for (int i = 0; i < 3; ++i) sr = img_handle(sudokuRoad, false, sudokuOpt);
        check(sr.seedFound && !sr.singleEdge && sr.pursuit.valid && !sr.zebra.rawDetected && !sr.zebra.confirmed &&
              sr.wireObservation.element != vision_link::Element::FinishCandidate &&
              (sr.wireObservation.validMask & vision_link::LateralValid) != 0 &&
              (sr.wireObservation.validMask & vision_link::HeadingValid) != 0 &&
              (sr.wireObservation.validMask & vision_link::CurvatureValid) != 0,
              "30x30cm Sudoku board bridges double edges cleanly, never false-triggers zebra, and publishes bit0|bit1 pose in sudokuZoneActive");

        // 4. 顶灯反光黑条（HSV≈103,114,65, chroma=28）+ 透视斜边双侧 40px 融合黑固定胶带：
        //    验证反光黑条不被误判为蓝底（全 9 条完整检出）、红蓝边线零内凹/零外凸扭曲、绝不误报 Cross！
        {
            resetVisionState();
            cv::Mat glossy(480, 640, CV_8UC3, cv::Scalar(115, 52, 26));
            std::vector<cv::Point> roadPoly = {{210, 0}, {430, 0}, {590, 479}, {50, 479}};
            cv::fillConvexPoly(glossy, roadPoly, cv::Scalar(210, 210, 210));
            for (int y = 200; y <= 290; ++y) {
                const float t = y / 479.f;
                const int xL = cvRound(210.f + t * (50.f - 210.f));
                const int xR = cvRound(430.f + t * (590.f - 430.f));
                const int w = xR - xL;
                for (int b = 0; b < 9; ++b) {
                    const int bx0 = xL + (b * 2) * w / 17;
                    const int bx1 = xL + (b * 2 + 1) * w / 17;
                    cv::line(glossy, {bx0, y}, {bx1, y}, cv::Scalar(65, 52, 36), 1);
                }
                if (y >= 220 && y <= 275) {
                    cv::line(glossy, {xL - 40, y}, {xL, y}, cv::Scalar(55, 41, 23), 1);
                    cv::line(glossy, {xR, y}, {xR + 40, y}, cv::Scalar(55, 41, 23), 1);
                }
            }
            FrameResult gr;
            for (int i = 0; i < 3; ++i) gr = img_handle(glossy, false, opt);
            int maxEdgeErr = 0;
            for (int y : {210, 230, 250, 270, 285}) {
                const float t = y / 479.f;
                const int trueL = cvRound(210.f + t * (50.f - 210.f));
                const int trueR = cvRound(430.f + t * (590.f - 430.f));
                const uchar* mr = gr.mask.ptr<uchar>(y);
                int mL = -1, mR = -1;
                for (int x = 0; x < 640; ++x) if (mr[x]) { if (mL < 0) mL = x; mR = x; }
                maxEdgeErr = std::max(maxEdgeErr, std::max(std::abs(mL - trueL), std::abs(mR - trueR)));
            }
            check(gr.seedFound && gr.zebra.rawDetected && gr.zebra.confirmed &&
                  gr.zebra.maxBarsInRow == 9 && gr.zebra.matchingRows >= 40 &&
                  gr.cross == bird::CrossState::None && maxEdgeErr <= 3,
                  "glossy cool-LED zebra bars with 40px fused external black tape detect all 9 bars with <=3px straight edge error and zero Cross");
        }

        // 5. 冷却结束后（>3s）再次经过斑马线应计第 2 圈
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
