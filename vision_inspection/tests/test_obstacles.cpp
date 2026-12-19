#include "obstacle_detector.hpp"
#include "img_handle.hpp"
#include "post_debug.hpp"
#include <iostream>
#include <stdexcept>

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

cv::Mat scene() {
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
    cv::rectangle(image, cv::Rect(80, 0, 480, 480), cv::Scalar(220, 220, 220), cv::FILLED);
    return image;
}

obstacle::Detection findColor(const obstacle::Observation& o, obstacle::Color color) {
    for (const auto& d : o.candidates) if (d.color == color) return d;
    return {};
}

int main() {
    try {
        obstacle::Config c;
        check(c.valid(), "default obstacle configuration is valid");
        {
            using namespace vision_link;
            final_task::DebugPostDetector detector;
            F407Status status;
            status.hasV5 = true; status.lap = 2; status.state = F407State::Run;
            status.flags = Autonomous | SessionValid; status.boundSession = 73;
            status.motionFlags = 0x57;
            std::uint64_t now = 0;
            const auto frame = [&](const cv::Mat& bgr, unsigned ageMs = 12) {
                now += 67; // 15 fps
                return detector.process(bgr, {315.f,510.f}, false, status, ageMs, now);
            };
            cv::Mat floor(480,640,CV_8UC3,cv::Scalar::all(155));
            const auto disc = [&](cv::Scalar color, int x) {
                auto bgr = floor.clone();
                cv::ellipse(bgr,{x,160},{33,16},0,0,360,color,cv::FILLED);
                return bgr;
            };
            const auto yellow = disc({0,220,220},320);
            const auto green = disc({0,220,0},250);
            check(!frame(yellow).wireObservation.validMask && !frame(yellow).wireObservation.validMask,
                  "blank floor needs three confirmed images, not one detection");
            const auto y = frame(yellow);
            const auto& p = y.wireObservation;
            const auto bytes = encodeTrack(5,status.boundSession,10,p);
            check(!y.seedFound && !y.pursuit.valid && p.validMask == DistanceValid &&
                  p.element == Element::YellowObstacle && p.tagId == 7 &&
                  p.distanceMm >= 540 && p.distanceMm <= 555 && p.lateralMm < -40 && p.lateralMm > -55 &&
                  bytes[24] == 5 && bytes[25] == 7 && readU16(bytes.data()+14) == DistanceValid,
                  "yellow disc alone yields measured TYPE1 coordinates, no road command");
            check(!frame(floor).wireObservation.validMask && !frame(yellow).wireObservation.validMask,
                  "no extrapolation or stale reacquisition after a blank frame");
            (void)frame(yellow);
            check(!frame(yellow,161).wireObservation.validMask && !frame(yellow).wireObservation.validMask,
                  "expired request resets confirmation");
            (void)frame(yellow);
            ++status.motionEpoch;
            check(!frame(yellow).wireObservation.validMask, "new motion epoch cannot reuse earlier sightings");
            (void)frame(green); (void)frame(green);
            const auto g = frame(green).wireObservation;
            check(g.validMask == DistanceValid && g.element == Element::GreenObstacle &&
                  g.tagId == 7 && g.lateralMm > 0, "green disc uses positive left offset");
            const auto redDisc = disc({0,0,220},320);
            (void)frame(redDisc); (void)frame(redDisc);
            const auto r = frame(redDisc).wireObservation;
            check(r.validMask == DistanceValid && r.element == Element::RedObstacle &&
                  r.tagId == 7 && r.lateralMm < 0, "red disc also yields a blind-box post");
            now += 300;
            check(!frame(green).wireObservation.validMask, "camera stall clears old track");
            auto multiple = yellow.clone();
            cv::circle(multiple,{220,160},30,{0,220,0},cv::FILLED);
            bool rejectedAll = true;
            for (const auto& bad : {multiple,disc({0,220,0},100),
                    cv::Mat(480,640,CV_8UC3,cv::Scalar(0,220,220)),floor}) {
                for (int i=0;i<4;i++) {
                    const auto w = frame(bad).wireObservation;
                    rejectedAll &= !w.validMask && w.element == Element::None && w.tagId == 255;
                }
            }
            check(rejectedAll,"ambiguous, off-axis, solid yellow and empty floor never create posts");
        }
        auto image = scene();
        cv::circle(image, {150, 350}, 24, cv::Scalar(0, 0, 255), cv::FILLED);
        cv::circle(image, {320, 300}, 24, cv::Scalar(0, 220, 220), cv::FILLED);
        cv::circle(image, {490, 250}, 24, cv::Scalar(0, 220, 0), cv::FILLED);
        auto o = obstacle::detect(image, c);
        check(o.candidates.size() == 3, "red yellow green circles are detected separately");
        check(findColor(o, obstacle::Color::Red).center.y > findColor(o, obstacle::Color::Green).center.y,
              "nearest target is lower in the image");
        check(findColor(o, obstacle::Color::Red).confidence > 0.5,
              "round red target receives useful confidence");

        auto blank = scene();
        check(obstacle::detect(blank, c).candidates.empty(), "white road and blue background produce no obstacle");
        auto line = scene(); cv::rectangle(line, {300, 200}, {520, 230}, cv::Scalar(0, 220, 220), cv::FILLED);
        check(obstacle::detect(line, c).candidates.empty(), "long non-round color blob is rejected");
        /* 顶灯反光/运动模糊下的低饱和绿色扁椭圆（H=60 S=55 V=200，aspect≈2.9）仍应识别。 */
        {
            cv::Mat one(1, 1, CV_8UC3, cv::Scalar(60, 55, 200)), bgr;
            cv::cvtColor(one, bgr, cv::COLOR_HSV2BGR);
            const auto col = bgr.at<cv::Vec3b>(0, 0);
            auto lowGreen = scene();
            cv::ellipse(lowGreen, {320, 300}, {44, 15}, 0, 0, 360,
                        cv::Scalar(col[0], col[1], col[2]), cv::FILLED);
            const auto lg = obstacle::detect(lowGreen, c, {}, false);
            check(lg.hasPrimary && lg.primary.color == obstacle::Color::Green,
                  "low-saturation flat green ellipse is detected");
        }
        auto edge = scene(); cv::circle(edge, {15, 300}, 24, cv::Scalar(0, 0, 255), cv::FILLED);
        check(obstacle::detect(edge, c).candidates.empty(), "frame-edge target is rejected");
        auto small = scene(); cv::circle(small, {320, 300}, 2, cv::Scalar(0, 220, 0), cv::FILLED);
        check(obstacle::detect(small, c).candidates.empty(), "tiny color noise is rejected");
        bool rejected = false;
        try { auto bad = c; bad.morphKernel = 4; (void)obstacle::detect(image, bad); }
        catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "invalid detector configuration is rejected");

        obstacle::Stabilizer stabilizer(c);
        auto one = stabilizer.update(obstacle::detect(scene(), c));
        check(!one.hasPrimary, "stabilizer does not invent a target");
        auto targetFrame = scene(); cv::circle(targetFrame, {320, 350}, 24, cv::Scalar(0, 220, 220), cv::FILLED);
        auto first = stabilizer.update(obstacle::detect(targetFrame, c));
        check(first.hasPrimary && !first.primary.stable, "first candidate is not stable yet");
        auto second = stabilizer.update(obstacle::detect(targetFrame, c));
        auto third = stabilizer.update(obstacle::detect(targetFrame, c));
        check(third.hasPrimary && third.primary.stable && third.primary.hits >= 3,
              "three associated frames stabilize one target");
        auto miss = stabilizer.update(obstacle::detect(scene(), c));
        check(!miss.hasPrimary, "short disappearance does not invent a visible target");
        auto recovered = stabilizer.update(obstacle::detect(targetFrame, c));
        check(recovered.hasPrimary && recovered.primary.stable,
              "short disappearance allows the stable track to recover");
        for (int i = 0; i < c.maxMissedFrames + 1; ++i) miss = stabilizer.update(obstacle::detect(scene(), c));
        check(!miss.hasPrimary, "long disappearance removes stale track");

        // 同一帧出现两个位置相近的同色候选时，只能有一条轨迹被延续，
        // 否则另一条会被当成"再次命中"而虚增 hits（曾导致 1 帧就判稳定）。
        {
            obstacle::Stabilizer dup(c);
            auto anchor = scene();
            cv::circle(anchor, {320, 350}, 24, cv::Scalar(0, 220, 220), cv::FILLED);
            (void)dup.update(obstacle::detect(anchor, c)); // 建立唯一轨迹，hits=1

            // 手工构造两个相距 10 px 的黄色候选，二者都在关联距离内。
            obstacle::Observation pair;
            obstacle::Detection a;
            a.color = obstacle::Color::Yellow; a.center = {320.f, 350.f}; a.bbox = {296, 326, 48, 48};
            a.areaPx = 1800; a.circularity = 0.9; a.extent = 0.78; a.colorPurity = 0.99; a.confidence = 0.9;
            obstacle::Detection b = a;
            b.center = {330.f, 350.f};
            pair.candidates = {a, b};
            const auto merged = dup.update(pair);
            // 只允许一条候选延续旧轨迹（hits=2），另一条必须新建（hits=1）。
            check(merged.candidates.size() == 2, "two nearby same-colour candidates stay two tracks");
            int maxHits = 0;
            for (const auto& d : merged.candidates) maxHits = std::max(maxHits, d.hits);
            check(maxHits == 2, "a single old track is advanced once per frame");
            check(!merged.primary.stable || merged.primary.hits >= c.confirmationFrames,
                  "stability never comes from duplicate hits on one track");
        }

        // 端到端标定距离 + TYPE=1 有效位 + 三阶贝塞尔黄障绕行 + 场外红/黄过滤测试。
        {
            auto makeTrackFrame = [](const cv::Point& discPt, int discRadius, const cv::Scalar& discColor) {
                cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(180, 50, 20)); // 蓝底
                cv::rectangle(frame, cv::Rect(170, 0, 300, 480), cv::Scalar(225, 225, 225), cv::FILLED); // 白色赛道
                if (discRadius > 0) cv::circle(frame, discPt, discRadius, discColor, cv::FILLED);
                return frame;
            };

            // 1. 黄色路障（img_y=200 -> 约 394 mm）：连续 3 帧稳定输出 element=5, DistanceValid, distanceMm，
            //    并生成无碰撞三阶贝塞尔绕障路径；默认不抢 F407 entry_yaw，开启 yellowBezierSteer 时视觉输出绕行曲率。
            ProcessOptions opt;
            opt.mode = TrackMode::Hsv;
            opt.enableObstacle = true;
            opt.renderDiagnostics = false;
            opt.curvature.enabled = true;
            opt.vehiclePoint = {285.f, 510.f};
            opt.lookaheadPx = 108.f;

            const auto yellowFrame = makeTrackFrame({320, 200}, 22, cv::Scalar(0, 220, 220));
            resetVisionState();
            FrameResult r;
            for (int i = 0; i < 3; ++i) r = img_handle(yellowFrame, false, opt);
            check(r.obstacles.hasPrimary && r.obstacles.primary.stable && r.obstacles.primary.distanceValid,
                  "yellow obstacle stabilizes with valid calibrated bird-view distance");
            check(r.wireObservation.element == vision_link::Element::YellowObstacle &&
                  (r.wireObservation.validMask & vision_link::DistanceValid) != 0 &&
                  (r.wireObservation.validMask & vision_link::CurvatureValid) != 0,
                  "yellow obstacle publishes element=5 with BOTH DistanceValid and CurvatureValid");
            check(r.wireObservation.distanceMm >= 340 && r.wireObservation.distanceMm <= 450,
                  "yellow obstacle forward distance matches LUT calibration (~394 mm)");
            check(r.yellowBypass.valid && r.yellowBypass.minClearancePx >= 65.f &&
                  r.yellowBypass.bypassCenter.size() >= 15,
                  "cubic Bezier yellow bypass path is valid with safe lateral clearance");
            const int straightCurvMilli = r.wireObservation.curvatureMilli;

            // 开启 --yellow-bezier-steer：视觉直接按三阶贝塞尔向左绕障（左转为正 wire curvature）
            opt.yellowBezierSteer = true;
            resetVisionState();
            for (int i = 0; i < 3; ++i) r = img_handle(yellowFrame, false, opt);
            check(r.selectedSide == std::string("YELLOW_BEZIER_LEFT") &&
                  r.wireObservation.curvatureMilli > straightCurvMilli + 250,
                  "yellow-bezier-steer bends Pure Pursuit smoothly left around the yellow disc");

            // 2. 红色路障（img_y=250 -> 约 291 mm），且大面积近距薄件（radius=36, area~4000）不打穿 roadMask。
            opt.yellowBezierSteer = false;
            const auto redFrame = makeTrackFrame({320, 250}, 36, cv::Scalar(0, 0, 235));
            resetVisionState();
            for (int i = 0; i < 3; ++i) r = img_handle(redFrame, false, opt);
            check(r.seedFound && r.wireObservation.element == vision_link::Element::RedObstacle &&
                  (r.wireObservation.validMask & vision_link::DistanceValid) != 0 &&
                  r.wireObservation.distanceMm >= 240 && r.wireObservation.distanceMm <= 340,
                  "close large red obstacle keeps road seed intact and publishes calibrated ~291 mm distance");
            const auto encoded = vision_link::encodeTrack(10, 0x12345678, 15, r.wireObservation);
            const std::uint16_t wireDist = static_cast<std::uint16_t>((encoded[26] << 8) | encoded[27]);
            const std::uint16_t wireMask = static_cast<std::uint16_t>((encoded[14] << 8) | encoded[15]);
            check(encoded[24] == 6 && (wireMask & vision_link::DistanceValid) != 0 &&
                  wireDist == r.wireObservation.distanceMm,
                  "TYPE=1 wire bytes encode red element=6, DistanceValid bit3, and big-endian distanceMm");

            // 3. 赛道外远侧红/黄干扰物：被赛道走廊过滤，不误报路障。
            const auto offTrackRed = makeTrackFrame({75, 260}, 20, cv::Scalar(0, 0, 235));
            resetVisionState();
            for (int i = 0; i < 3; ++i) r = img_handle(offTrackRed, false, opt);
            check(r.wireObservation.element == vision_link::Element::None &&
                  (r.wireObservation.validMask & vision_link::DistanceValid) == 0,
                  "off-track red clutter outside white road corridor is rejected");

            // 4. 顶灯强反光黄盘（图3复现）：低饱和黄盘 + 顶部大块白色反光斑仍稳定检出并激活绕障。
            {
                auto glareYellow = makeTrackFrame({320, 210}, 24, cv::Scalar(155, 225, 225)); // S≈79→淡黄
                cv::ellipse(glareYellow, {320, 200}, {16, 10}, 0, 0, 360, cv::Scalar(242, 242, 242), cv::FILLED);
                opt.yellowBezierSteer = true;
                resetVisionState();
                for (int i = 0; i < 3; ++i) r = img_handle(glareYellow, false, opt);
                check(r.obstacles.hasPrimary && r.obstacles.primary.stable &&
                      r.obstacles.primary.color == obstacle::Color::Yellow &&
                      r.selectedSide == std::string("YELLOW_BEZIER_LEFT"),
                      "glare-washed yellow disc (Photo 3) still stabilizes and engages purple bypass");
            }

            // 5. 绕到摄像头外纯蓝区域（双白边全出画面，seedFound=false）：
            //    SE(2) 摄像头外虚拟绕障轨仍持续输出有效曲率，绝不发 TX:BLOCKED 也绝不误报断路 Gap！
            {
                cv::Mat allBlue(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                opt.yellowBezierSteer = true;
                opt.ringSpeedMps = 0.85f;
                opt.frameDtSec = 0.017f;
                resetVisionState();
                for (int i = 0; i < 3; ++i) r = img_handle(yellowFrame, false, opt);
                check(r.selectedSide == std::string("YELLOW_BEZIER_LEFT"),
                      "yellow bypass commits before entering off-camera blue zone");
                for (int i = 0; i < 5; ++i) r = img_handle(allBlue, false, opt);
                check(!r.seedFound && r.previewFound && r.pursuit.valid &&
                      r.selectedSide == std::string("YELLOW_BEZIER_VEDGE_L") &&
                      (r.wireObservation.validMask & vision_link::CurvatureValid) != 0 &&
                      r.wireObservation.element != vision_link::Element::Gap,
                      "off-camera blind-zone blue coast keeps publishing bypass curvature and never false-triggers Gap");
            }

            // 6. 静止摆车抗抽风回归测试（复现现场 4.4s 静止视频：v=0 + obstacleEvery=2 + dt=48ms 连跑 90 帧）：
            //    紫线绕障曲率必须稳如磐石，绝不允许假车速盲推导致 1.5s 周期跳变到 4.0/m 再复位穿盘！
            {
                ProcessOptions statOpt;
                statOpt.mode = TrackMode::Hsv;
                statOpt.enableObstacle = true;
                statOpt.obstacleEvery = 2;
                statOpt.yellowBezierSteer = true;
                statOpt.renderDiagnostics = false;
                statOpt.curvature.enabled = true;
                statOpt.vehiclePoint = {285.f, 510.f};
                statOpt.lookaheadPx = 120.f;
                statOpt.ringSpeedKnown = true;
                statOpt.ringSpeedMps = 0.0f;
                statOpt.frameDtSec = 0.048f;
                resetVisionState();
                float refK = 0.f;
                bool refSet = false;
                float maxDriftK = 0.f;
                bool anySpasmSide = false;
                for (int f = 0; f < 90; ++f) {
                    const auto sr = img_handle(yellowFrame, false, statOpt);
                    if (f >= 8) {
                        if (sr.selectedSide != std::string("YELLOW_BEZIER_LEFT")) anySpasmSide = true;
                        if (!refSet) { refK = sr.pursuit.curvature; refSet = true; }
                        maxDriftK = std::max(maxDriftK, std::abs(sr.pursuit.curvature - refK));
                    }
                }
                check(refSet && !anySpasmSide && maxDriftK < 0.02f && std::abs(refK) <= 4.01f,
                      "stationary yellow bypass holds rock-solid curve for 90 frames (4.3s) with zero spasm/reset");
                // 同样验证未接 F407 车速遥测（ringSpeedKnown=false）时，在台架静止面对黄障也绝不抽风重置！
                statOpt.ringSpeedKnown = false;
                resetVisionState();
                refSet = false; maxDriftK = 0.f; anySpasmSide = false;
                for (int f = 0; f < 90; ++f) {
                    const auto sr = img_handle(yellowFrame, false, statOpt);
                    if (f >= 8) {
                        if (sr.selectedSide != std::string("YELLOW_BEZIER_LEFT")) anySpasmSide = true;
                        if (!refSet) { refK = sr.pursuit.curvature; refSet = true; }
                        maxDriftK = std::max(maxDriftK, std::abs(sr.pursuit.curvature - refK));
                    }
                }
                check(refSet && !anySpasmSide && maxDriftK < 0.02f,
                      "standalone bench stationary yellow bypass (no speed telemetry) also has zero spasm/reset");
            }

            // 7. 记住黄色障碍坐标抗丢失测试（复现实车：看到黄障 5 帧后突然看不到黄障，画面变成干净双边线，
            //    持续 >1.5 s 期间紫线必须始终坚持绕过记住的黄障坐标，绝不直接回退到双边中线，直到物理越障清尾！）：
            {
                const auto cleanDualRoad = makeTrackFrame({0, 0}, 0, cv::Scalar(240, 240, 240));
                ProcessOptions memOpt;
                memOpt.mode = TrackMode::Hsv;
                memOpt.enableObstacle = true;
                memOpt.yellowBezierSteer = true;
                memOpt.renderDiagnostics = false;
                memOpt.curvature.enabled = true;
                memOpt.vehiclePoint = {285.f, 510.f};
                memOpt.lookaheadPx = 135.f;
                memOpt.ringSpeedKnown = true;
                memOpt.ringSpeedMps = 0.25f;
                memOpt.frameDtSec = 0.030f;
                resetVisionState();
                FrameResult mr;
                for (int f = 0; f < 5; ++f) mr = img_handle(yellowFrame, false, memOpt);
                check(mr.selectedSide == std::string("YELLOW_BEZIER_LEFT") && mr.yellowBypass.valid,
                      "yellow obstacle commits and remembers road coordinate");

                // 突然完全丢失黄障（变成双边白线），以 0.25 m/s 持续推进 50 帧（1.5 秒，走 0.375 m < sEndM）：
                // 每一帧都必须维持绕障紫线（YELLOW_BEZIER_VEDGE_L），绝不允许回退成双边中线！
                bool droppedPrematurely = false;
                for (int f = 0; f < 50; ++f) {
                    mr = img_handle(cleanDualRoad, false, memOpt);
                    if (mr.selectedSide != std::string("YELLOW_BEZIER_VEDGE_L") || !mr.yellowBypass.valid) {
                        droppedPrematurely = true;
                        break;
                    }
                }
                check(!droppedPrematurely,
                      "remembered yellow obstacle keeps purple bypass curve alive >1.5s even when dual white edges reappear");

                // 加速走完整个清尾 + 回切距离（sEndM ~ 1.1 m）后，自然退出绕障并恢复普通双边循迹。
                memOpt.ringSpeedMps = 0.90f;
                for (int f = 0; f < 60; ++f) mr = img_handle(cleanDualRoad, false, memOpt);
                check(mr.selectedSide != std::string("YELLOW_BEZIER_VEDGE_L") &&
                      mr.selectedSide != std::string("YELLOW_BEZIER_LEFT") && mr.seedFound,
                      "remembered yellow bypass cleanly hands back to dual-edge centerline once physically cleared");

                // 同样验证无 F407 速度遥测（ringSpeedKnown=false）时，丢失黄障 >1.2 s 也不会提前消失！
                memOpt.ringSpeedKnown = false;
                memOpt.ringSpeedMps = 0.f;
                memOpt.frameDtSec = 0.030f;
                resetVisionState();
                for (int f = 0; f < 5; ++f) mr = img_handle(yellowFrame, false, memOpt);
                bool droppedNoSpeed = false;
                for (int f = 0; f < 42; ++f) {
                    mr = img_handle(cleanDualRoad, false, memOpt);
                    if (mr.selectedSide != std::string("YELLOW_BEZIER_VEDGE_L") || !mr.yellowBypass.valid) {
                        droppedNoSpeed = true;
                        break;
                    }
                }
                check(!droppedNoSpeed,
                      "standalone yellow obstacle memory (no speed telemetry) persists >1.26s after yellow drops out");
            }

            // 8. 相同右上角白路：直道后有明确出口角点，弯道后只能按估计帧回正。
            {
                cv::Mat offTrack(480, 640, CV_8UC3, cv::Scalar(180, 50, 20)); // 纯蓝底
                cv::rectangle(offTrack, cv::Rect(420, 60, 190, 125), cv::Scalar(225, 225, 225), cv::FILLED);
                ProcessOptions recOpt;
                recOpt.mode = TrackMode::Hsv;
                recOpt.renderDiagnostics = false;
                recOpt.curvature.enabled = true;
                recOpt.singleEdgeTrusted = false;
                recOpt.vehiclePoint = {285.f, 510.f};
                recOpt.lookaheadPx = 108.f;
                resetVisionState();
                // 先喂 1 帧正常道路模拟已发车运行中，再切入跑飞画面。
                const auto goodRoad = makeTrackFrame({0, 0}, 0, cv::Scalar(225, 225, 225));
                (void)img_handle(goodRoad, false, recOpt);
                const auto recRes = img_handle(offTrack, false, recOpt);
                check(recRes.pursuit.valid && recRes.pursuit.curvature > 0.3f &&
                      (recRes.wireObservation.validMask & vision_link::CurvatureValid) != 0 &&
                      (recRes.wireObservation.validMask & vision_link::EstimatedCurvature) == 0 &&
                      recRes.wireObservation.curvatureMilli < -300 &&
                      recRes.selectedSide == "GAP_EXIT_REACQUIRE",
                      "after straight, measured gap corners recover to the right");
                resetVisionState();
                recOpt.curvature.publishSingleEdge = true;
                recOpt.frameDtSec = .05f;
                cv::Mat turn(480,640,CV_8UC3,cv::Scalar(180,50,20));
                cv::fillConvexPoly(turn, std::vector<cv::Point>{{520,0},{639,0},{639,230},{505,479},
                    {177,479},{245,305},{347,146}}, cv::Scalar(220,220,220));
                const auto before = img_handle(turn,false,recOpt);
                const auto drift = img_handle(offTrack,false,recOpt);
                check(before.pursuit.valid && before.pursuit.curvature > 1.f &&
                      drift.pursuit.valid && drift.pursuit.curvature > .3f &&
                      drift.selectedSide == "DRIFT_RECOVER_R" &&
                      (drift.wireObservation.validMask & vision_link::CurvatureValid) &&
                      (drift.wireObservation.validMask & vision_link::EstimatedCurvature) &&
                      drift.wireObservation.curvatureMilli < -300,
                      "at 20 FPS an isolated upper-right patch after a right bend is an estimated recovery");
            }
        }
        std::cout << "All obstacle tests passed. Color thresholds need venue calibration.\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
