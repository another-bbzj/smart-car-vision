#include "bird_view.hpp"
#include "img_handle.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>

// 断言失败立即退出，避免把补坏的边线当成可用结果。
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 构造一条"正常进入 + 在拐点处向外张开"的左边线（鸟瞰坐标，点从近端到远端）。
std::vector<cv::Point2f> crossLikeEdge() {
    std::vector<cv::Point2f> edge;
    for (int i = 0; i < 20; ++i) edge.emplace_back(200.f + i * 0.5f, 460.f - i * 5.f); // y 460 → 365
    for (int i = 1; i <= 10; ++i) edge.emplace_back(210.f + i * 8.f, 365.f - i * 5.f); // 拐点后外张
    return edge;
}

int main() {
    try {
        const auto edge = crossLikeEdge();
        const float cornerY = 360.f;
        const float targetY = 460.f - (80.f + 60.f); // 320：预瞄距离之外再留一段

        const auto filled = bird::extendEdgeFromCorner(edge, cornerY, targetY);
        // 补线会丢掉拐点之外张开的那段，所以要和"拐点前保留的点数"比较，而不是和原线总长比较。
        std::size_t keptCount = 0;
        for (const auto& p : edge) if (p.y >= cornerY) ++keptCount;
        check(filled.size() > keptCount, "edge shorter than the cross target is extended");
        check(filled.back().y <= targetY + 6.f, "extension reaches the requested forward target");

        // 拐点之后向外张开的那段必须被丢弃，不能留在参考线里。
        bool outwardKept = false;
        for (const auto& p : filled) if (p.x > 250.f) outwardKept = true;
        check(!outwardKept, "outward-opening part beyond the corner is dropped");

        // 延长方向应基本向前：y 单调减小（允许 1 px 容差）。
        bool monotonic = true;
        for (std::size_t i = 1; i < filled.size(); ++i)
            if (filled[i].y > filled[i - 1].y + 1.f) monotonic = false;
        check(monotonic, "extended edge keeps moving forward without folding back");

        // 边线已经足够长时不补线：目标点在现有远端之后，结果应与原线完全一致。
        const auto alreadyLong = bird::extendEdgeFromCorner(edge, 300.f, 310.f);
        check(alreadyLong == edge, "no extension when the edge already covers the target");
        check(bird::extendEdgeFromCorner(edge, cornerY, 500.f) == edge,
              "target behind the corner needs no filling");

        // 点数太少、无法估计走向时不补。
        std::vector<cv::Point2f> tiny{{200.f, 460.f}, {201.f, 455.f}};
        check(bird::extendEdgeFromCorner(tiny, 455.f, 300.f) == tiny,
              "too few points to estimate a direction, edge returned unchanged");

        // 走向几乎水平时不补，避免把边线补歪。
        std::vector<cv::Point2f> sideways;
        for (int i = 0; i < 20; ++i) sideways.emplace_back(100.f + i * 10.f, 460.f - i * 0.2f);
        check(bird::extendEdgeFromCorner(sideways, 456.f, 320.f) == sideways,
              "sideways direction is rejected instead of guessing");

        // fitPoints 非法时返回原线。
        check(bird::extendEdgeFromCorner(edge, cornerY, targetY, 1) == edge,
              "invalid fitPoints returns the original edge");

        // 延长距离上限：目标很远时不会无限延长。
        const auto capped = bird::extendEdgeFromCorner(edge, cornerY, -1000.f, 10, 40.f);
        float length = 0.f;
        for (std::size_t i = 1; i < capped.size(); ++i)
            length += static_cast<float>(cv::norm(capped[i] - capped[i - 1]));
        check(length <= static_cast<float>(cv::norm(edge.back() - edge.front())) + 40.f + 1.f,
              "maximum extension distance caps runaway growth");

        // 主链路回归：普通直道不触发补线，预瞄仍有效。
        cv::Mat straight(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
        cv::rectangle(straight, cv::Rect(200, 0, 240, 480), cv::Scalar(220, 220, 220), cv::FILLED);
        ProcessOptions options;
        options.mode = TrackMode::Hsv;
        options.renderDiagnostics = false;
        resetVisionState();
        const auto plain = img_handle(straight, false, options);
        check(plain.seedFound && plain.previewFound && !plain.crossFilled,
              "ordinary straight road keeps a valid preview and is not treated as a cross");

        // 关闭开关时行为应与旧版一致。
        ProcessOptions noFill = options;
        noFill.crossFill = false;
        resetVisionState();
        const auto disabled = img_handle(straight, false, noFill);
        check(disabled.seedFound && disabled.previewFound && !disabled.crossFilled,
              "cross filling can be disabled without breaking ordinary tracking");

        // 量化效果：边线在路口内变短时，补线让预瞄点重新达到设定的预瞄距离。
        // 不补线时 findPreviewPoint 会退回线的末端，预瞄距离只有实际线长。
        std::vector<cv::Point2f> shortEdge;
        for (int i = 0; i < 9; ++i) shortEdge.emplace_back(200.f + i * 0.3f, 460.f - i * 5.f); // y 460 → 420
        const auto shortFilled = bird::extendEdgeFromCorner(shortEdge, 420.f, targetY);
        const auto centerShort = bird::offsetToCenter(shortEdge, config::kRoadHalfWidth, +1);
        const auto centerFilled = bird::offsetToCenter(shortFilled, config::kRoadHalfWidth, +1);
        cv::Point2f vehicleA(300.f, 460.f), vehicleB(300.f, 460.f);
        cv::Point2f previewShort, previewFilled;
        const bool foundShort = bird::findPreviewPoint(centerShort, vehicleA, previewShort, config::kLookahead);
        const bool foundFilled = bird::findPreviewPoint(centerFilled, vehicleB, previewFilled, config::kLookahead);
        check(foundShort && foundFilled, "preview point is found on both short and filled centre lines");
        const float shortDistance = static_cast<float>(cv::norm(previewShort - cv::Point2f(300.f, 460.f)));
        const float filledDistance = static_cast<float>(cv::norm(previewFilled - cv::Point2f(300.f, 460.f)));
        check(shortDistance < 55.f && filledDistance > 70.f,
              "filling restores the lookahead that a short cross edge would collapse");

        // 补线裁掉张开段后点数会变小，"是否补线"必须以前伸距离判定，
        // 否则调试时会误报 cross_filled=0。
        std::size_t keptShort = 0;
        for (const auto& p : shortEdge) if (p.y >= 420.f) ++keptShort;
        check(shortFilled.size() > keptShort && shortFilled.back().y < shortEdge.back().y - 1.f,
              "short edge is genuinely extended forward even though the tail is dropped");

        // 左右镜像：对侧是一条可用直线，但没角点；实际选线必须使用补过的那一侧。
        const auto leftOpening = bird::resamplePoints({{204, 460}, {204, 410}, {134, 410}, {134, 280}}, 5.f);
        const auto rightOpening = bird::resamplePoints({{396, 460}, {396, 410}, {466, 410}, {466, 280}}, 5.f);
        const auto leftStraight = bird::resamplePoints({{204, 460}, {204, 345}}, 5.f);
        const auto rightStraight = bird::resamplePoints({{396, 460}, {396, 345}}, 5.f);
        for (bool useLeft : {true, false}) {
            const auto& left = useLeft ? leftOpening : leftStraight;
            const auto& right = useLeft ? rightStraight : rightOpening;
            cv::Point2f leftCorner, rightCorner;
            float leftAngle = 0.f, rightAngle = 0.f;
            const bool leftHas = bird::findCorner(left, leftCorner, leftAngle);
            const bool rightHas = bird::findCorner(right, rightCorner, rightAngle);
            check(leftHas == useLeft && rightHas != useLeft,
                  "fixture has a detectable angle on only one side");
            check(!bird::detectCross(left, right, leftCorner, rightCorner),
                  "one corner does not confirm a cross");
            std::vector<cv::Point2f> filledL, filledR;
            const auto flags = bird::fillCrossCorners(left, right, leftHas, leftCorner, rightHas,
                                                      rightCorner, 460.f - (config::kLookahead + 60.f),
                                                      filledL, filledR);
            check(flags.left == useLeft && flags.right != useLeft,
                  "only the edge with a corner is filled, even if its opening tail reaches farther");
            const auto centerL = bird::offsetToCenter(flags.left ? filledL : left, config::kRoadHalfWidth, +1);
            const auto centerR = bird::offsetToCenter(flags.right ? filledR : right, config::kRoadHalfWidth, -1);
            const auto pick = bird::selectSingleCrossFill(flags.left, flags.right, centerL, centerR);
            check(pick.line == (useLeft ? &centerL : &centerR), "centre selection prefers the filled side");
            const cv::Point2f vehicle(300.f, 460.f); // 合成直道的中线是 x=300，独立于装车参考点。
            cv::Point2f target;
            check(pick.line && bird::findPreviewPoint(*pick.line, vehicle, target, config::kLookahead) &&
                  std::abs(target.x - 300.f) < 1.f && vehicle.y - target.y >= config::kLookahead,
                  "preview reaches the lookahead along the straightened centre line");
        }

        // 十字使用双角点；单角加对侧长直使用环岛候选。
        {
            const auto leftRightAngle = bird::resamplePoints({{204, 460}, {204, 350}, {134, 350}, {134, 240}}, 5.f);
            const auto rightStraight = bird::resamplePoints({{396, 460}, {396, 220}}, 5.f);
            cv::Point2f leftCorner, rightCorner;
            check(!bird::detectCross(leftRightAngle, rightStraight, leftCorner, rightCorner) &&
                      bird::detectLeftRingBegin(leftRightAngle, rightStraight, leftCorner),
                  "single corner and long opposite straight are not classified as a cross");
            const auto rightAngleAbove = bird::resamplePoints({{396, 460}, {396, 240}, {466, 240}, {466, 120}}, 5.f);
            check(!bird::detectCross(leftRightAngle, rightAngleAbove, leftCorner, rightCorner) &&
                      !bird::detectLeftRingBegin(leftRightAngle, rightAngleAbove, leftCorner),
                  "corners at different distances do not create a cross or a ring");
        }
        {
            // 同一入口先只露出下角，随后才出现上方可追踪的边缘。
            cv::Mat scene(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::fillPoly(scene, std::vector<std::vector<cv::Point>>{
                {{225, 0}, {639, 0}, {639, 419}, {530, 392}, {551, 479}, {45, 479}}},
                cv::Scalar(220, 220, 220));
            ProcessOptions options;
            options.mode = TrackMode::Hsv;
            options.renderDiagnostics = false;
            for (bool mirror : {false, true}) {
                if (mirror) cv::flip(scene, scene, 1);
                resetVisionState();
                const auto first = img_handle(scene, false, options);
                const auto ring = mirror ? bird::RingState::LeftBegin : bird::RingState::RightBegin;
                const char* waitSide = mirror ? "LEFT_RING_WAIT" : "RIGHT_RING_WAIT";
                const char* sealSide = mirror ? "LEFT_RING_SEAL" : "RIGHT_RING_SEAL";
                check(first.cross == bird::CrossState::None && first.ring == bird::RingState::None &&
                      !first.crossFilled && first.previewFound &&
                          first.selectedSide == waitSide,
                      "lower corner alone remains a candidate and does not claim the cross state");
                auto upperStraight = scene.clone();
                cv::rectangle(upperStraight, {mirror ? 0 : 465, 45, 175, 140},
                              cv::Scalar(35, 35, 35), cv::FILLED);
                const auto unconfirmed = img_handle(upperStraight, false, options);
                check(unconfirmed.ring == bird::RingState::None,
                      "a far straight edge is not accepted as the ring upper corner");
                auto upperVisible = scene.clone();
                cv::ellipse(upperVisible, {mirror ? 32 : 607, 112}, {201, 68},
                            mirror ? -20 : 20, 0, 360, cv::Scalar(35, 35, 35), cv::FILLED);
                const auto ready = img_handle(upperVisible, false, options);
                check(ready.cross == bird::CrossState::None && ready.ring == ring &&
                          ready.previewFound && ready.pursuit.valid &&
                          (ready.selectedSide == waitSide || ready.selectedSide == sealSide),
                      "a visible far opening is remembered without steering into the ring");
                const auto interrupted = img_handle(scene, false, options);
                check(interrupted.ring == ring && interrupted.pursuit.valid &&
                          interrupted.selectedSide == waitSide && interrupted.previewFound,
                      "a dropout before the opening keeps the straight approach");
                for (int i = 0; i < 3; ++i) {
                    const auto waiting = img_handle(upperVisible, false, options);
                    check(waiting.ring == ring && (waiting.selectedSide == waitSide || waiting.selectedSide == sealSide),
                          "additional frames with a distant opening do not trigger the turn");
                }

                // Reconstructed outline from the later camera image: no near L corner,
                // only a continuous arc on the former corner side.
                cv::Mat arcOnly(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                cv::fillConvexPoly(arcOnly, std::vector<cv::Point>{
                    {210, 0}, {639, 0}, {639, 479}, {25, 479}}, cv::Scalar(220, 220, 220));
                cv::fillPoly(arcOnly, std::vector<std::vector<cv::Point>>{{
                    {639, 87}, {509, 91}, {459, 103}, {427, 130}, {419, 157}, {425, 185},
                    {439, 212}, {460, 239}, {488, 266}, {523, 293}, {566, 320}, {624, 347},
                    {639, 353}}}, cv::Scalar(180, 50, 20));
                if (mirror) cv::flip(arcOnly, arcOnly, 1);
                options.vehiclePoint = {mirror ? 351.f : 289.f, 513.f};
                options.lookaheadPx = 80.f;
                resetVisionState();
                const auto isolated = img_handle(arcOnly, false, options);
                check(isolated.ring == bird::RingState::None,
                      "arc and a straight edge do not enter a ring without preceding evidence");
                resetVisionState();
                (void)img_handle(scene, false, options);
                const cv::Mat briefLoss(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                for (int frame = 0; frame < 6; ++frame) (void)img_handle(briefLoss, false, options);
                const auto resumed = img_handle(arcOnly, false, options);
                check(resumed.ring == ring &&
                      resumed.pursuit.valid && resumed.selectedSide == waitSide,
                      "reacquiring an arc in BEGIN still uses the straight approach");
                const auto missingNear = img_handle(briefLoss, false, options);
                check(missingNear.ring == ring && missingNear.selectedSide == waitSide && !missingNear.pursuit.valid,
                      "a missing opening frame keeps the approach without issuing a turn");
                const auto entered = img_handle(arcOnly, false, options);
                check(entered.ring == (mirror ? bird::RingState::LeftIn : bird::RingState::RightIn) &&
                          entered.pursuit.valid &&
                          (mirror ? entered.pursuit.curvature < 0.f : entered.pursuit.curvature > 0.f),
                      "the first usable close opening frame triggers the correct turn");

                const auto running = mirror ? bird::RingState::LeftRunning : bird::RingState::RightRunning;
                const std::string ringSide = mirror ? "LEFT_RING" : "RIGHT_RING";
                check(img_handle(arcOnly, false, options).ring == entered.ring,
                      "one measured bend does not advance beyond entering");
                check(img_handle(briefLoss, false, options).ring == entered.ring,
                      "a single held turn does not advance the entering phase");
                check(img_handle(arcOnly, false, options).ring == running,
                      "the second measured inner turn advances to running despite one missing frame");

                auto controlOptions = options;
                controlOptions.singleEdgeTrusted = true;
                controlOptions.curvature = {true, true, true};
                cv::Mat outerOnly(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                cv::fillConvexPoly(outerOnly, std::vector<cv::Point>{
                    {210, 0}, {639, 0}, {639, 479}, {25, 479}}, cv::Scalar(220, 220, 220));
                if (mirror) cv::flip(outerOnly, outerOnly, 1);
                resetVisionState();
                ringMachine.state = running;
                const auto onArc = img_handle(arcOnly, false, controlOptions);
                check(onArc.ring == running && onArc.selectedSide == ringSide && onArc.pursuit.valid,
                      "running prefers the visible inner edge");
                const auto drop = img_handle(outerOnly, false, controlOptions);
                check(drop.ring == running && drop.singleEdge && drop.selectedSide == ringSide + "_HOLD" &&
                          drop.pursuit.valid && drop.pursuit.curvature == onArc.pursuit.curvature &&
                          !drop.previewFound,
                      "a straight outside edge cannot override the turn when the inner edge drops");
                check((drop.wireObservation.validMask & vision_link::EstimatedCurvature) != 0,
                      "the held turn is marked estimated even with trusted single edge enabled");
                const auto recovered = img_handle(arcOnly, false, controlOptions);
                check(recovered.ring == running && recovered.selectedSide == ringSide && recovered.previewFound,
                      "returning inner edge resumes the ring path without resetting the state");

                cv::Mat markedScene(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                cv::fillPoly(markedScene, std::vector<std::vector<cv::Point>>{{
                    {290, 0}, {640, 0}, {640, 480}, {75, 480}, {90, 410},
                    {115, 340}, {156, 240}, {198, 125}, {233, 38}}}, cv::Scalar(220, 220, 220));
                cv::fillPoly(markedScene, std::vector<std::vector<cv::Point>>{
                    {{443, 18}, {598, 26}, {640, 8}, {640, 90}, {583, 76},
                     {527, 72}, {480, 73}, {448, 77}, {429, 39}},
                    {{640, 185}, {609, 195}, {583, 222}, {563, 254}, {550, 293},
                     {548, 339}, {556, 375}, {577, 424}, {606, 480}, {640, 480}}},
                    cv::Scalar(180, 50, 20));
                if (mirror) cv::flip(markedScene, markedScene, 1);
                resetVisionState();
                const auto ordinary = img_handle(markedScene, false, controlOptions);
                check(ordinary.ring == bird::RingState::None &&
                          ordinary.selectedSide != ringSide + "_OUTER_BRIDGE",
                      "the marked topology alone cannot override ordinary tracking");
                ringMachine.state = running;
                const auto outerBridge = img_handle(markedScene, false, controlOptions);
                check(outerBridge.ring == running && outerBridge.selectedSide == ringSide + "_OUTER_BRIDGE" &&
                          outerBridge.pursuit.valid && (mirror ? outerBridge.pursuit.curvature < 0.f
                                                               : outerBridge.pursuit.curvature > 0.f),
                      "a marked outer opening connects to the near edge and guides the ring turn");

                (void)img_handle(arcOnly, false, controlOptions);
                for (int i = 0; i < 4; ++i) (void)img_handle(outerOnly, false, controlOptions);
                const auto stale = img_handle(outerOnly, false, controlOptions);
                check(stale.ring == running && stale.selectedSide == ringSide + "_LOST" && !stale.pursuit.valid &&
                          (stale.wireObservation.validMask & vision_link::CurvatureValid) == 0,
                      "a sustained outer straight never becomes a valid ring turn");

                (void)img_handle(arcOnly, false, controlOptions);
                for (int i = 0; i < 6; ++i) (void)img_handle(briefLoss, false, controlOptions);
                const auto resumeRunning = img_handle(arcOnly, false, controlOptions);
                check(resumeRunning.ring == running && resumeRunning.selectedSide == ringSide,
                      "an inner arc returning after six lost frames reconnects to the running phase");
                for (int i = 0; i < 11; ++i)
                    check(img_handle(briefLoss, false, controlOptions).ring == running,
                          "short complete line loss preserves the running phase");
                check(img_handle(briefLoss, false, controlOptions).ring == bird::RingState::None,
                      "persistent loss of both edges releases the ring phase");
                resetVisionState();
                (void)img_handle(scene, false, options);
                ringMouth.expiresAt = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
                check(img_handle(arcOnly, false, options).ring == bird::RingState::None,
                      "expired mouth evidence cannot claim the same arc");

                resetVisionState();
                const auto out = mirror ? bird::RingState::LeftOut : bird::RingState::RightOut;
                ringMachine.state = out;
                const auto missingExit = img_handle(briefLoss, false, options);
                check(missingExit.ring == out && missingExit.pursuit.valid &&
                          (mirror ? -1.f : 1.f) * missingExit.pursuit.curvature >= 2.6f &&
                          missingExit.selectedSide == (mirror ? "LEFT_RING_EXIT_FORCED" : "RIGHT_RING_EXIT_FORCED"),
                      "missing geometry uses a bounded exit turn without relocking on the inner circle");
                ringMachine.stateTimeSec = 1.8f;
                const auto expiredExit = img_handle(briefLoss, false, options);
                check(!expiredExit.pursuit.valid &&
                          expiredExit.selectedSide == (mirror ? "LEFT_RING_EXIT_LOST" : "RIGHT_RING_EXIT_LOST"),
                      "missing geometry cannot sustain a forced exit beyond 1.8 seconds");

                // 斜着接近十字时也可能先看到单角。随后双角点到齐，必须丢弃之前的环岛候选。
                resetVisionState();
                (void)img_handle(scene, false, options);
                ringMachine.state = ring;
                cv::Mat crossing(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                cv::fillConvexPoly(crossing, std::vector<cv::Point>{
                    {210, 0}, {430, 0}, {526, 479}, {114, 479}}, cv::Scalar(220, 220, 220));
                cv::rectangle(crossing, {0, 345, 640, 45}, cv::Scalar(220, 220, 220), cv::FILLED);
                (void)img_handle(crossing, false, options);
                const auto cross = img_handle(crossing, false, options);
                check(cross.cross == bird::CrossState::Begin && cross.ring == bird::RingState::None &&
                          cross.crossFilled, "paired cross corners take priority over a pending ring");
                check(cross.selectedSide == "CROSS_FAR_BRIDGE" && cross.previewFound,
                      "crossing connects both lower corners to the measured far exit");
            }
        }
        {
            const auto inner = bird::resamplePoints({{204, 460}, {204, 395}, {208, 328}}, 5.f);
            const auto outer = bird::resamplePoints({{396, 460}, {396, 395}, {431, 395}, {433, 255}}, 5.f);
            const auto flip = [](std::vector<cv::Point2f> points) {
                for (auto& point : points) point.x = 600.f - point.x;
                return points;
            };
            for (bool leftRing : {true, false}) {
                const auto repaired = buildMeasuredRingExit(leftRing ? inner : flip(inner),
                    leftRing ? outer : flip(outer), {leftRing ? 396.f : 204.f, 395.f}, leftRing);
                check(repaired.left.size() >= 12 && repaired.left.size() == repaired.right.size() &&
                          repaired.center.size() >= 12,
                      "both sides of the ring have two independent repaired exit boundaries");
                const auto& repairedOuter = leftRing ? repaired.right : repaired.left;
                const auto& repairedInner = leftRing ? repaired.left : repaired.right;
                const float farX = leftRing ? outer.back().x : 600.f - outer.back().x;
                const float expectedCenter = farX + (leftRing ? -1.f : +1.f) * config::kRoadHalfWidth;
                check(repairedInner.front().x == (leftRing ? 204.f : 396.f) &&
                          repairedOuter.front().x == (leftRing ? 396.f : 204.f) &&
                          repairedOuter.back().y < repairedOuter.front().y &&
                          std::abs(repairedOuter.back().x - farX) < 8.f &&
                          std::abs(repaired.center.back().x - expectedCenter) < 8.f,
                      "both exit boundaries connect to the outgoing straight and define its center");

                const cv::Point2f car(300.f, 513.f);
                const auto pursuit = control::calculatePurePursuit(car, repaired.center[12],
                    config::kMetersPerPixel, config::kWheelBaseMeters);
                const auto out = leftRing ? bird::RingState::LeftOut : bird::RingState::RightOut;
                resetVisionState();
                ringMachine.state = out;
                ringExitMemory = {out, repaired, pursuit, std::chrono::steady_clock::now(), 0};
                ProcessOptions exitOptions;
                exitOptions.mode = TrackMode::Hsv;
                exitOptions.vehiclePoint = car;
                exitOptions.curvature = {true, true, true};
                exitOptions.singleEdgeTrusted = true;
                const cv::Mat missing(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                const auto held = img_handle(missing, false, exitOptions);
                const auto& overlay = held.birdImage;
                const cv::Vec3b orange(0, 165, 255);
                check(held.ring == out &&
                          held.selectedSide == (leftRing ? "LEFT_RING_EXIT_HOLD" : "RIGHT_RING_EXIT_HOLD") &&
                          held.pursuit.valid && held.pursuit.curvature == pursuit.curvature &&
                          !held.previewFound &&
                          (held.wireObservation.validMask & vision_link::EstimatedCurvature) != 0 &&
                          overlay.at<cv::Vec3b>(460, 204) == orange && overlay.at<cv::Vec3b>(460, 396) == orange,
                      "a lost exit frame keeps both overlays and sends only estimated curvature");
                check(img_handle(missing, false, exitOptions).pursuit.valid,
                      "the second consecutive lost exit frame can still hold");
                const auto expired = img_handle(missing, false, exitOptions);
                const auto forcedSide = leftRing ? "LEFT_RING_EXIT_FORCED" : "RIGHT_RING_EXIT_FORCED";
                check(expired.ring == out && expired.selectedSide == forcedSide &&
                          expired.pursuit.valid && !ringExitMemory.pursuit.valid &&
                          (expired.wireObservation.validMask & vision_link::EstimatedCurvature) != 0,
                      "the third lost exit frame replaces the expired hold with an estimated turn");
                ringExitMemory = {out, repaired, pursuit,
                    std::chrono::steady_clock::now() - std::chrono::milliseconds(101), 0};
                check(img_handle(missing, false, exitOptions).selectedSide == forcedSide &&
                          !ringExitMemory.pursuit.valid,
                      "the exit hold also expires by elapsed time");
            }
            const auto sideBranch = bird::resamplePoints({{396, 460}, {396, 395}, {570, 395}}, 5.f);
            check(buildMeasuredRingExit(inner, sideBranch, {396.f, 395.f}, true).center.empty(),
                  "a lateral branch is not filled as an exit");
        }

        {
            // 重建现场截图：先见近角与岛缘，远端外角到达后只有一帧可用。
            cv::Mat approach(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::fillPoly(approach, std::vector<std::vector<cv::Point>>{{
                {238, 0}, {180, 89}, {135, 193}, {95, 296}, {64, 397}, {37, 480}, {640, 480}, {640, 0}}}, cv::Scalar(220, 220, 220));
            cv::fillPoly(approach, std::vector<std::vector<cv::Point>>{
                {{640, 80}, {606, 63}, {568, 48}, {531, 39}, {493, 39}, {454, 47}, {426, 59}, {417, 72}, {419, 85}, {429, 100}, {455, 123}, {495, 148}, {548, 170}, {598, 186}, {640, 196}},
                {{640, 330}, {595, 322}, {568, 314}, {531, 301}, {527, 305}, {533, 367}, {542, 480}, {640, 480}}}, cv::Scalar(180, 50, 20));
            cv::Mat opening(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::fillPoly(opening, std::vector<std::vector<cv::Point>>{{
                {288, 0}, {238, 29}, {214, 65}, {178, 157}, {136, 262}, {95, 359}, {64, 480}, {640, 480}, {640, 0}}}, cv::Scalar(220, 220, 220));
            cv::fillPoly(opening, std::vector<std::vector<cv::Point>>{
                {{402, 41}, {422, 29}, {471, 29}, {538, 35}, {591, 31}, {606, 20}, {595, 6}, {583, 0}, {640, 0}, {640, 108}, {606, 99}, {553, 92}, {508, 91}, {463, 94}, {430, 100}},
                {{640, 223}, {620, 234}, {604, 250}, {587, 272}, {572, 298}, {563, 327}, {556, 359}, {555, 394}, {563, 438}, {574, 480}, {640, 480}}}, cv::Scalar(180, 50, 20));
            ProcessOptions options;
            options.mode = TrackMode::Hsv;
            options.renderDiagnostics = false;
            options.vehiclePoint = {289.f, 513.f};
            options.lookaheadPx = 80.f;
            resetVisionState();
            const auto approachFrame = img_handle(approach, false, options);
            check(approachFrame.ring == bird::RingState::RightBegin &&
                      approachFrame.selectedSide == "RIGHT_RING_SEAL",
                  "the observed near corner and island rim close the side branch while approaching");
            options.ringSpeedMps = 1.5f;
            const auto fastApproach = img_handle(approach, false, options);
            check(fastApproach.ring == bird::RingState::RightBegin &&
                      fastApproach.selectedSide == "RIGHT_RING_SEAL",
                  "speed lead cannot turn into the still-closed near branch");
            const auto openingFrame = img_handle(opening, false, options);
            check(openingFrame.ring == bird::RingState::RightIn &&
                      openingFrame.selectedSide == "RIGHT_RING_OUTER_BRIDGE" &&
                      openingFrame.pursuit.valid && openingFrame.pursuit.curvature > 0.f,
                  "the first usable far opening guides the turn before another frame arrives");
            auto fast = options;
            fast.vehiclePoint = {315.f, 510.f};
            fast.lookaheadPx = 130.f;
            fast.ringLookaheadPx = 95.f;
            fast.frameDtSec = 1.f / 60.f;
            fast.ringSpeedKnown = true;
            fast.ringSpeedMps = 1.9f;
            fast.enableMpc = true;
            fast.curvature.enabled = fast.curvature.publishElements = true;
            resetVisionState();
            (void)img_handle(approach, false, fast);
            const auto beforeTurn = img_handle(approach, false, fast);
            const auto turn = img_handle(opening, false, fast);
            check((turn.wireObservation.validMask & vision_link::DistanceValid) &&
                  turn.wireObservation.distanceMm == 0 &&
                  (!(beforeTurn.wireObservation.validMask & vision_link::DistanceValid) ||
                   beforeTurn.wireObservation.distanceMm > 0),
                  "Only the measured entry turn arms the F407 response check");
            check(beforeTurn.ring == bird::RingState::RightBegin &&
                      beforeTurn.ringFarTurnDistM > beforeTurn.ringBrakeDistM &&
                      beforeTurn.wireObservation.element == vision_link::Element::None &&
                      turn.ring == bird::RingState::RightIn && turn.mpcActive &&
                      turn.wireObservation.element == vision_link::Element::Ring &&
                      turn.wireObservation.curvatureMilli < -1200 &&
                      turn.pursuit.curvature * fast.ringSpeedMps <= fast.mpcConfig.maxYawRateRadS + 0.001f,
                  "fast approach delays braking outside the braking distance and preserves the measured right bend under MPC");
            const cv::Mat lost(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            const auto heldTurn = img_handle(lost, false, fast);
            check(heldTurn.pursuit.valid && std::abs(heldTurn.pursuit.curvature - turn.pursuit.curvature) < 0.01f,
                  "entry glare holds the command actually selected after MPC");
            cv::Mat leftApproach, leftOpening;
            cv::flip(approach, leftApproach, 1);
            cv::flip(opening, leftOpening, 1);
            resetVisionState();
            (void)img_handle(leftApproach, false, fast);
            const auto leftBefore = img_handle(leftApproach, false, fast);
            const auto leftTurn = img_handle(leftOpening, false, fast);
            check(leftBefore.ringFarTurnDistM > leftBefore.ringBrakeDistM &&
                      leftBefore.wireObservation.element == vision_link::Element::None &&
                      leftTurn.ring == bird::RingState::LeftIn && leftTurn.mpcActive &&
                      leftTurn.wireObservation.curvatureMilli > 1200 &&
                      std::abs(leftTurn.pursuit.curvature * fast.ringSpeedMps) <= fast.mpcConfig.maxYawRateRadS + 0.001f,
                  "the mirrored high-speed entry also guides the car inward under MPC");
            // 阶段2强制入环补线验证：进入 RIGHT_IN 后即使外边线开始弯斜/不再长直，也必须保持补线和正曲率。
            const auto forcedIn = buildForcedRingEntryBridge(
                openingFrame.mask, {}, bird::resamplePoints({{204, 460}, {210, 415}, {225, 370}}, 5.f),
                options.vehiclePoint, false, config::kRoadHalfWidth, true);
            check(forcedIn.edge.size() >= 12 && forcedIn.center.size() >= 12 &&
                      forcedIn.edge.back().x > forcedIn.edge.front().x + 20.f,
                  "forced Stage-2 entry arc keeps curving into the ring even when outer edge tilts");
            // 阶段1/阶段4强制直线封口验证：不依赖上沿圆弧也能稳定给出封口线与直道中线。
            const auto forcedSeal = buildForcedRingMouthSeal(
                bird::resamplePoints({{204, 460}, {204, 320}}, 5.f), false, config::kRoadHalfWidth);
            check(forcedSeal.edge.size() >= 12 && forcedSeal.center.size() >= 12 &&
                      std::abs(forcedSeal.edge.front().x - 396.f) < 5.f &&
                      std::abs(forcedSeal.center.front().x - 300.f) < 5.f,
                  "forced Stage-1/Stage-4 mouth seal bridges the ring side parallel to the outer straight");
            // 阶段3强制出环补线验证：迷宫巡线拐进侧向支路时，仍能从出环角点起顺切线强制补出外侧出环弧。
            const auto outerWithExitMouth = bird::resamplePoints({{204, 460}, {215, 370}, {235, 300}, {120, 260}}, 5.f);
            const auto innerExitArc = bird::resamplePoints({{396, 460}, {410, 390}, {440, 325}, {485, 275}}, 5.f);
            cv::Point2f exitCorner;
            float exitAngle = 0.f;
            check(bird::findPeakCorner(outerWithExitMouth, 45.f, 160.f, 4, exitCorner, exitAngle, -1),
                  "outward exit mouth corner is detected up to 160 degrees");
            const auto forcedExit = buildForcedRingExitBridge(
                cv::Mat(), cv::Mat(), -1, innerExitArc, outerWithExitMouth, exitCorner, true,
                {300.f, 513.f}, false, config::kRoadHalfWidth, true, true);
            check(forcedExit.left.size() >= 12 && forcedExit.center.size() >= 12 &&
                      forcedExit.left.back().x > exitCorner.x + 15.f,
                  "forced Stage-3 exit arc seals the side branch and curves onto the outgoing straight");

            // 图4 全场景圆岛几何识别与零穿岛校验：圆岛仍在前方时保持直道过首缺口、绝不穿黑岛。
            cv::Mat islandScene(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            for (int y = 0; y < 480; ++y) {
                auto* row = islandScene.ptr<cv::Vec3b>(y);
                for (int x = 0; x < 640; ++x) {
                    const float bx = UndistInverseMapW[y][x];
                    const float by = UndistInverseMapH[y][x];
                    if (!std::isfinite(bx) || !std::isfinite(by)) continue;
                    const float d = std::hypot(bx - 505.f, by - 250.f);
                    if (d < 122.f) continue;
                    if ((bx >= 190.f && bx <= 382.f) || (bx >= 362.f && d <= 314.f))
                        row[x] = cv::Vec3b(225, 225, 225);
                }
            }
            ProcessOptions islandOpt;
            islandOpt.mode = TrackMode::Hsv;
            islandOpt.renderDiagnostics = false;
            islandOpt.vehiclePoint = {285.f, 510.f};
            islandOpt.lookaheadPx = 108.f;
            resetVisionState();
            (void)img_handle(islandScene, false, islandOpt);
            const auto detected = img_handle(islandScene, false, islandOpt);
            check(detected.ring == bird::RingState::RightBegin && detected.pursuit.valid &&
                      std::abs(detected.pursuit.steeringDegrees) < 8.f,
                  "full-scene circular island detection enters RIGHT_BEGIN early without steering into the island");
        }

        // 十字状态必须能自己退出：原判据只在"双边都丢过再恢复"时退出，
        // 一旦某帧没触发丢失计数就会永久卡在 CROSS_IN。
        {
            bird::CrossStateMachine m;
            const cv::Point2f near(300.f, 500.f), far(0.f, 0.f), vehicle(320.f, 513.f);
            m.update(true, near, near, vehicle, 60, 60);
            m.update(true, near, near, vehicle, 60, 60);
            check(m.state == bird::CrossState::Begin, "two cross frames enter CROSS_BEGIN");
            m.update(true, near, near, vehicle, 60, 60);
            check(m.state == bird::CrossState::In, "near corner advances to CROSS_IN");
            for (int i = 0; i < 5; ++i) m.update(false, far, far, vehicle, 80, 80);
            check(m.state == bird::CrossState::In, "five straight frames are not enough to leave CROSS_IN");
            m.update(false, far, far, vehicle, 80, 80);
            check(m.state == bird::CrossState::None,
                  "six straight frames with both edges long leave CROSS_IN");
            (void)far;
            bird::CrossStateMachine timeout;
            timeout.update(true, near, near, vehicle, 60, 60);
            timeout.update(true, near, near, vehicle, 60, 60);
            timeout.update(true, near, near, vehicle, 60, 60);
            for (int i = 0; i < 90 && timeout.state != bird::CrossState::None; ++i)
                timeout.update(true, near, near, vehicle, 10, 10);
            check(timeout.state == bird::CrossState::None, "CROSS_IN unlocks by frame timeout");
        }

        // 单侧补线的"外张"条件：只有角点后确实向外张开才允许补线拉直。
        {
            const auto openLeft = bird::resamplePoints({{204, 460}, {204, 380}, {150, 380}, {120, 300}}, 5.f);
            const auto inwardLeft = bird::resamplePoints({{204, 460}, {204, 380}, {240, 380}, {260, 300}}, 5.f);
            cv::Point2f openCorner, inwardCorner;
            float a = 0.f, b = 0.f;
            check(bird::findCorner(openLeft, openCorner, a) &&
                  bird::edgeOpensOutward(openLeft, openCorner, true),
                  "a left corner that opens outward is accepted for filling");
            check(bird::findCorner(inwardLeft, inwardCorner, b) &&
                  !bird::edgeOpensOutward(inwardLeft, inwardCorner, true),
                  "a left corner that bends inward is not filled");
        }

        // 直道接近判据：平行且宽度接近标定值才成立。
        {
            std::vector<cv::Point2f> leftLine2, rightLine2;
            for (int i = 0; i <= 40; ++i) {
                leftLine2.emplace_back(204.f, 460.f - i * 5.f);
                rightLine2.emplace_back(396.f, 460.f - i * 5.f);
            }
            check(bird::straightApproach(leftLine2, rightLine2),
                  "parallel edges with calibrated width form a straight approach");
            auto converging = rightLine2;
            for (int i = 0; i <= 40; ++i) converging[static_cast<std::size_t>(i)].x -= i * 1.5f;
            check(!bird::straightApproach(leftLine2, converging),
                  "converging edges are not a straight approach");
            check(!bird::straightApproach(leftLine2, std::vector<cv::Point2f>(leftLine2.begin(), leftLine2.begin() + 10)),
                  "too few samples cannot form a straight approach");
            // 曲率超限的边线不再算长直（旧实现只看局部平均角，会误判）。
            std::vector<cv::Point2f> arc;
            for (int i = 0; i < 60; ++i) arc.emplace_back(200.f + 0.03f * i * i, 460.f - i * 5.f);
            check(!bird::isLongStraight(arc), "a curving edge is rejected as a long straight");
        }

        // 单边太短时沿末端圆弧延长：直边应继续沿切线、弯边应继续弯，
        // 且延长后必须真的前伸到目标行，供预瞄使用。
        {
            std::vector<cv::Point2f> straightEdge2;
            for (int i = 0; i < 10; ++i) straightEdge2.emplace_back(200.f, 460.f - i * 5.f);
            const auto straightExt = bird::extendEdgeAlongArc(straightEdge2, 300.f);
            check(straightExt.size() > straightEdge2.size() && straightExt.back().y <= 300.f + 6.f,
                  "a short straight edge is extended forward along its tangent");
            bool straightMonotonic = true;
            for (std::size_t i = 1; i < straightExt.size(); ++i)
                if (straightExt[i].y > straightExt[i - 1].y + 1.f) straightMonotonic = false;
            check(straightMonotonic, "straight extension keeps moving forward");

            // 明显的圆弧：延长后 x 应继续朝同一方向弯，而不是拉直。
            std::vector<cv::Point2f> arcEdge;
            for (int i = 0; i < 10; ++i) {
                const float t = static_cast<float>(i) * 0.05f;
                arcEdge.emplace_back(300.f + 120.f * std::sin(t), 460.f - 120.f * (1.f - std::cos(t)));
            }
            const auto arcExt = bird::extendEdgeAlongArc(arcEdge, 300.f);
            check(arcExt.size() > arcEdge.size() && arcExt.back().y <= 300.f + 6.f,
                  "a short curved edge is extended forward along its arc");
            const float arcDx = arcExt.back().x - arcEdge.back().x;
            check(std::abs(arcDx) > 3.f, "arc extension keeps curving instead of running straight");
            check(bird::extendEdgeAlongArc(straightEdge2, 500.f) == straightEdge2,
                  "no extension when the edge already covers the target");
            check(bird::extendEdgeAlongArc(std::vector<cv::Point2f>{{200.f, 460.f}}, 300.f).size() == 1,
                  "too few points leaves the edge untouched");
        }

        // 新回归 1：普通 90° 急弯（左边界向内右拐，非向外张开）不得误判为十字路口。
        {
            const auto sharpBendL = bird::resamplePoints({{204, 460}, {204, 340}, {320, 340}}, 5.f);
            const auto sharpBendR = bird::resamplePoints({{396, 460}, {396, 360}, {500, 360}}, 5.f);
            cv::Point2f cL, cR;
            check(!bird::detectCross(sharpBendL, sharpBendR, cL, cR),
                  "sharp 90-degree right bend is not misclassified as a crossroad");
        }

        // 新回归 2：精准复现图B场景（RIGHT_RUNNING + C形内岛下腹 + 顶部外环弧/分叉角），
        // 验证不再因落到内岛下腹而输出负曲率 (-0.157) 导致转不过去，且 RIGHT_IN 保持拉线入环。
        {
            auto renderFromBird = [](auto fn) {
                cv::Mat img(bird::kInputHeight, bird::kInputWidth, CV_8UC3, cv::Scalar(180, 50, 20));
                for (int y = 0; y < bird::kInputHeight; ++y) {
                    auto* row = img.ptr<cv::Vec3b>(y);
                    for (int x = 0; x < bird::kInputWidth; ++x) {
                        const float bx = UndistInverseMapW[y][x];
                        const float by = UndistInverseMapH[y][x];
                        if (std::isfinite(bx) && std::isfinite(by) && fn(bx, by)) {
                            row[x] = cv::Vec3b(225, 225, 225);
                        }
                    }
                }
                return img;
            };
            ProcessOptions opt;
            opt.mode = TrackMode::Hsv;
            opt.renderDiagnostics = false;
            opt.singleEdgeTrusted = true;
            opt.singleEdgeArcExtend = true;
            opt.vehiclePoint = {285.f, 510.f};
            opt.lookaheadPx = 108.f;

            // 固定单帧：当前只有外墙，上一时刻已由入口角点及内岛确认了远口。
            for (int side : {-1, 1}) {
                auto mem = opt;
                mem.singleEdgePreview = true;
                mem.curvature = {true, true, true};
                mem.ringSpeedKnown = true;
                mem.ringSpeedMps = 1.77f;
                mem.frameDtSec = 1.f / 60.f;
                mem.imageTimestampUs = 1016667;
                mem.ringMotion.valid = mem.ringMotion.hasYawDelta = true;
                mem.ringMotion.source = ring_motion::MotionSource::V5GyroFused;
                mem.ringMotion.dsM = .0295f;
                mem.ringMotion.speedMps = mem.ringSpeedMps;
                const auto wall = renderFromBird([side](float x, float) {
                    return side * (x - 285.f) > -96.f;
                });
                const auto stamp = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
                const auto prime = [&]() {
                    resetVisionState();
                    ringMachine.state = side < 0 ? bird::RingState::LeftBegin : bird::RingState::RightBegin;
                    hasLastRingMeasured = true;
                    lastRingMeasuredAt = stamp;
                    ring_geo::RingIslandInfo island;
                    island.valid = true;
                    island.center = {285.f + side * 196.f, 417.f};
                    island.radius = 100.f;
                    ring_geo::RingUpperOuterInfo rim;
                    rim.valid = true;
                    rim.farCorner = {285.f + side * 80.f, 145.f};
                    for (int i=0; i<22; ++i)
                        rim.birdArc.push_back(rim.farCorner + cv::Point2f(side*i*5.f, -i*0.5f));
                    approachMemory.observe(stamp, mem.vehiclePoint, side, island, rim, true);
                };
                prime();
                const auto out = img_handle(wall, false, mem);
                check(out.selectedSide == (side < 0 ? "LEFT_RING_ENTRY_MEMORY" : "RIGHT_RING_ENTRY_MEMORY") &&
                      out.pursuit.valid && side*out.pursuit.curvature > 0.f &&
                      side*out.wireObservation.curvatureMilli < 0 &&
                      (out.wireObservation.validMask & vision_link::EstimatedCurvature) &&
                      !out.routeMeasured, "Remembered opening steers from one outer wall as an estimate");
                prime();
                const auto closed = img_handle(renderFromBird([](float x, float) {
                    return std::abs(x - 285.f) < 96.f;
                }), false, mem);
                check(closed.ring != bird::RingState::LeftIn && closed.ring != bird::RingState::RightIn,
                      "Remembered opening cannot turn through a closed inner wall");
                resetVisionState();
            }

            for (int side : {-1, 1}) {
                const auto tilted = renderFromBird([side](float x, float y) {
                    return std::abs(x - 285.f - side * (510.f - y) * 0.09f) < 96.f;
                });
                auto gapOptions = opt;
                gapOptions.enableMpc = true;
                gapOptions.curvature = {true, true, true, true};
                resetVisionState();
                const auto aligned = img_handle(tilted, false, gapOptions);
                check(aligned.mpcActive && (aligned.wireObservation.validMask & vision_link::HeadingValid) &&
                          !(aligned.wireObservation.validMask & vision_link::LateralValid) &&
                          aligned.wireObservation.headingMrad * side > 45 &&
                          aligned.wireObservation.headingMrad * side < 140,
                      "MPC reports the signed straight direction for gap alignment without enabling lateral control");
            }

            // 十字前的直角。来路两侧都在，前方封闭，只有一个横向出口。
            for (int side : {-1, 1}) {
                auto cornerOptions = opt;
                cornerOptions.enableMpc = true;
                cornerOptions.vehiclePoint = {315.f, 510.f};
                cornerOptions.lookaheadPx = 130.f;
                cornerOptions.ringLookaheadPx = 95.f;
                cornerOptions.frameDtSec = 1.f / 30.f;
                cornerOptions.ringSpeedMps = 1.5f;
                cornerOptions.ringSpeedKnown = true;
                cornerOptions.curvature.enabled = true;
                cornerOptions.curvature.publishSingleEdge = true;
                cornerOptions.curvature.publishElements = true;
                const auto bend = renderFromBird([side](float x, float y) {
                    const float dx = side * (x - 285.f);
                    return (std::abs(dx) < 96.f && y >= 300.f) ||
                           (dx >= -96.f && std::abs(y - 300.f) < 96.f);
                });
                const auto oneWall = renderFromBird([side](float x, float) {
                    return side * (x - 285.f) > -96.f;
                });
                const auto normal = renderFromBird([](float x, float) { return std::abs(x - 285.f) < 96.f; });
                resetVisionState();
                const auto first = img_handle(bend, false, cornerOptions);
                check(first.selectedSide == "CORNER_BRIDGE" && first.pursuit.valid &&
                          first.pursuit.curvature * side > 0.2f,
                      "a measured right-angle mouth starts the turn before the intersection");
                for (int i = 0; i < 3; ++i) {
                    const auto coast = img_handle(oneWall, false, cornerOptions);
                    check(coast.singleEdge && coast.selectedSide == "CORNER_TRACK" &&
                              coast.pursuit.valid && coast.pursuit.curvature * side > 0.f &&
                              (coast.wireObservation.validMask & vision_link::EstimatedCurvature),
                          "single outer wall cannot replace a remembered corner");
                }
                for (int i = 0; i < 3; ++i) (void)img_handle(normal, false, cornerOptions);
                check(img_handle(normal, false, cornerOptions).selectedSide != "CORNER_TRACK",
                      "a reacquired lane releases the old corner");
                resetVisionState();
                (void)img_handle(bend, false, cornerOptions);
                for (int i = 0; i < 8; ++i) (void)img_handle(oneWall, false, cornerOptions);
                check(!cornerTrack.active(), "distance limits prevent stale turns during long one-wall runs");
                resetVisionState();
                (void)img_handle(bend, false, cornerOptions);
                const cv::Mat noRoad(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                const auto blank = img_handle(noRoad, false, cornerOptions);
                check(!cornerTrack.active() && !blank.pursuit.valid,
                      "a fully invisible road cannot keep a corner alive");
                resetVisionState();
                check(img_handle(oneWall, false, cornerOptions).selectedSide != "CORNER_TRACK",
                      "one wall alone cannot create corner memory");
                ringMachine.state = side < 0 ? bird::RingState::RightOut : bird::RingState::LeftOut;
                ringMachine.accumYawDeg = 305.f;
                const auto afterRing = img_handle(bend, false, cornerOptions);
                check(afterRing.selectedSide == "CORNER_BRIDGE" && afterRing.pursuit.curvature * side > 0.f,
                      "a verified corner after ring exit takes over without circling back");
                const auto exitBend = renderFromBird([side](float x, float y) {
                    const float dx = side * (x - 285.f);
                    const float dy = 510.f - y;
                    return std::abs(std::hypot(265.f - dx, dy) - 265.f) < 96.f && dx < 265.f;
                });
                resetVisionState();
                ringMachine.state = side < 0 ? bird::RingState::RightOut : bird::RingState::LeftOut;
                ringMachine.accumYawDeg = 305.f;
                auto reverseBend = img_handle(exitBend, false, cornerOptions);
                if (reverseBend.singleEdge) {
                    check(reverseBend.selectedSide != "RING_EXIT_BEND" &&
                              (!reverseBend.pursuit.valid || reverseBend.pursuit.curvature * side >= 0.f ||
                           (reverseBend.selectedSide == (side < 0 ? "RIGHT_RING_EXIT_FORCED" : "LEFT_RING_EXIT_FORCED") &&
                            reverseBend.pursuit.curvature * side <= -2.6f &&
                            reverseBend.pursuit.curvature * side >= -3.8f)),
                          "one clipped frame at 305 degrees permits only bounded fallback toward the ring");
                    reverseBend = img_handle(exitBend, false, cornerOptions);
                }
                check(reverseBend.selectedSide == "RING_EXIT_BEND" && reverseBend.pursuit.valid &&
                          reverseBend.pursuit.curvature * side > 0.f,
                      "paired reverse bend after the exit takes priority over old ring curvature");
                resetVisionState();
                ringMachine.state = side < 0 ? bird::RingState::RightOut : bird::RingState::LeftOut;
                ringMachine.accumYawDeg = 210.f;
                check(img_handle(exitBend, false, cornerOptions).selectedSide != "RING_EXIT_BEND",
                      "an early opening cannot hand off to a reverse bend before the exit");
            }

            // 构造图B几何：左直墙 bx=190，右侧圆岛 (480, 415, rIn=115, rOut=307)，
            // centerR 在 lookahead=108 处向左侧鼓出（C形下腹），同时顶部外环弧清晰可见。
            const cv::Mat photoBCam = renderFromBird([](float bx, float by) {
                const float dx = bx - 480.f, dy = by - 415.f;
                const float d = std::hypot(dx, dy);
                if (d < 115.f) return false;
                if (bx >= 190.f && bx <= 382.f) return true;
                return bx >= 362.f && d <= 307.f;
            });

            resetVisionState();
            ringMachine.state = bird::RingState::RightRunning;
            const auto runRes = img_handle(photoBCam, false, opt);
            check(runRes.ring == bird::RingState::RightRunning &&
                  runRes.pursuit.valid && runRes.pursuit.curvature > 1.2f,
                  "Photo B scenario in RIGHT_RUNNING steers firmly RIGHT with sufficient curvature (>1.2 1/m)");

            resetVisionState();
            ringMachine.state = bird::RingState::RightIn;
            const auto inRes = img_handle(photoBCam, false, opt);
            check(inRes.pursuit.valid && inRes.pursuit.curvature > 1.2f,
                  "Photo B scenario in RIGHT_IN steers firmly RIGHT with sufficient curvature (>1.2 1/m)");

            // 新回归 2b：Stage 3 出环弧真实 Pure Pursuit 曲率精度核验：
            for (int dir : {-1, 1}) {
                auto high = opt;
                high.frameDtSec = 1.f / 30.f;
                high.ringSpeedKnown = true;
                high.ringSpeedMps = 1.9f;
                high.curvature = {true, true, true};
                high.enableMpc = true;
                const auto ringCam = renderFromBird([dir](float x, float y) {
                    return std::abs(std::hypot(x - (285.f + dir * 210.f), 510.f - y) - 210.f) < 96.f &&
                           dir * (x - 285.f) < 210.f;
                });
                const auto oneSide = renderFromBird([dir](float x, float) {
                    return dir * (x - 285.f) > -96.f;
                });
                const cv::Mat blind(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                const auto running = dir < 0 ? bird::RingState::LeftRunning : bird::RingState::RightRunning;
                resetVisionState();
                ringMachine.state = running;
                const auto live = img_handle(ringCam, false, high);
                check(live.pursuit.valid && dir * live.pursuit.curvature > 0.3f,
                      "high speed ring fixture measures a turn");
                for (int i = 0; i < 3; ++i) {
                    const auto tracked = img_handle(oneSide, false, high);
                    check(tracked.ring == running && tracked.previewFound &&
                              tracked.selectedSide == (dir < 0 ? "LEFT_RING_TRACK" : "RIGHT_RING_TRACK") &&
                              tracked.pursuit.curvature * dir > 0.f &&
                              (tracked.wireObservation.validMask & vision_link::EstimatedCurvature),
                          "running advances the measured arc during single-wall loss");
                }
                const auto liveAgain = img_handle(ringCam, false, high);
                check(liveAgain.pursuit.valid && !liveAgain.virtualEdge.active(),
                      "live inner edge immediately replaces ring memory");
                const auto noEdges = img_handle(blind, false, high);
                check(noEdges.ring == running && noEdges.pursuit.valid &&
                          noEdges.pursuit.curvature * dir > 0.f &&
                          (noEdges.wireObservation.validMask & vision_link::EstimatedCurvature),
                      "brief complete loss stays estimated and keeps the correct turn");
                const auto partial = img_handle(oneSide, false, high);
                check(partial.previewFound && partial.selectedSide == (dir < 0 ? "LEFT_RING_TRACK" : "RIGHT_RING_TRACK") &&
                          partial.virtualEdge.traveledM > 0.12f,
                      "one returning wall validates the path advanced during total loss");
                FrameResult stale;
                for (int i = 0; i < 6; ++i) stale = img_handle(blind, false, high);
                check(!stale.pursuit.valid && !(stale.wireObservation.validMask & vision_link::CurvatureValid),
                      "long blind travel cannot recycle a remembered turn");
            }
            // 1) 轻微内偏姿态（解析真值 @ Ld=163px 为 1.031 1/m）输出应落在 [0.85, 1.35] 1/m，
            //    既不退化为 0.028，也不被三点圆噪点虚高成 2.0+；
            // 2) 严格满足 Pure Pursuit 几何恒等式 k === 2 * lateralError / targetDistance^2。
            const cv::Mat stage3ExitCam = renderFromBird([](float bx, float by) {
                const float dx0 = bx - 285.f, dy0 = by - 440.f;
                const float c = std::cos(-0.42f), s = std::sin(-0.42f);
                const float px = 285.f + dx0 * c - dy0 * s;
                const float py = 440.f + dx0 * s + dy0 * c;
                const float d = std::hypot(px - 470.f, py - 405.f);
                if (d < 105.f) return false;
                return d <= 297.f || (py >= 110.f && py <= 302.f);
            });
            resetVisionState();
            ringMachine.state = bird::RingState::RightRunning;
            ringMachine.stateFrames = 20;
            const auto exitRes = img_handle(stage3ExitCam, false, opt);
            const float exitPpCheck = 2.f * exitRes.pursuit.lateralError /
                (exitRes.pursuit.targetDistance * exitRes.pursuit.targetDistance);
            check(exitRes.ring == bird::RingState::RightOut && exitRes.pursuit.valid &&
                  exitRes.pursuit.curvature >= 0.85f && exitRes.pursuit.curvature <= 1.35f &&
                  std::abs(exitRes.pursuit.curvature - exitPpCheck) < 1e-3f,
                  "Stage 3 curved exit arc matches analytical Pure Pursuit (~1.03 1/m) without kink inflation");

            // 新回归 2c：严格居中相切圆环中线（R_mid = 201 px = 0.4711 m -> 解析真值 k = 2.123 1/m），
            // 验证 findEuclideanPreviewPoint + Pure Pursuit 对真实圆弧的曲率误差 < 0.02 1/m。
            {
                std::vector<cv::Point2f> exactArc;
                const float R = 201.f;
                for (int deg = 0; deg <= 90; deg += 2) {
                    const float th = static_cast<float>(deg) * static_cast<float>(CV_PI) / 180.f;
                    exactArc.emplace_back(285.f + R * (1.f - std::cos(th)), 510.f - R * std::sin(th));
                }
                cv::Point2f exactTarget;
                const auto exactPp = calculateCurvedPathPursuit(exactArc, {285.f, 510.f}, 108.f, +1, exactTarget, 55.f);
                const float expectedK = 1.f / (R * config::kMetersPerPixel);
                check(exactPp.valid && std::abs(exactPp.curvature - expectedK) < 0.03f,
                      "Euclidean Pure Pursuit recovers exact analytical 1/R curvature (< 0.03 1/m error)");
            }

            // 新回归 3：借鉴 icar-pd 斜入十字（约 15° 偏角）与路口内部 CROSS_IN（下拐点出画）全阶段远端桥接。
            {
                const auto incoming = bird::resamplePoints({{173, 465}, {198, 365}}, 5.f);
                const auto outgoing = bird::resamplePoints({{196, 215}, {151, 115}}, 5.f);
                const auto joined = ring_geo::connectCrossEdge(incoming, incoming.back(), outgoing, -0.25f);
                float peakTurn = 0.f;
                for (std::size_t i = 2; i + 2 < joined.size(); ++i) {
                    peakTurn = std::max(peakTurn, bird::turnAngleDegrees(joined, i, 2));
                }
                check(joined.size() > 55 && peakTurn < 8.f,
                      "cross bridge matches both tangents without an abrupt heading change");
            }
            const cv::Mat obliqueCrossCam = renderFromBird([](float bx, float by) {
                const float ang = 0.24f; // ~14 deg 斜入
                const float dx = bx - 285.f, dy = by - 360.f;
                const float rx = dx * std::cos(ang) - dy * std::sin(ang);
                const float ry = dx * std::sin(ang) + dy * std::cos(ang);
                return std::abs(rx) <= 96.f || std::abs(ry) <= 96.f;
            });
            resetVisionState();
            (void)img_handle(obliqueCrossCam, false, opt);
            const auto oblRes = img_handle(obliqueCrossCam, false, opt);
            check(oblRes.crossFilled && oblRes.previewFound && oblRes.pursuit.valid &&
                  oblRes.ring == bird::RingState::None,
                  "oblique crossroad is bridged cleanly without triggering false ring");

            // CROSS_IN 内部：下拐点已出画面底边（by in [360, 560] 全宽横向白带），远端出口在 by < 360。
            const cv::Mat insideCrossCam = renderFromBird([](float bx, float by) {
                return (bx >= 189.f && bx <= 381.f) || (by >= 330.f && by <= 525.f);
            });
            resetVisionState();
            crossMachine.state = bird::CrossState::In;
            const auto inCrossRes = img_handle(insideCrossCam, false, opt);
            check(inCrossRes.crossFilled && inCrossRes.selectedSide == "CROSS_FAR_BRIDGE" &&
                  inCrossRes.previewFound && inCrossRes.pursuit.valid,
                  "CROSS_IN without lower corners still bridges across intersection to measured far exit");

            // 稳定性压测 1（十字单帧反光防闪烁）：路口内部突发 1 帧顶部白反光致远端出口短失，
            // CrossBridgeMemory 须无缝保持双边桥接且曲率抖动 < 0.15 1/m。
            cv::Mat glareCrossCam = insideCrossCam.clone();
            cv::rectangle(glareCrossCam, {0, 0, 640, 260}, cv::Scalar(225, 225, 225), cv::FILLED);
            const auto glareCrossRes = img_handle(glareCrossCam, false, opt);
            check(glareCrossRes.crossFilled && glareCrossRes.selectedSide == "CROSS_FAR_BRIDGE" &&
                  glareCrossRes.previewFound && glareCrossRes.pursuit.valid &&
                  std::abs(glareCrossRes.pursuit.curvature - inCrossRes.pursuit.curvature) < 0.15f,
                  "CROSS_IN single-frame top glare holds crossroad bridge with zero blink (<0.15 1/m jitter)");
            const auto exitRoad = renderFromBird([](float bx, float) {
                return bx >= 204.f && bx <= 396.f;
            });
            const auto transition = img_handle(exitRoad, false, opt);
            check(transition.pursuit.valid && transition.selectedSide == "CROSS_HANDOFF",
                  "a measured lane takes over the cross bridge with a short handoff");
            FrameResult released;
            for (int i = 0; i < 7; ++i) released = img_handle(exitRoad, false, opt);
            check(released.pursuit.valid && released.selectedSide != "CROSS_HANDOFF" &&
                      std::abs(transition.pursuit.curvature - inCrossRes.pursuit.curvature) <
                      std::abs(released.pursuit.curvature - inCrossRes.pursuit.curvature),
                  "the first recovery step is smaller than switching to the new lane in one frame");

            // 稳定性压测 2（环岛入环单帧顶部角点丢检滑行 + 连续前移帧间平滑度）：
            resetVisionState();
            ringMachine.state = bird::RingState::RightIn;
            const auto inBase = img_handle(photoBCam, false, opt);
            // 抹掉顶部暗色外环墙（模拟 1 帧过曝/反光丢顶部角点，但右侧圆岛仍可见）。
            cv::Mat glareRingCam = photoBCam.clone();
            cv::rectangle(glareRingCam, {220, 0, 420, 120}, cv::Scalar(225, 225, 225), cv::FILLED);
            const auto inGlare = img_handle(glareRingCam, false, opt);
            check(inGlare.pursuit.valid && inGlare.pursuit.curvature > 1.0f &&
                  std::abs(inGlare.pursuit.curvature - inBase.pursuit.curvature) < 0.50f,
                  "ring entry single-frame upper-corner glare coasts smoothly without snapping to C-belly");

            // 连续 6 帧 30fps 前移压测（每帧前进 12 px ≈ 0.85 m/s）：全程稳定右转且相邻帧曲率跳变平缓。
            resetVisionState();
            ringMachine.state = bird::RingState::RightIn;
            float prevK = 0.f;
            bool seqSmooth = true;
            for (int f = 0; f < 6; ++f) {
                const float cy = 385.f + f * 12.f;
                const cv::Mat stepCam = renderFromBird([cy](float bx, float by) {
                    const float d = std::hypot(bx - 495.f, by - cy);
                    if (d < 118.f) return false;
                    if (bx >= 190.f && bx <= 382.f) return true;
                    return bx >= 362.f && d <= 310.f;
                });
                const auto r = img_handle(stepCam, false, opt);
                if (!r.pursuit.valid || r.pursuit.curvature < 0.9f || r.pursuit.curvature > 3.2f)
                    seqSmooth = false;
                if (f > 0 && std::abs(r.pursuit.curvature - prevK) > 0.65f)
                    seqSmooth = false;
                prevK = r.pursuit.curvature;
            }
            check(seqSmooth, "6-frame 30fps ring turn-in progression stays smooth without flicker or spikes");

            // 实车视频回归 1（视频 #36~#85）：在 LEFT_OUT 中面对顶部大片暗色背景、仅底边残余白条时，
            // buildForcedRingExitBridge 绝不可在暗色背景上凭空画橙弧/粉中线并输出有效曲率。
            cv::Mat offTrackDark(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::rectangle(offTrackDark, {0, 355, 640, 125}, cv::Scalar(225, 225, 225), cv::FILLED);
            resetVisionState();
            ringMachine.state = bird::RingState::LeftOut;
            ringMachine.stateTimeSec = 1.8f; // No forced turn may mask a phantom bridge after timeout.
            const auto darkOut = img_handle(offTrackDark, false, opt);
            check(darkOut.selectedSide != "LEFT_RING_EXIT_BRIDGE" && !darkOut.pursuit.valid,
                  "LEFT_OUT facing off-track dark background never fabricates phantom exit bridge");

            // 实车视频回归 2（视频 #4/#12/#20）：在 LEFT_OUT 中遇到大倾角右侧出环楔形角时，
            // 严禁输出超过物理极限 (-10.95 1/m) 或突然右转反打 (+3.375 1/m) 的异常曲率。
            cv::Mat steepLeftExit(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::fillPoly(steepLeftExit, std::vector<std::vector<cv::Point>>{{
                {0, 160}, {640, 80}, {640, 200}, {460, 290}, {640, 410}, {640, 480}, {0, 480}}},
                cv::Scalar(225, 225, 225));
            resetVisionState();
            ringMachine.state = bird::RingState::LeftOut;
            const auto steepOut = img_handle(steepLeftExit, false, opt);
            check(!steepOut.pursuit.valid ||
                  (std::abs(steepOut.pursuit.curvature) <= 3.8f && steepOut.pursuit.curvature <= 0.65f),
                  "steep LEFT_OUT exit wedge never explodes to -10.95 1/m or flips right (+3.37 1/m)");

            // 实车视频回归 3（视频 #42 红蓝水平横条）：即便不看掩膜黑底，纯水平横墙边线也绝不允许
            // buildForcedRingExitBridge / buildForcedRingEntryBridge / buildForcedRingMouthSeal 硬补固定半径圆弧！
            std::vector<cv::Point2f> horizL, horizR;
            for (int i = 0; i < 25; ++i) {
                horizL.emplace_back(220.f + i * 3.f, 430.f);
                horizR.emplace_back(380.f - i * 3.f, 430.f);
            }
            const auto noHardExit = buildForcedRingExitBridge(
                cv::Mat(), cv::Mat(), -1, horizL, horizR, {}, false,
                {285.f, 510.f}, true, config::kRoadHalfWidth, true, true);
            const auto noHardEntry = buildForcedRingEntryBridge(
                cv::Mat(), horizL, horizR, {285.f, 510.f}, true, config::kRoadHalfWidth, true);
            const auto noHardSeal = buildForcedRingMouthSeal(horizR, true, config::kRoadHalfWidth);
            check(noHardExit.center.empty() && noHardEntry.center.empty() && noHardSeal.center.empty(),
                  "video #42 horizontal red/blue wall edges never trigger hardcoded fixed-radius arcs");

            // 录屏回归（#190~#245）：LEFT_OUT 中右下只剩一个暗色楔形角、前方路面宽阔清晰，
            // 出环桥接测不到时 14 帧内必须回到普通巡线（ring==None），而不是 EXIT_LOST/BLOCKED 死区。
            cv::Mat wedgeScene(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::rectangle(wedgeScene, {0, 140, 640, 340}, cv::Scalar(225, 225, 225), cv::FILLED);
            cv::fillPoly(wedgeScene, std::vector<std::vector<cv::Point>>{{
                {640, 300}, {430, 400}, {520, 480}, {640, 480}}}, cv::Scalar(180, 50, 20));
            resetVisionState();
            ringMachine.state = bird::RingState::LeftOut;
            FrameResult lastWedge;
            for (int i = 0; i < 14; ++i) lastWedge = img_handle(wedgeScene, false, opt);
            check(lastWedge.ring == bird::RingState::None,
                  "LEFT_OUT dead zone with wide clear road releases to ordinary tracking within 14 frames");

            // 执行器饱和：环岛内任何阶段下发曲率绝对值不得超过 3.6 1/m（原录屏钉死在 5.000）。
            resetVisionState();
            ringMachine.state = bird::RingState::LeftRunning;
            const auto satRes = img_handle(photoBCam, false, opt);
            check(!satRes.pursuit.valid || std::abs(satRes.pursuit.curvature) <= 3.6f + 1e-4f,
                  "ring-phase curvature is clamped to the 3.6 1/m actuator limit");

            // SE(2) 陀螺+里程计回旋线视觉丢失前瞻预测回归：
            // 1) 急弯上实测中线建立记忆后瞬间全蓝丢线，在真实 STATUS v5 增量下输出 GYRO_PREDICT 同向曲率；
            // 2) 直道接纯蓝断路绝不被 GYRO_PREDICT 劫持，仍正常报 GAP；
            // 3) 停稳后人工转正看到清晰双边线，滞留的环岛状态在 0.15 s 内立刻清零输出实测双边曲率（bit4=0）。
            {
                ProcessOptions predOpt = opt;
                predOpt.frameDtSec = 0.020f;
                predOpt.curvature.enabled = true;
                predOpt.curvature.publishElements = true;
                predOpt.ringSpeedKnown = true;
                predOpt.ringSpeedMps = 0.80f;
                predOpt.ringMotion.valid = true;
                predOpt.ringMotion.hasYawDelta = true;
                predOpt.ringMotion.source = ring_motion::MotionSource::V5GyroFused;
                predOpt.ringMotion.speedMps = 0.80f;
                predOpt.ringMotion.dsM = 0.016f;
                predOpt.ringMotion.dYawRightRad = 0.028f;

                const cv::Mat sharpRight = renderFromBird([](float bx, float by) {
                    const float d = std::hypot(bx - 520.f, by - 510.f);
                    return std::abs(d - 235.f) < 96.f;
                });
                const cv::Mat allBlue(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
                resetVisionState();
                std::int64_t ts = 1000000;
                FrameResult measCurve;
                for (int f = 0; f < 4; ++f) {
                    predOpt.imageTimestampUs = ts;
                    measCurve = img_handle(sharpRight, false, predOpt);
                    ts += 20000;
                }
                check(measCurve.pursuit.valid && measCurve.pursuit.curvature > 0.8f && roadPredictor.hasMemory(),
                      "measured curve seeds ClothoidRoadPredictor memory");
                predOpt.imageTimestampUs = ts;
                const auto blindPred = img_handle(allBlue, false, predOpt);
                check(blindPred.selectedSide == "GYRO_PREDICT" && blindPred.pursuit.valid &&
                          blindPred.pursuit.curvature > 0.6f &&
                          (blindPred.wireObservation.validMask & vision_link::CurvatureValid) &&
                          (blindPred.wireObservation.validMask & vision_link::EstimatedCurvature),
                      "blind curve dropout uses SE(2) gyro+clothoid predictor to publish continuous curvature");

                // 直道接纯蓝断路必须继续报 Gap，绝不被 GYRO_PREDICT 抢占。
                const cv::Mat straightLane = renderFromBird([](float bx, float) {
                    return std::abs(bx - 285.f) < 96.f;
                });
                resetVisionState();
                predOpt.ringMotion.dYawRightRad = 0.0f;
                for (int f = 0; f < 4; ++f) {
                    predOpt.imageTimestampUs = ts;
                    (void)img_handle(straightLane, false, predOpt);
                    ts += 20000;
                }
                predOpt.imageTimestampUs = ts;
                const auto gapRes = img_handle(allBlue, false, predOpt);
                check(gapRes.selectedSide != "GYRO_PREDICT" &&
                          gapRes.wireObservation.element == vision_link::Element::Gap,
                      "straight approach into blue gap still reports Gap without GYRO_PREDICT hijacking");

                // 停稳人工摆正看到双边直道：0.15 s 内立刻释放滞留环岛状态并输出干净实测双边曲率(bit4=0)。
                resetVisionState();
                ringMachine.state = bird::RingState::RightOut;
                ringMachine.accumYawDeg = 120.f;
                predOpt.ringSpeedMps = 0.0f;
                predOpt.ringMotion.dsM = 0.0f;
                predOpt.ringMotion.dYawRightRad = 0.0f;
                FrameResult unlocked;
                for (int f = 0; f < 8; ++f) {
                    predOpt.imageTimestampUs = ts;
                    unlocked = img_handle(straightLane, false, predOpt);
                    ts += 20000;
                }
                check(unlocked.ring == bird::RingState::None && unlocked.pursuit.valid &&
                          (unlocked.wireObservation.validMask & vision_link::CurvatureValid) &&
                          !(unlocked.wireObservation.validMask & vision_link::EstimatedCurvature),
                      "stationary clean bilateral edges immediately unlock stuck ring state into measured tracking");
            }
        }

        std::cout << "All cross-fill tests passed. Real crossroad geometry still needs field validation.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
