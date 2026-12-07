#include "img_handle.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

// 断言失败立即退出，防止把协议符号相反等错误当作可上车结果。
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 在 WSL 验证曲率数学、TYPE=1 字节以及主链路丢线失效，不控制真实电机。
int main() {
    try {
        {
            // Same symptoms as the right-entry sequence: weak PP, no target,
            // then a straight-branch observation commanding the opposite turn.
            const cv::Point2f car(300.f, 513.f);
            constexpr float radius = 170.f;
            std::vector<cv::Point2f> arc;
            for (int i = 0; i < 24; ++i) {
                const float angle = 0.18f + i * 5.f / radius;
                arc.emplace_back(car.x + radius * (1.f - std::cos(angle)) - 5.f,
                                 car.y - radius * std::sin(angle));
            }
            cv::Point2f target;
            auto pp = calculateRingInPursuit(arc, car, 40.f, +1, false, target);
            check(pp.valid && pp.curvature > 2.f, "the real inner arc raises a weak geometric preview");
            cv::Point2f farther;
            const auto extended = calculateRingInPursuit(arc, car, 40.f, +1, false, farther, true, 20.f);
            check(extended.valid && farther.y < target.y && extended.curvature > pp.curvature,
                  "twenty additional pixels strengthen the inward turn on the measured inner arc");
            const std::vector<cv::Point2f> shortArc(arc.begin(), arc.begin() + 11);
            cv::Point2f nearTip, shortTip;
            const auto near = calculateRingInPursuit(shortArc, car, 40.f, +1, false, nearTip);
            const auto shortResult = calculateRingInPursuit(shortArc, car, 40.f, +1, false, shortTip, true, 20.f);
            check(near.valid && shortResult.valid && shortTip == nearTip &&
                      shortResult.curvature == near.curvature,
                  "an inner arc too short for the extra distance keeps its original pursuit");
            const std::vector<cv::Point2f> wrongBranch{{260.f, 474.f}, {262.f, 449.f}, {268.f, 414.f}};
            check(!calculateRingInPursuit(wrongBranch, car, 80.f, +1, true, target).valid,
                  "an outer straight branch cannot replace the right-ring arc");
            check(!calculateRingInPursuit({{310.f, 517.f}, {325.f, 523.f}}, car, 80.f, +1, false, target).valid,
                  "an all-behind inner arc supplies no pursuit target");

            RingInContinuity continuity;
            const auto now = std::chrono::steady_clock::now();
            check(continuity.update(+1, pp, now) == RingInAction::Measured, "trust measured arc first");
            control::PurePursuitResult lost;
            check(continuity.update(+1, lost, now + std::chrono::milliseconds(35)) ==
                      RingInAction::Estimated && lost.curvature == pp.curvature,
                  "one missing frame retains the measured turn");
            auto opposite = control::calculatePurePursuit(car, {260.f, 410.f}, 0.00234f, 0.1625f);
            check(opposite.curvature < 0.f &&
                  continuity.update(+1, opposite, now + std::chrono::milliseconds(70)) ==
                      RingInAction::Estimated && opposite.curvature == pp.curvature,
                  "wrong branch is replaced by the last right-turn observation");
            lost = {};
            check(continuity.update(+1, lost, now + std::chrono::milliseconds(200)) ==
                      RingInAction::Abandon && !lost.valid,
                  "elapsed timeout abandons the ring without another extrapolated curve");

            RingInContinuity bridged;
            const std::vector<cv::Point2f> edge{{200.f, 460.f}, {220.f, 385.f}};
            check(bridged.update(+1, pp, now, true, &edge) == RingInAction::Measured,
                  "a verified outer bridge is remembered with the measured turn");
            for (int i = 1; i <= 6; ++i) {
                lost = {};
                check(bridged.update(+1, lost, now + std::chrono::milliseconds(16 * i)) ==
                          RingInAction::Estimated && bridged.lastBridge() == edge,
                      "outer bridge hold uses elapsed time at a high frame rate");
            }
            lost = {};
            check(bridged.update(+1, lost, now + std::chrono::milliseconds(161)) ==
                      RingInAction::Abandon && !lost.valid,
                  "the retained bridge expires at its time limit");

            ProcessOptions frameOptions;
            frameOptions.mode = TrackMode::Hsv;
            frameOptions.renderDiagnostics = false;
            frameOptions.curvature.enabled = true;
            frameOptions.curvature.publishSingleEdge = true;
            frameOptions.curvature.publishElements = true;
            const cv::Mat blank(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            (void)img_handle(blank, false, frameOptions);
            resetVisionState();
            ringMachine.state = bird::RingState::RightIn;
            ringMachine.turnFrames = 2;
            ringInContinuity.update(+1, pp, std::chrono::steady_clock::now());
            const auto held = img_handle(blank, false, frameOptions);
            check(!held.seedFound && !held.previewFound && held.ring == bird::RingState::RightIn &&
                      ringMachine.turnFrames == 2 && held.wireObservation.validMask == 20 &&
                      held.wireObservation.curvatureMilli < 0,
                  "one dropout sends only a bit4 estimate and preserves measured turn progress");
            const auto secondDrop = img_handle(blank, false, frameOptions);
            check(secondDrop.ring == bird::RingState::RightIn && ringMachine.turnFrames == 0,
                  "two consecutive dropouts clear the measured turn progress");
            FrameResult cleared;
            for (int frame = 0; frame < 3; ++frame) cleared = img_handle(blank, false, frameOptions);
            check(cleared.ring == bird::RingState::None && ringMachine.state == bird::RingState::None &&
                      !cleared.pursuit.valid && cleared.wireObservation.validMask == 0,
                  "persistent dropout clears the actual frame state and stops sending the estimate");
        }
        const cv::Point2f vehicle(300,460);
        const auto right = control::calculatePurePursuit(vehicle, {320,360}, 0.002f, 0.152f);
        const auto left = control::calculatePurePursuit(vehicle, {280,360}, 0.002f, 0.152f);
        const auto straight = control::calculatePurePursuit(vehicle, {300,360}, 0.002f, 0.152f);
        vision_link::TrackObservation wire;
        vision_link::CurvatureOptions options;
        check(!vision_link::mapCurvature(right,true,true,true,options,wire) && wire.validMask == 0,
              "curvature publishing is disabled by default");
        options.enabled = true;
        check(vision_link::mapCurvature(right,true,true,true,options,wire) &&
              wire.validMask == 4 && wire.curvatureMilli == -1923,
              "right-positive Pure Pursuit becomes negative TYPE=1 curvature");
        const auto bytes = vision_link::encodeTrack(1,123,10,wire);
        check(bytes[14] == 0 && bytes[15] == 4 && bytes[22] == 0xf8 && bytes[23] == 0x7d,
              "TYPE=1 encodes right-turn negative curvature in big endian");
        check(vision_link::mapCurvature(left,true,true,true,options,wire) && wire.curvatureMilli == 1923,
              "left turn becomes positive TYPE=1 curvature");
        check(vision_link::mapCurvature(straight,true,true,true,options,wire) && wire.curvatureMilli == 0 && wire.validMask == 4,
              "zero curvature is a valid straight target, not missing data");
        check(!vision_link::mapCurvature(right,false,false,true,options,wire) &&
              wire.validMask == 0 && wire.curvatureMilli == 0 && wire.confidence == 0,
              "track loss clears previous valid curvature and validity confidence");
        check(!vision_link::mapCurvature(right,true,true,false,options,wire),
              "unverified special-element route does not publish ordinary curvature");
        // 单边估计：默认不上报；显式允许时置 bit4、置信度 450。
        check(!vision_link::mapCurvature(right,true,true,true,options,wire,true) && wire.validMask == 0,
              "single-edge estimate is not published unless explicitly allowed");
        options.publishSingleEdge = true;
        check(vision_link::mapCurvature(right,true,true,true,options,wire,true) &&
              wire.validMask == (vision_link::CurvatureValid | vision_link::EstimatedCurvature) &&
              wire.confidence == 450,
              "allowed single-edge estimate sets bit4 with confidence 450");
        const auto estimateBytes = vision_link::encodeTrack(1,123,10,wire);
        check(estimateBytes[15] == 20, "TYPE=1 encodes bit4 alongside the curvature bit");
        {   // 控制端同样要求 bit4 必须与 bit2 同置，且未定义高位必须为 0。
            auto broken = wire; broken.validMask = vision_link::EstimatedCurvature;
            bool rejectedEstimate = false;
            try { (void)vision_link::encodeTrack(1,123,0,broken); }
            catch (const std::invalid_argument&) { rejectedEstimate = true; }
            check(rejectedEstimate, "bit4 without the curvature bit is rejected");
            broken.validMask = 1u << 6;
            rejectedEstimate = false;
            try { (void)vision_link::encodeTrack(1,123,0,broken); }
            catch (const std::invalid_argument&) { rejectedEstimate = true; }
            check(rejectedEstimate, "undefined valid_mask bit6 is rejected");
        }
        options.publishSingleEdge = false;
        // 元素阶段默认保守：环岛/十字不发布；显式 --publish-elements 才放行。
        {
            vision_link::CurvatureOptions elementOpt;
            elementOpt.enabled = true;
            vision_link::TrackObservation elementWire;
            check(!vision_link::mapCurvature(right, true, true, /*ordinaryTrack=*/false,
                                             elementOpt, elementWire) &&
                  elementWire.validMask == 0,
                  "element segments do not publish curvature by default");
            check(vision_link::mapCurvature(right, true, true, /*ordinaryTrack=*/false,
                                            elementOpt, elementWire) == false,
                  "element gate is not silently bypassed by a second call");
        }
        auto invalid = right; invalid.curvature = std::numeric_limits<float>::quiet_NaN();
        check(!vision_link::mapCurvature(invalid,true,true,true,options,wire), "NaN curvature rejected");
        invalid = right; invalid.curvature = 20.001f;
        check(!vision_link::mapCurvature(invalid,true,true,true,options,wire), "out-of-range curvature rejected rather than clipped");
        wire.element = vision_link::Element::RedObstacle; wire.confidence = 800;
        check(vision_link::mapCurvature(left,true,true,true,options,wire) && wire.element == vision_link::Element::RedObstacle &&
              wire.confidence == 800 && wire.validMask == 4,
              "curvature mapping preserves obstacle color and confidence");
        check(!vision_link::mapCurvature(left,false,false,true,options,wire) && wire.confidence == 800 && wire.validMask == 0,
              "lost track may still report obstacle while geometry is invalid");

        cv::Mat image(480,640,CV_8UC3,cv::Scalar(180,50,20));
        cv::rectangle(image,{200,0},{439,479},cv::Scalar(220,220,220),cv::FILLED);
        ProcessOptions process; process.mode=TrackMode::Hsv;
        resetVisionState();
        const auto defaultFrame=img_handle(image,false,process);
        check(defaultFrame.pursuit.valid && defaultFrame.wireObservation.validMask == 0,
              "main pipeline keeps computed curvature local by default");
        process.curvature.enabled=true;
        resetVisionState();
        const auto frame=img_handle(image,false,process);
        check(frame.pursuit.valid && frame.wireObservation.validMask == 4 &&
              frame.wireObservation.curvatureMilli == std::lround(-frame.pursuit.curvature*1000.0),
              "opt-in maps actual pipeline result into TYPE=1 observation");
        const auto lost=img_handle(cv::Mat(480,640,CV_8UC3,cv::Scalar(180,50,20)),false,process);
        const auto gapBytes = vision_link::encodeTrack(2, 123, 10, lost.wireObservation);
        check(!lost.pursuit.valid && lost.wireObservation.validMask == 0 && lost.wireObservation.curvatureMilli == 0 &&
              lost.wireObservation.element == vision_link::Element::Gap && gapBytes[24] == 3,
              "blue gap sends wire element 3 with no stale curvature");
        const auto dark = img_handle(cv::Mat(480,640,CV_8UC3,cv::Scalar(20,20,20)),false,process);
        check(dark.wireObservation.element == vision_link::Element::None,
              "dark track loss does not send gap element");
        const auto recovered = img_handle(image,false,process);
        check(recovered.wireObservation.element == vision_link::Element::None &&
              recovered.wireObservation.validMask == vision_link::CurvatureValid,
              "white road after gap resumes measured curvature");
        std::cout << "All curvature tests passed; real camera calibration and F407 integration remain unverified.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n'; return 1;
    }
}
