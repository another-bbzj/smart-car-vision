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
        check(!lost.pursuit.valid && lost.wireObservation.validMask == 0 && lost.wireObservation.curvatureMilli == 0,
              "pipeline following a valid frame does not reuse curvature on blue-only image");

        // 道路系横偏/偏航角、U 型急弯自适应预瞄、forward<=0 连续饱和、以及 TYPE=1 v2 bit0|bit1|bit5 映射。
        {
            const cv::Point2f veh(320.f, 513.f);
            std::vector<cv::Point2f> leftOffsetStraight;
            for (int i = 0; i < 40; ++i) {
                leftOffsetStraight.emplace_back(360.f, 480.f - i * 5.f);
            }
            const auto poseLeft = bird::calculateRoadPoseError(leftOffsetStraight, veh, config::kMetersPerPixel);
            check(poseLeft.valid &&
                  std::abs(poseLeft.lateralMeters - 40.f * config::kMetersPerPixel) < 1e-4f &&
                  std::abs(poseLeft.headingRad) < 1e-4f,
                  "car left of centerline yields positive lateralMeters and zero headingRad");

            std::vector<cv::Point2f> yawLeftLine;
            const float angle = 0.25f;
            for (int i = 0; i < 40; ++i) {
                const float s = static_cast<float>(i) * 5.f;
                yawLeftLine.emplace_back(320.f + s * std::sin(angle), 480.f - s * std::cos(angle));
            }
            const auto poseYaw = bird::calculateRoadPoseError(yawLeftLine, veh, config::kMetersPerPixel);
            check(poseYaw.valid && std::abs(poseYaw.headingRad - angle) < 0.02f,
                  "car CCW of centerline tangent yields positive headingRad");

            // U 型急弯合成中线（左折返 180 deg，半径 45 px）：自适应预瞄收缩且不跳支
            std::vector<cv::Point2f> uTurn;
            for (int i = 0; i < 10; ++i) uTurn.emplace_back(365.f, 480.f - i * 5.f);
            for (int deg = 0; deg <= 180; deg += 6) {
                const float rad = static_cast<float>(deg) * static_cast<float>(CV_PI) / 180.f;
                uTurn.emplace_back(320.f + 45.f * std::cos(rad), 435.f - 45.f * std::sin(rad));
            }
            for (int i = 1; i <= 10; ++i) uTurn.emplace_back(275.f, 435.f + i * 5.f);

            cv::Point2f adaptiveTarget;
            float signedTrackK = 0.f;
            bool trackKValid = false;
            check(bird::findAdaptivePreviewPoint(uTurn, cv::Point2f(365.f, 450.f), adaptiveTarget,
                                                 config::kLookahead, config::kLookaheadMin,
                                                 config::kLookaheadCurvatureGainPx, 0.f,
                                                 config::kLookaheadSpeedGainPxPerMps,
                                                 &signedTrackK, &trackKValid) &&
                  trackKValid && signedTrackK < -0.005f &&
                  cv::norm(adaptiveTarget - cv::Point2f(365.f, 450.f)) < 72.f,
                  "U-turn adaptive preview shrinks lookahead and reports negative image-space left-turn track curvature");

            // forward <= 0（目标在车侧后方）保持连续有效曲率，不断帧
            const auto sideBack = control::calculatePurePursuit(
                cv::Point2f(320.f, 450.f), cv::Point2f(270.f, 455.f),
                config::kMetersPerPixel, config::kWheelBaseMeters, config::kPurePursuitMaxCurvature);
            check(sideBack.valid && sideBack.curvature < -10.f,
                  "Pure Pursuit stays valid and continuous when target wraps behind vehicle (forward <= 0)");

            cv::Mat corridor(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            const std::vector<cv::Point> bounds{{54,479},{240,0},{365,0},{554,479}};
            cv::fillConvexPoly(corridor, bounds, cv::Scalar(220, 220, 220));
            ProcessOptions poseOpts = process;
            poseOpts.curvature.publishPose = true;
            resetVisionState();
            const auto poseFrame = img_handle(corridor, false, poseOpts);
            check(poseFrame.pursuit.valid &&
                  (poseFrame.wireObservation.validMask & vision_link::LateralValid) &&
                  (poseFrame.wireObservation.validMask & vision_link::HeadingValid) &&
                  (poseFrame.wireObservation.validMask & vision_link::CurvatureValid) &&
                  (poseFrame.wireObservation.validMask & vision_link::TrackCurvatureValid),
                  "img_handle publishes bit0|bit1|bit2|bit5 when publishPose is enabled");
            const auto poseFrameLost = img_handle(cv::Mat(480, 640, CV_8UC3, cv::Scalar(180, 50, 20)), false, poseOpts);
            check(poseFrameLost.wireObservation.validMask == 0 &&
                  poseFrameLost.wireObservation.lateralMm == 0 &&
                  poseFrameLost.wireObservation.headingMrad == 0 &&
                  poseFrameLost.wireObservation.trackCurvatureMilli == 0,
                  "lost track clears bit0|bit1|bit5 pose and track curvature fields");
        }
        std::cout << "All curvature tests passed; real camera calibration and F407 integration remain unverified.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n'; return 1;
    }
}
