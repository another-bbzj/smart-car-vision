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
            broken.validMask = 1u << 5;
            rejectedEstimate = false;
            try { (void)vision_link::encodeTrack(1,123,0,broken); }
            catch (const std::invalid_argument&) { rejectedEstimate = true; }
            check(rejectedEstimate, "undefined valid_mask bit5 is rejected");
        }
        options.publishSingleEdge = false;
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
        // 近宽远窄的直道。复现先前已进入 RIGHT_BEGIN、随后连续看见双边的情形。
        cv::Mat corridor(480,640,CV_8UC3,cv::Scalar(180,50,20));
        const std::vector<cv::Point> bounds{{54,479},{240,0},{365,0},{554,479}};
        cv::fillConvexPoly(corridor, bounds, cv::Scalar(220,220,220));
        resetVisionState();
        ringMachine.state = bird::RingState::RightBegin;
        const auto held = img_handle(corridor,false,process);
        check(held.ring == bird::RingState::RightBegin && held.pursuit.valid &&
              held.wireObservation.validMask == 0 && held.wireObservation.confidence == 0,
              "a ring preview can be valid locally while the wire observation is invalid");
        FrameResult recovered;
        for (int i = 0; i < 5; ++i) recovered = img_handle(corridor,false,process);
        check(recovered.ring == bird::RingState::None && recovered.pursuit.valid &&
              recovered.wireObservation.validMask == vision_link::CurvatureValid &&
              recovered.wireObservation.confidence == 1000 &&
              recovered.wireObservation.curvatureMilli == std::lround(-recovered.pursuit.curvature * 1000.0),
              "ordinary track resumes publishing measured curvature after a false RIGHT_BEGIN");
        // 直道远端的接缝在边线上留下短小的侧向折角。
        cv::Mat seam = corridor.clone();
        cv::rectangle(seam, {397,104}, {437,118}, cv::Scalar(220,220,220), cv::FILLED);
        for (const auto initial : {bird::RingState::None, bird::RingState::RightBegin,
                                   bird::RingState::RightIn}) {
            resetVisionState();
            ringMachine.state = initial;
            for (int i = 0; i < 10; ++i) {
                const auto current = img_handle(seam,false,process);
                if (initial == bird::RingState::None || i >= 5)
                    check(current.ring == bird::RingState::None && current.pursuit.valid &&
                          current.wireObservation.validMask == vision_link::CurvatureValid,
                          "a distant seam on a straight approach keeps or restores measured curvature");
            }
        }

        // 启用 publishElements 后，环岛与十字状态机激活期间仍上报有效曲率并带对应元素标记。
        ProcessOptions elemProcess = process;
        elemProcess.curvature.publishElements = true;
        resetVisionState();
        ringMachine.state = bird::RingState::RightBegin;
        const auto ringBeginPub = img_handle(corridor, false, elemProcess);
        check(ringBeginPub.ring == bird::RingState::RightBegin && ringBeginPub.pursuit.valid &&
              ringBeginPub.wireObservation.validMask == vision_link::CurvatureValid &&
              ringBeginPub.wireObservation.confidence == 1000 &&
              ringBeginPub.wireObservation.element == vision_link::Element::Ring,
              "publishElements transmits measured curvature and Ring element in RIGHT_BEGIN");

        resetVisionState();
        ringMachine.state = bird::RingState::LeftRunning;
        const auto ringRunPub = img_handle(corridor, false, elemProcess);
        check(ringRunPub.ring == bird::RingState::LeftRunning && ringRunPub.pursuit.valid &&
              ringRunPub.wireObservation.validMask == vision_link::CurvatureValid &&
              ringRunPub.wireObservation.confidence == 1000 &&
              ringRunPub.wireObservation.element == vision_link::Element::Ring,
              "publishElements transmits measured curvature and Ring element in LEFT_RUNNING");

        resetVisionState();
        crossMachine.state = bird::CrossState::In;
        const auto crossInPub = img_handle(corridor, false, elemProcess);
        check(crossInPub.cross == bird::CrossState::In && crossInPub.pursuit.valid &&
              crossInPub.wireObservation.validMask == vision_link::CurvatureValid &&
              crossInPub.wireObservation.confidence == 1000 &&
              crossInPub.wireObservation.element == vision_link::Element::Cross,
              "publishElements transmits measured curvature and Cross element in CROSS_IN");
        std::cout << "All curvature tests passed; real camera calibration and F407 integration remain unverified.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n'; return 1;
    }
}
