#include "img_handle.hpp"
#include <filesystem>
#include <iostream>
#include <stdexcept>

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}
cv::Mat road() {
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
    cv::rectangle(image, cv::Rect(200, 0, 240, 480), cv::Scalar(220, 220, 220), cv::FILLED);
    return image;
}
int main(int argc, char** argv) {
    try {
        const track::FrontendConfig c;
        auto straight = road();
        auto a = track::segment(straight, c);
        check(a.seedFound && a.leftX == 200 && a.rightX == 439, "white road on blue background has expected seed");
        auto dim = straight.clone(); dim.convertTo(dim, -1, 0.65);
        check(track::segment(dim, c).seedFound, "moderately dim synthetic road still acquired");
        check(!track::segment(cv::Mat(480, 640, CV_8UC3, cv::Scalar(255,255,255)), c).seedFound,
              "all-white frame rejected without blue support");
        cv::Mat blue(480, 640, CV_8UC3, cv::Scalar(180,50,20));
        check(!track::segment(blue, c).seedFound, "all-blue frame rejected");
        auto grayBackground = road();
        grayBackground(cv::Rect(0,0,200,480)).setTo(cv::Scalar(20,20,20));
        grayBackground(cv::Rect(440,0,200,480)).setTo(cv::Scalar(20,20,20));
        check(!track::segment(grayBackground, c).seedFound, "HSV mode rejects dark non-blue background");
        for (const auto& color : {cv::Scalar(0,0,220), cv::Scalar(0,220,0), cv::Scalar(0,220,220)}) {
            auto obstacle = road(); cv::circle(obstacle, cv::Point(320,455), 14, color, cv::FILLED);
            auto o = track::segment(obstacle, c);
            check(o.seedFound && o.roadMask.at<uchar>(455,320) == 255,
                  "small enclosed colored hole does not split the road seed");
        }
        auto blueHole = road(); cv::circle(blueHole, {320,400}, 14, cv::Scalar(180,50,20), cv::FILLED);
        check(track::segment(blueHole, c).roadMask.at<uchar>(400,320) == 0, "blue hole never filled");
        auto gap = road();
        cv::rectangle(gap, cv::Rect(0,260,640,220), cv::Scalar(180,50,20), cv::FILLED);
        check(!track::segment(gap, c).seedFound, "distant white road beyond gap is not acquired as near road");
        auto narrowGap = road(); narrowGap.row(350).setTo(cv::Scalar(180,50,20));
        check(track::segment(narrowGap, c).roadMask.at<uchar>(350,320) == 0, "closing does not bridge blue strip");
        auto edgeRoad = road(); cv::rectangle(edgeRoad, cv::Rect(0,0,210,480), cv::Scalar(220,220,220), cv::FILLED);
        check(!track::segment(edgeRoad, c).seedFound, "road with clipped boundary is reported unavailable");
        check(!track::segment(cv::Mat(), c).seedFound, "empty input has no seed");
        bool rejected = false;
        try { auto invalid = c; invalid.closeKernel = 4; invalid.validate(); } catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "even morphology kernel rejected");
        auto contour = mazeWalk(a.roadMask, a.leftX + 1, a.seedY, 1, true);
        check(!contour.empty(), "binary boundary walker finds road boundary");
        bool inside = true;
        for (const auto& p : contour) inside = inside && a.roadMask.at<uchar>(p) != 0;
        check(inside, "binary boundary walker never steps onto blue background");
        check(mazeWalk(cv::Mat::zeros(480,640,CV_8UC1),320,450,1,true).empty(), "black mask does not become traversable");
        ProcessOptions options; options.mode = TrackMode::Hsv;
        resetVisionState();
        (void)img_handle(straight, false, options);
        const auto lost = img_handle(blue, false, options);
        check(!lost.seedFound && !lost.previewFound && !lost.pursuit.valid && lost.leftPoints == 0 && lost.rightPoints == 0,
              "valid-looking previous frame does not leak output into a lost-track frame");
        // 参考点移到画面外仍可预瞄；主链路计算不得偷偷使用旧的固定坐标。
        ProcessOptions customVehicle = options;
        customVehicle.vehiclePoint = {325.f, 513.f};
        resetVisionState();
        const auto custom = img_handle(straight, false, customVehicle);
        resetVisionState();
        const auto original = img_handle(straight, false, options);
        check(original.pursuit.valid && custom.pursuit.valid &&
              std::abs(custom.pursuit.curvature - original.pursuit.curvature) > 0.01f,
              "an off-canvas vehicle reference changes the tracking curvature in the main pipeline");
        const auto line = bird::resamplePoints({{300.f, 480.f}, {300.f, 220.f}}, 5.f);
        cv::Point2f defaultTarget, shiftedTarget;
        check(bird::findPreviewPoint(line, {300.f, 460.f}, defaultTarget, 80.f) &&
              bird::findPreviewPoint(line, {300.f, 513.f}, shiftedTarget, 80.f) &&
              defaultTarget.y == 380.f && shiftedTarget.y == 400.f,
              "preview starts from the nearest sample to the supplied reference, not a hardcoded pixel");

        // 单边回退：道路贴住图像边缘时，双边种子按“另一侧被裁切”拒绝。
        auto clippedLeft = road();
        clippedLeft(cv::Rect(200, 0, 240, 480)).setTo(cv::Scalar(180, 50, 20));
        clippedLeft(cv::Rect(0, 0, 300, 480)).setTo(cv::Scalar(220, 220, 220));
        const auto clippedObs = track::segment(clippedLeft, c);
        check(!clippedObs.seedFound, "road touching the left frame edge is rejected by the two-sided seed");
        track::Observation clippedProbe;
        clippedProbe.roadMask = clippedObs.roadMask;
        clippedProbe.blueMask = clippedObs.blueMask;
        track::findClippedSeed(clippedProbe, c);
        check(clippedProbe.seedFound && clippedProbe.leftX == -1 && clippedProbe.rightX > 0,
              "clipped seed keeps only the visible right border of the road");

        // 单边可见时默认继续巡线，不再要求 --single-edge-preview；
        // 曲率仍受 publishSingleEdge 门控；显式开启时通过 bit4 上报估计值。
        ProcessOptions oneSide; oneSide.mode = TrackMode::Hsv;
        oneSide.curvature.enabled = true;
        resetVisionState();
        const auto oneSideDefault = img_handle(clippedLeft, false, oneSide);
        check(oneSideDefault.seedFound && oneSideDefault.singleEdge && oneSideDefault.previewFound,
              "one visible boundary continues through preview without an opt-in flag");
        check((oneSideDefault.wireObservation.validMask & vision_link::CurvatureValid) == 0,
              "one-side estimated curvature remains disabled until explicitly allowed");
        ProcessOptions oneSideSend = oneSide;
        oneSideSend.curvature.publishSingleEdge = true;
        resetVisionState();
        const auto oneSideEstimated = img_handle(clippedLeft, false, oneSideSend);
        check(oneSideEstimated.previewFound &&
              oneSideEstimated.wireObservation.validMask ==
                  (vision_link::CurvatureValid | vision_link::EstimatedCurvature) &&
              oneSideEstimated.wireObservation.confidence == 450,
              "one-side preview curvature is sent as an estimated bit4 observation when allowed");

        // 即使开启图传，控制结果与单边估计一致，且只画调试图。
        ProcessOptions debugOnly = oneSide;
        debugOnly.renderDiagnostics = true;
        resetVisionState();
        const auto dbg = img_handle(clippedLeft, false, debugOnly);
        check(dbg.seedFound && dbg.singleEdge,
              "single-edge debug rendering preserves the valid one-side tracking state");
        long cyan = 0, magenta = 0;
        for (int y = 0; y < dbg.birdImage.rows; ++y) {
            const auto* row = dbg.birdImage.ptr<cv::Vec3b>(y);
            for (int x = 0; x < dbg.birdImage.cols; ++x) {
                if (row[x][0] == 0 && row[x][1] == 255 && row[x][2] == 255) ++cyan;
                if (row[x][0] == 255 && row[x][1] == 0 && row[x][2] == 255) ++magenta;
            }
        }
        if (cyan <= 50)
            std::cerr << "debug colour in bird view: cyan=" << cyan << '\n';
        check(cyan > 50, "bird view draws the single visible edge for debugging");
        // 可信单边：同样一帧，改成 mask=bit2、置信度 1000（不带 bit4），
        // 控制端就会把它当实测、不再做 200 ms 衰减。
        ProcessOptions trusted = oneSideSend;
        trusted.singleEdgeTrusted = true;
        resetVisionState();
        const auto trustedFrame = img_handle(clippedLeft, false, trusted);
        check(trustedFrame.previewFound &&
              trustedFrame.wireObservation.validMask == vision_link::CurvatureValid &&
              trustedFrame.wireObservation.confidence == 1000,
              "trusted single-edge curvature is published as measured without bit4");
        ProcessOptions single; single.mode = TrackMode::Hsv;
        single.curvature.enabled = true;
        resetVisionState();
        const auto singleFrame = img_handle(clippedLeft, false, single);
        check(singleFrame.seedFound && singleFrame.singleEdge,
              "single-edge fallback reports a clipped estimate separately from a two-sided seed");
        check(singleFrame.selectedSide == std::string("SINGLE_RIGHT_EST"),
              "left-clipped road infers the preview from the visible right border");
        check((singleFrame.wireObservation.validMask & vision_link::CurvatureValid) == 0,
              "single-edge estimate is never published as measured curvature");
        resetVisionState();
        const auto offFrame = img_handle(clippedLeft, false, options);
        check(offFrame.seedFound && offFrame.singleEdge && offFrame.previewFound,
              "single-edge tracking stays active without permission to publish estimated curvature");
        resetVisionState();
        const auto singleLost = img_handle(blue, false, single);
        check(!singleLost.seedFound && !singleLost.singleEdge && !singleLost.pursuit.valid,
              "single-edge fallback cannot invent a road from blue only");
        cv::Mat emptyRoad(480, 640, CV_8UC3, cv::Scalar(20, 20, 20));
        resetVisionState();
        const auto bothLost = img_handle(emptyRoad, false, single);
        check(!bothLost.seedFound && !bothLost.previewFound && !bothLost.pursuit.valid,
              "when both sides are invisible the follower reports loss and emits no preview");
        bool badSize = false;
        try { (void)img_handle(cv::Mat(240,320,CV_8UC3), false, options); } catch (const cv::Exception&) { badSize = true; }
        check(badSize, "wrong calibration resolution rejected");
        if (argc == 2) {
            const std::filesystem::path dir(argv[1]);
            if (!std::filesystem::create_directory(dir)) throw std::runtime_error("Fixture directory already exists");
            cv::imwrite((dir / "straight.png").string(), straight);
            cv::imwrite((dir / "gap.png").string(), gap);
            cv::VideoWriter writer((dir / "sequence.avi").string(), cv::VideoWriter::fourcc('M','J','P','G'),10,{640,480});
            if (!writer.isOpened()) throw std::runtime_error("Cannot create test video");
            for (int i=0; i<5; ++i) writer.write(straight);
            for (int i=0; i<5; ++i) writer.write(blue);
            for (int i=0; i<5; ++i) writer.write(straight);
        }
        std::cout << "All frontend tests passed. Synthetic images do not validate driving.\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
