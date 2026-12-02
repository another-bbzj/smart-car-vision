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
        {
            cv::Mat mask(24, 32, CV_8U, cv::Scalar(255));
            cv::Mat blueMask = cv::Mat::zeros(mask.size(), CV_8U);
            mask(cv::Rect(10, 10, 2, 2)).setTo(0); // Exactly at the area limit.
            mask(cv::Rect(15, 10, 3, 2)).setTo(0);
            mask.at<uchar>(15, 18) = 0;
            mask.at<uchar>(16, 19) = 0; // Diagonal blue neighbour just outside candidate bounds.
            blueMask.at<uchar>(16, 19) = 255;
            auto expected = mask.clone();
            expected(cv::Rect(10, 10, 2, 2)).setTo(255);
            track::fillSmallNonBlueHoles(mask, blueMask, 4);
            check(cv::norm(mask, expected, cv::NORM_INF) == 0,
                  "cropped hole filling preserves area limits and diagonal blue connections");
            mask.setTo(0);
            mask(cv::Rect(4, 4, 16, 12)).setTo(255);
            mask.at<uchar>(4, 10) = 0;  // Open to the background above the road.
            mask.at<uchar>(5, 15) = 0;  // Enclosed one row inside the road.
            blueMask.setTo(0);
            expected = mask.clone();
            expected.at<uchar>(5, 15) = 255;
            track::fillSmallNonBlueHoles(mask, blueMask, 4);
            check(cv::norm(mask, expected, cv::NORM_INF) == 0,
                  "road bounding box preserves open gaps and fills enclosed holes near its edge");
        }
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
        bird::CenterLineSelector selector;
        for (std::size_t count : {2u, 3u}) {
            const std::vector<cv::Point2f> stub(line.begin(), line.begin() + count);
            const auto pick = [&](const auto& left, const auto& right) {
                return selector.update(bird::CrossState::None, left, right, options.vehiclePoint,
                                       left.size(), right.size()).line;
            };
            check(pick(stub, line) == &line, "ordinary bend uses long right edge when left is a stub");
            check(pick(line, stub) == &line, "ordinary bend uses long left edge when right is a stub");
            const std::vector<cv::Point2f> otherStub = stub;
            check(pick(stub, otherStub) == &stub, "two short edges retain the ordinary fallback");
        }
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

        // 120° 窄视野发卡弯：近端全宽贴边（leftClipped && rightClipped）且远端向左急拐，
        // findClippedSeed 通过边框向上抓起单边起爬点，主链路给出有效左转预瞄与曲率。
        {
            cv::Mat hairpin120(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            cv::rectangle(hairpin120, cv::Rect(0, 260, 640, 220), cv::Scalar(220, 220, 220), cv::FILLED);
            const std::vector<cv::Point> upperBend{{0, 260}, {500, 260}, {240, 120}, {0, 120}};
            cv::fillConvexPoly(hairpin120, upperBend, cv::Scalar(220, 220, 220));
            const auto fullBottomObs = track::segment(hairpin120, c);
            check(!fullBottomObs.seedFound, "full-width bottom road rejects normal two-sided seed");
            track::Observation borderProbe;
            borderProbe.roadMask = fullBottomObs.roadMask;
            borderProbe.blueMask = fullBottomObs.blueMask;
            track::findClippedSeed(borderProbe, c);
            check(borderProbe.seedFound && borderProbe.leftX == -1 && borderProbe.rightX > 0,
                  "border climb recovers single-edge seed on bottom-clipped 120-deg hairpin");
            ProcessOptions hairpinOpts; hairpinOpts.mode = TrackMode::Hsv;
            hairpinOpts.curvature.enabled = true;
            hairpinOpts.curvature.publishSingleEdge = true;
            hairpinOpts.singleEdgeTrusted = true;
            resetVisionState();
            const auto hp = img_handle(hairpin120, false, hairpinOpts);
            check(hp.seedFound && hp.previewFound && hp.pursuit.valid && hp.pursuit.curvature < 0.f,
                  "120-deg bottom-clipped left hairpin yields valid left-turning preview and curvature");
        }

        // 180° U 型发卡弯二值掩膜：迷宫爬线横穿弯顶超过 80 px 而不被 y 停滞 50 步截断。
        {
            cv::Mat uMask = cv::Mat::zeros(480, 640, CV_8UC1);
            cv::ellipse(uMask, cv::Point(320, 260), cv::Size(160, 140), 0.0, 180.0, 360.0, cv::Scalar(255), 70);
            cv::rectangle(uMask, cv::Rect(125, 260, 70, 160), cv::Scalar(255), cv::FILLED);
            cv::rectangle(uMask, cv::Rect(445, 260, 70, 160), cv::Scalar(255), cv::FILLED);
            const auto uOuter = mazeWalk(uMask, 126, 400, +1, true);
            const auto uInner = mazeWalk(uMask, 193, 400, -1, true);
            int minOuter = 640, maxOuter = 0, minInner = 640, maxInner = 0;
            for (const auto& p : uOuter) { minOuter = std::min(minOuter, p.x); maxOuter = std::max(maxOuter, p.x); }
            for (const auto& p : uInner) { minInner = std::min(minInner, p.x); maxInner = std::max(maxInner, p.x); }
            check(maxOuter - minOuter > 200 && maxInner - minInner > 180,
                  "mazeWalk traverses across 180-deg U-turn apex without 50-step y stall");
        }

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
