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
                                                      rightCorner, targetY, filledL, filledR);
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

        // 单侧直角角点必须先进入十字状态，不能落进环岛入口判据。
        {
            const auto leftRightAngle = bird::resamplePoints({{204, 460}, {204, 350}, {134, 350}, {134, 240}}, 5.f);
            const auto rightStraight = bird::resamplePoints({{396, 460}, {396, 300}}, 5.f);
            cv::Point2f corner;
            check(bird::hasRightAngleCorner(leftRightAngle, corner),
                  "a near-90-degree corner is recognised as a cross corner");
            const auto ringLike = bird::resamplePoints({{204, 460}, {204, 350}, {280, 286}, {300, 230}}, 5.f);
            check(!bird::hasRightAngleCorner(ringLike, corner),
                  "a clearly non-right-angle corner is not claimed by the cross detector");
            check(!bird::detectLeftRingBegin(leftRightAngle, rightStraight, corner),
                  "the same single corner is no longer a ring candidate");
            // 只统计单侧时，另一侧直线不应产生第二个直角角点。
            check(!bird::hasRightAngleCorner(rightStraight, corner),
                  "a straight edge has no cross corner");
            bird::CrossStateMachine machine;
            for (int i = 0; i < 2; ++i)
                machine.update(true, {0.f, 0.f}, {0.f, 0.f}, {320.f, 513.f},
                               leftRightAngle.size(), rightStraight.size());
            check(machine.state == bird::CrossState::Begin,
                  "two frames of a single-side right-angle corner enter CROSS_BEGIN");
            machine.update(true, {0.f, 0.f}, {0.f, 0.f}, {320.f, 513.f},
                           leftRightAngle.size(), rightStraight.size());
            check(machine.state != bird::CrossState::None,
                  "the cross state stays latched while the single corner persists");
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

        // 光滑 180° 发卡弯（R48-R50，约 110 px 半径）经二阶差分角点置信度过滤，绝不误判成十字角点。
        {
            std::vector<cv::Point2f> hairpinArc;
            for (int deg = 180; deg >= 0; deg -= 3) {
                const float rad = static_cast<float>(deg) * static_cast<float>(CV_PI) / 180.f;
                hairpinArc.emplace_back(310.f + 110.f * std::cos(rad), 420.f - 110.f * std::sin(rad));
            }
            const auto sampledHairpin = bird::resamplePoints(hairpinArc, 5.f);
            cv::Point2f fakeCorner;
            float fakeAngle = 0.f;
            check(!bird::findCorner(sampledHairpin, fakeCorner, fakeAngle) &&
                  !bird::hasRightAngleCorner(sampledHairpin, fakeCorner),
                  "smooth 180-degree hairpin arc is never misclassified as a crossroad corner");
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

        std::cout << "All cross-fill tests passed. Real crossroad geometry still needs field validation.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
