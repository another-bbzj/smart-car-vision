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

        // CrossState::In 若未经过双侧完全丢失，但连续 6 帧看到双侧长直边线，必须自动恢复到 None。
        bird::CrossStateMachine crossRecovery;
        crossRecovery.state = bird::CrossState::In;
        const cv::Point2f veh(300.f, 460.f), zeroCorner(0.f, 0.f);
        for (int i = 0; i < 5; ++i) {
            check(crossRecovery.update(false, zeroCorner, zeroCorner, veh, 45, 45) == bird::CrossState::In,
                  "CROSS_IN holds briefly before straight recovery confirmation");
        }
        check(crossRecovery.update(false, zeroCorner, zeroCorner, veh, 45, 45) == bird::CrossState::None,
              "CROSS_IN exits to None after 6 frames of normal long edges even without total loss");

        std::cout << "All cross-fill tests passed. Real crossroad geometry still needs field validation.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
