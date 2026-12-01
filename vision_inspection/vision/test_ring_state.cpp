#include "ring_state.hpp"
#include "center_select.hpp"
#include <cmath>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <vector>

// 断言失败立即退出，避免把越界访问或错误状态迁移当成可用结果。
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 构造一条从近到远、基本笔直且足够长的边线。
std::vector<cv::Point2f> straightEdge(float x) {
    std::vector<cv::Point2f> line;
    for (int i = 0; i < 60; ++i) line.emplace_back(x, 460.f - i * 5.f);
    return line;
}

// 把折线按与运行链路相同的 5 px 步长采样，保留折角两侧的检测窗口。
std::vector<cv::Point2f> sampledEdge(std::initializer_list<cv::Point2f> vertices) {
    return bird::resamplePoints(std::vector<cv::Point2f>(vertices), 5.f);
}

int main() {
    try {
        // 环岛内整条边线消失是常态：这里用空边线驱动状态机，
        // 旧实现会在 leftLine.front()/rightLine.front() 上越界访问。
        const std::vector<cv::Point2f> empty;
        const auto left = straightEdge(150.f);
        const auto right = straightEdge(450.f);

        // 恢复原入口判据：一侧有角点、对侧长直且无角点即提出候选，仍需连续 4 帧。
        const auto leftEntry = sampledEdge({{150, 460}, {150, 340}, {90, 340}, {90, 270}, {150, 270}, {150, 195}});
        const auto rightEntry = sampledEdge({{450, 460}, {450, 340}, {510, 340}, {510, 270}, {450, 270}, {450, 195}});
        cv::Point2f corner;
        check(bird::detectLeftRingBegin(leftEntry, right, corner),
              "left corner with a straight right edge proposes a left ring");
        check(bird::detectRightRingBegin(left, rightEntry, corner),
              "right corner with a straight left edge proposes a right ring");
        check(!bird::detectLeftRingBegin(leftEntry, rightEntry, corner),
              "both sides having corners does not enter a ring");
        check(!bird::detectLeftRingBegin(left, right, corner),
              "parallel straight edges alone do not form a ring entrance");
        bird::RingStateMachine entryMachine;
        for (int i = 0; i < 3; ++i)
            entryMachine.update(bird::detectLeftRingBegin(leftEntry, right, corner),
                                false, true, false, leftEntry, right);
        check(entryMachine.state == bird::RingState::None, "three corner frames do not enter LEFT_BEGIN");
        entryMachine.update(bird::detectLeftRingBegin(leftEntry, right, corner),
                            false, true, false, leftEntry, right);
        check(entryMachine.state == bird::RingState::LeftBegin, "four consecutive corner frames enter LEFT_BEGIN");

        for (bool rightSide : {false, true}) {
            bird::RingStateMachine entry;
            const auto begin = rightSide ? bird::RingState::RightBegin : bird::RingState::LeftBegin;
            for (int i = 0; i < 4; ++i)
                entry.update(!rightSide, rightSide, !rightSide, rightSide,
                             rightSide ? left : leftEntry, rightSide ? rightEntry : right);
            for (int i = 0; i < 5; ++i)
                check(entry.update(false, false, false, false, left, right) == begin,
                      "a brief straight view preserves the ring entrance");
            entry.update(false, false, !rightSide, rightSide,
                         rightSide ? left : leftEntry, rightSide ? rightEntry : right);
            for (int i = 0; i < 5; ++i)
                check(entry.update(false, false, false, false, left, right) == begin,
                      "a renewed entry corner restarts straight confirmation");
            check(entry.update(false, false, false, false, left, right) == bird::RingState::None,
                  "sustained straight edges clear a false ring entrance");
            for (int i = 0; i < 4; ++i)
                entry.update(!rightSide, rightSide, !rightSide, rightSide,
                             rightSide ? left : leftEntry, rightSide ? rightEntry : right);
            for (int i = 0; i < 2; ++i)
                entry.update(false, false, false, false, rightSide ? left : empty, rightSide ? empty : right);
            for (int i = 0; i < 2; ++i)
                entry.update(false, false, false, false, left, right);
            check(entry.state == (rightSide ? bird::RingState::RightIn : bird::RingState::LeftIn),
                  "inner edge loss and recovery still advances a genuine ring entrance");
        }

        // 车身斜对直道时，单边的横向变化也会超过入环转弯阈值。
        for (bool rightSide : {false, true}) {
            const auto in = rightSide ? bird::RingState::RightIn : bird::RingState::LeftIn;
            const float dx = rightSide ? 2.f : -2.f;
            std::vector<cv::Point2f> a, b;
            for (int i = 0; i < 60; ++i) {
                a.emplace_back(200.f + dx*i, 460.f - 5.f*i);
                b.emplace_back(a.back().x + 192.f, a.back().y);
            }
            bird::RingStateMachine ring;
            ring.state = in;
            for (int i = 0; i < 6; ++i) ring.update(false,false,false,false,a,b);
            check(ring.state == bird::RingState::None, "parallel diagonal edges clear a false IN");
            // 真实转弯只有外侧边向环内弯，内侧缺失，此时仍应转入 RUNNING。
            ring.state = in;
            for (int i = 0; i < 3; ++i)
                ring.update(false,false,false,false,rightSide ? a : empty,rightSide ? empty : b);
            check(ring.state == (rightSide ? bird::RingState::RightRunning : bird::RingState::LeftRunning),
                  "turn evidence on a lone outer edge still enters RUNNING");
        }

        bird::RingStateMachine machine;
        // 连续上报左侧入口候选，进入 LeftBegin。
        for (int i = 0; i < 5; ++i) machine.update(true, false, false, false, left, right);
        check(machine.state == bird::RingState::LeftBegin, "left entry candidate reaches LEFT_BEGIN");

        // 之后左右边线都完全消失（路口/环岛内部），旧实现在这里越界。
        for (int i = 0; i < 10; ++i) machine.update(false, false, false, false, empty, empty);
        check(machine.state == bird::RingState::LeftBegin,
              "empty edges are handled without touching front() and do not leave LEFT_BEGIN");

        // 右侧同样验证一次。
        bird::RingStateMachine rightMachine;
        for (int i = 0; i < 5; ++i) rightMachine.update(false, true, false, false, left, right);
        check(rightMachine.state == bird::RingState::RightBegin, "right entry candidate reaches RIGHT_BEGIN");
        for (int i = 0; i < 10; ++i) rightMachine.update(false, false, false, false, empty, empty);
        check(rightMachine.state == bird::RingState::RightBegin,
              "empty edges are handled in RIGHT_BEGIN as well");

        // 只有一边为空、另一边正常时也必须安全。
        for (int i = 0; i < 5; ++i) machine.update(true, false, true, false, empty, right);
        check(machine.state == bird::RingState::LeftBegin, "one empty edge with a corner flag stays safe");

        // 长直道判定对空线和短线的既有行为不变。
        check(!bird::isLongStraight(empty), "empty edge is not a long straight");
        check(!bird::isLongStraight(std::vector<cv::Point2f>{{0.f, 0.f}}), "single-point edge is not a long straight");
        check(bird::isLongStraight(left), "long straight edge is still detected");

        // 平滑大半径圆弧弯道外侧不能通过长直道判定，也不能误触环岛入口。
        std::vector<cv::Point2f> smoothArc;
        const float radiusPx = 250.f;
        for (int i = 0; i < 60; ++i) {
            const float theta = (static_cast<float>(i) * 5.f) / radiusPx;
            smoothArc.emplace_back(200.f + radiusPx * (1.f - std::cos(theta)),
                                   460.f - radiusPx * std::sin(theta));
        }
        check(!bird::isLongStraight(smoothArc), "smooth circular outer curve is not mistaken for a long straight");
        check(!bird::detectLeftRingBegin(leftEntry, smoothArc, corner),
              "left corner with curving outer edge does not propose a left ring");
        check(!bird::detectRightRingBegin(smoothArc, rightEntry, corner),
              "right corner with curving outer edge does not propose a right ring");

        // 若已进入 LEFT_BEGIN 但对侧外线持续呈弧线弯曲，必须在 4 帧内退出防锁死。
        bird::RingStateMachine curvedExit;
        for (int i = 0; i < 4; ++i)
            curvedExit.update(true, false, true, false, leftEntry, right);
        check(curvedExit.state == bird::RingState::LeftBegin, "fixture enters LEFT_BEGIN before curving outer wall");
        for (int i = 0; i < 4; ++i)
            curvedExit.update(false, false, false, false, empty, smoothArc);
        check(curvedExit.state == bird::RingState::None,
              "curving outer wall clears a false LEFT_BEGIN instead of locking out");

        // 环内运行阶段当内壁过短时回退到可用外侧壁。
        const auto outerFallbackL = bird::selectRingCenter(bird::RingState::LeftRunning, empty, right);
        check(outerFallbackL.line == &right, "LEFT_RUNNING falls back to outer right wall when inner wall is missing");
        const auto outerFallbackR = bird::selectRingCenter(bird::RingState::RightRunning, left, empty);
        check(outerFallbackR.line == &left, "RIGHT_RUNNING falls back to outer left wall when inner wall is missing");

        std::cout << "All ring state tests passed. Real ring geometry still needs field validation.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
