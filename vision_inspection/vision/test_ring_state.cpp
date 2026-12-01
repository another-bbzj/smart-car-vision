#include "ring_state.hpp"
#include "center_select.hpp"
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

// 构造一条"先竖直向上、再按 deg 度折转"的边线，用于检验角度区间。
// 折角两侧各留 120 px，保证 ±4 采样窗口能落在直线段上。
std::vector<cv::Point2f> kinkedEdge(float deg, float x = 150.f) {
    std::vector<cv::Point2f> v{{x, 460.f}, {x, 340.f}};
    const float rad = deg * static_cast<float>(CV_PI) / 180.f;
    const cv::Point2f dir(std::sin(rad), -std::cos(rad));
    for (int i = 1; i <= 24; ++i)
        v.emplace_back(x + dir.x * i * 5.f, 340.f + dir.y * i * 5.f);
    return bird::resamplePoints(v, 5.f);
}

int main() {
    try {
        // 环岛内整条边线消失是常态：这里用空边线驱动状态机，
        // 旧实现会在 leftLine.front()/rightLine.front() 上越界访问。
        const std::vector<cv::Point2f> empty;
        const auto left = straightEdge(150.f);
        const auto right = straightEdge(450.f);

        // 十字近似直角（90°）不应成为环岛候选；40–60° 与 120–140° 才是环岛。
        const auto rightAngle = kinkedEdge(90.f);
        const auto ringAcute = kinkedEdge(50.f);
        const auto ringObtuse = kinkedEdge(130.f);
        const auto rightEntry = kinkedEdge(90.f, 450.f);
        cv::Point2f corner;
        float detectedAngle = 0.f;
        check(bird::findCorner(rightAngle, corner, detectedAngle),
              "generic corner detection still recognizes a right-angle cross corner");
        check(!bird::detectLeftRingBegin(rightAngle, right, corner),
              "right-angle corner is excluded from the left-ring entrance band");
        check(!bird::detectRightRingBegin(left, rightEntry, corner),
              "right-angle corner is excluded symmetrically from the right-ring entrance");
        check(bird::detectLeftRingBegin(ringAcute, right, corner),
              "acute ring-like corner with an opposite straight edge is still accepted");
        check(bird::detectLeftRingBegin(ringObtuse, right, corner),
              "obtuse ring-like corner with an opposite straight edge is still accepted");
        check(!bird::detectLeftRingBegin(ringAcute, rightEntry, corner),
              "corners on both sides still veto ring classification");
        check(!bird::detectLeftRingBegin(left, right, corner),
              "parallel straight edges alone do not form a ring entrance");
        bird::RingStateMachine entryMachine;
        entryMachine.update(bird::detectLeftRingBegin(ringAcute, right, corner),
                            false, true, false, ringAcute, right);
        check(entryMachine.state == bird::RingState::None, "one acute-corner frame does not enter LEFT_BEGIN");
        entryMachine.update(bird::detectLeftRingBegin(ringAcute, right, corner),
                            false, true, false, ringAcute, right);
        check(entryMachine.state == bird::RingState::LeftBegin, "two consecutive acute-corner frames enter LEFT_BEGIN");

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

        // 环岛必须能自己退出：入口误判要能撤销，Begin/End 停留过久要强制解锁。
        {
            // 入口阶段对侧外线连续不是长直（普通急弯）→ 撤销环岛。
            bird::RingStateMachine aborted;
            for (int i = 0; i < 4; ++i) aborted.update(true, false, false, false, left, right);
            check(aborted.state == bird::RingState::LeftBegin, "ring entrance reached LEFT_BEGIN");
            std::vector<cv::Point2f> curved;
            for (int i = 0; i < 60; ++i) curved.emplace_back(450.f + 0.03f * i * i, 460.f - i * 5.f);
            for (int i = 0; i < 4 && aborted.state != bird::RingState::None; ++i)
                aborted.update(false, false, false, false, left, curved);
            check(aborted.state == bird::RingState::None,
                  "a curving outer edge cancels a false ring entrance");

            // Begin 停留过久 → 强制解锁，避免状态机锁死。
            bird::RingStateMachine stuck;
            for (int i = 0; i < 4; ++i) stuck.update(true, false, false, false, left, right);
            for (int i = 0; i < 130 && stuck.state != bird::RingState::None; ++i)
                stuck.update(false, false, true, true, left, right);
            check(stuck.state == bird::RingState::None, "LEFT_BEGIN unlocks by frame timeout");
        }

        // 环岛选线回退：内侧中线过短时改用外侧中线，而不是完全丢失。
        {
            const std::vector<cv::Point2f> longCenter(20, cv::Point2f(300.f, 400.f));
            const std::vector<cv::Point2f> shortCenter(3, cv::Point2f(320.f, 400.f));
            const auto running = bird::selectRingCenter(bird::RingState::LeftRunning, shortCenter, longCenter);
            check(running.line == &longCenter &&
                  std::string(running.side) == "RIGHT_RING_OUTER",
                  "left-running ring falls back to the outer centre when the inner one is short");
            const auto begin = bird::selectRingCenter(bird::RingState::LeftIn,
                                                      std::vector<cv::Point2f>{}, longCenter);
            check(begin.line == &longCenter && std::string(begin.side) == "RIGHT_RING_FB",
                  "ring selection falls back to whichever centre still exists");
        }

        std::cout << "All ring state tests passed. Real ring geometry still needs field validation.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
