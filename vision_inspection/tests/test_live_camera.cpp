#include "live_camera.hpp"
#include "frame_freshness.hpp"
#include <atomic>
#include <future>
#include <iostream>
#include <stdexcept>

using namespace std::chrono_literals;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

int main() {
    // Hold the fourth read in progress while the main thread consumes the latest of three frames.
    std::promise<void> fourthRead, resume;
    auto allowFourth = resume.get_future();
    std::atomic<int> reads{0};
    LiveCamera camera([&](cv::Mat& image) {
        const int n = ++reads;
        if (n == 4) {
            fourthRead.set_value();
            if (allowFourth.wait_for(3s) != std::future_status::ready) return false;
            return false; // unplug; the next read must recover
        }
        if (n > 4) std::this_thread::sleep_for(10ms);
        image = cv::Mat(1, 1, CV_32S, cv::Scalar(n));
        return true;
    });
    check(fourthRead.get_future().wait_for(2s) == std::future_status::ready, "camera did not prefetch");
    std::this_thread::sleep_for(210ms);
    LiveCamera::Frame last;
    check(camera.take(last) && last.sequence == 3 && last.image.at<int>(0, 0) == 3, "old frame dequeued");
    const auto age = std::chrono::duration<double, std::milli>(LiveCamera::Clock::now() - last.started);
    check(!vision_link::checkFreshness(age.count()).send, "queue wait omitted from observation age");
    LiveCamera::Frame next;
    check(!camera.take(next), "frame delivered twice");
    check(!camera.streaming(), "stalled stream still marked online");
    resume.set_value();
    const auto deadline = LiveCamera::Clock::now() + 2s;
    while (!camera.take(next) && LiveCamera::Clock::now() < deadline) {}
    check(next.sequence >= 4 && next.image.at<int>(0, 0) >= 5 && camera.streaming(), "camera did not recover");
    check(last.image.at<int>(0, 0) == 3, "published pixels overwritten by next read");
    std::cout << "PASS live capture overlap, latest frame, age, no duplicates, disconnect and recovery\n";
}
