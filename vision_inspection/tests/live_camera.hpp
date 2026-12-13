#pragma once

#include <opencv2/core.hpp>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

// 摄像头读取和解码由一个线程独占。主循环慢时只覆盖尚未领取的那一帧。
class LiveCamera {
public:
    using Clock = std::chrono::steady_clock;
    struct Frame {
        cv::Mat image;
        Clock::time_point started, received;
        std::uint64_t sequence = 0;
    };

    explicit LiveCamera(std::function<bool(cv::Mat&)> read)
        : worker_([this, read = std::move(read)] { run(read); }) {}

    ~LiveCamera() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        changed_.notify_all();
        worker_.join();
    }

    bool take(Frame& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        // 即使摄像头断开，主线程也能定期处理串口握手。
        changed_.wait_for(lock, std::chrono::milliseconds(20),
                          [&] { return !latest_.image.empty() || error_; });
        if (error_) std::rethrow_exception(error_);
        if (latest_.image.empty()) return false;
        out = std::move(latest_);
        return true;
    }

    bool streaming() {
        std::lock_guard<std::mutex> lock(mutex_);
        return online_ && Clock::now() - lastReceived_ < std::chrono::milliseconds(200);
    }

private:
    void run(const std::function<bool(cv::Mat&)>& read) {
        try {
            std::uint64_t sequence = 0;
            std::unique_lock<std::mutex> lock(mutex_);
            while (!stopping_) {
                lock.unlock();
                Frame next;
                next.started = Clock::now();
                const bool ok = read(next.image) && !next.image.empty();
                next.received = Clock::now();
                lock.lock();
                online_ = ok;
                if (!ok) {
                    latest_ = {};
                    changed_.wait_for(lock, std::chrono::milliseconds(500), [&] { return stopping_; });
                    continue;
                }
                next.sequence = ++sequence;
                lastReceived_ = next.received;
                latest_ = std::move(next);
                changed_.notify_all();
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            error_ = std::current_exception();
            changed_.notify_all();
        }
    }

    std::mutex mutex_;
    std::condition_variable changed_;
    Frame latest_;
    Clock::time_point lastReceived_{};
    bool online_ = false;
    bool stopping_ = false;
    std::exception_ptr error_;
    std::thread worker_; // 最后构造，析构时先 join 再释放其余成员。
};
