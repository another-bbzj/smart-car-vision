#pragma once

#include "vision_link.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>

namespace ring_motion {

enum class MotionSource : std::uint8_t {
    None = 0,
    V5GyroFused = 1,   // STATUS v5 实测累计航向(陀螺融合) + 累计里程
    V5WheelDiff = 2,   // STATUS v5 实测累计航向(无新鲜陀螺，轮差降级) + 累计里程
    V4CompatSpeed = 3, // 旧 v3/v4 兼容降级（仅里程/速度，无实测航向）
    Extrapolated = 4,  // 短时外推（<=40 ms 限制内）
    Stale = 5          // 超过 100 ms 无新样本，已失效
};

inline const char* motionSourceName(MotionSource s) {
    switch (s) {
    case MotionSource::V5GyroFused: return "V5_GYRO";
    case MotionSource::V5WheelDiff: return "V5_WDIFF";
    case MotionSource::V4CompatSpeed: return "V4_COMPAT";
    case MotionSource::Extrapolated: return "V5_EXTRAP";
    case MotionSource::Stale: return "STALE";
    default: return "NONE";
    }
}

struct RingMotionDelta {
    float dsM = 0.f;            // 本帧前进位移（m，前进为正）
    float dYawRightRad = 0.f;   // 本帧航向增量（rad，右转为正 = -(yawNow - yawPrev)）
    float ageMs = 0.f;          // 图像时刻距最近有效运动样本的时间差（ms）
    float speedMps = 0.f;       // 实测线速度（m/s）
    float gyroRateRadSec = 0.f; // 最新新鲜陀螺角速度（rad/s，左正）
    bool gyroFresh = false;
    bool pwmSat = false;
    bool hasYawDelta = false;   // true=dYawRightRad 来自实测航向差（含轮差降级），false=无实测航向
    MotionSource source = MotionSource::None;
    bool valid = false;
};

// 底盘实测运动时间轴缓存（缓存最近 1 s）：
// 1. 解包 F407 32 位 uptime_ms 回绕；
// 2. 扣除可测 UART 传输时间，用接收时刻与板端时钟差的下沿估计稳定时钟偏移（绝不直接相减两台设备绝对时钟）；
// 3. 在图像两帧时间戳之间优先插值累计里程和连续航向；短时外推上限 40 ms，超 100 ms 标记过期；
// 4. 跨 session / motion_epoch / 复位立即清缓存并重锚，绝不把命令当实测、绝不重复积分。
class RingMotionBuffer {
public:
    static constexpr std::int64_t kHistoryWindowUs = 1000000;  // 1.0 s 历史缓存
    static constexpr std::int64_t kMaxExtrapUs = 40000;        // 首轮外推上限 40 ms
    static constexpr std::int64_t kStaleCutoffUs = 100000;     // 超过 100 ms 无新样本标记过期

    void reset() {
        samples_.clear();
        hasSession_ = false;
        session_ = 0;
        hasEpoch_ = false;
        epoch_ = 0;
        hasUptime_ = false;
        lastUptimeMs32_ = 0;
        uptimeWrapHigh_ = 0;
        hasOffset_ = false;
        clockOffsetUs_ = 0;
        offsetHistory_.clear();
        lastQueriedImageUs_ = -1;
        hasQueried_ = false;
    }

    // 每次收到 F407 STATUS 帧时调用（含同一 readStatus 中的多条样本）。
    // rxUs 为香橙派单调时钟微秒接收时刻。
    void push(const vision_link::F407Status& st, std::int64_t rxUs) {
        if (rxUs < 0) return;

        // 会话或 epoch 切换或设备复位：立即清缓存并重锚。
        const bool sessionValid = (st.flags & vision_link::SessionValid) != 0;
        const std::uint32_t effSession = sessionValid ? st.boundSession : 0u;
        if (hasSession_ && effSession != 0u && session_ != 0u && effSession != session_) {
            clearTimeline();
        }
        if (effSession != 0u) {
            session_ = effSession;
            hasSession_ = true;
        }
        if (st.hasV5) {
            if (hasEpoch_ && st.motionEpoch != epoch_) {
                clearTimeline();
            }
            epoch_ = st.motionEpoch;
            hasEpoch_ = true;
        }

        // 解包 32 位 uptime_ms 回绕，同时识别真正复位（显著回退）。
        if (hasUptime_) {
            const bool wrapped = (lastUptimeMs32_ > 0xFFFF0000u && st.uptimeMs < 0x00010000u);
            if (wrapped) {
                uptimeWrapHigh_ += (1ULL << 32);
            } else if (st.uptimeMs < lastUptimeMs32_) {
                const std::uint32_t back = lastUptimeMs32_ - st.uptimeMs;
                if (back > 200u) {
                    // 设备复位：清缓存并重置时钟偏移估计。
                    clearTimeline();
                } else {
                    // 轻微乱序旧包：丢弃，不刷新运动时间轴。
                    return;
                }
            } else if (st.uptimeMs == lastUptimeMs32_) {
                // 同一控制拍重复包：不重复入队。
                return;
            }
        }
        lastUptimeMs32_ = st.uptimeMs;
        hasUptime_ = true;
        const std::uint64_t boardMs64 = uptimeWrapHigh_ + static_cast<std::uint64_t>(st.uptimeMs);
        const std::int64_t boardUs64 = static_cast<std::int64_t>(boardMs64) * 1000;

        // 扣除 115200 8N1 固定串口字节传输时间（62 B ≈ 5.38 ms，50 B ≈ 4.34 ms）。
        const std::int64_t frameBytes = st.hasV5 ? 62 : (st.hasV4 ? 50 : (st.hasV3 ? 44 : 38));
        const std::int64_t transitUs = (frameBytes * 10 * 1000000LL) / 115200LL;
        const std::int64_t rawOffsetUs = (rxUs - transitUs) - boardUs64;

        // 下沿时钟偏移估计：操作系统调度抖动只会增大 rxUs，取最近窗口最小偏移作为真偏移下沿。
        offsetHistory_.push_back({rxUs, rawOffsetUs});
        while (!offsetHistory_.empty() && rxUs - offsetHistory_.front().rxUs > 2000000) {
            offsetHistory_.pop_front();
        }
        std::int64_t minOff = rawOffsetUs;
        for (const auto& oh : offsetHistory_) {
            if (oh.offsetUs < minOff) minOff = oh.offsetUs;
        }
        clockOffsetUs_ = minOff;
        hasOffset_ = true;

        Sample samp{};
        samp.boardUs = boardUs64;
        samp.hostUs = boardUs64 + clockOffsetUs_;
        samp.rxUs = rxUs;
        samp.odomM = st.hasV3 ? (static_cast<double>(st.odomMm) * 0.001) : 0.0;
        samp.odomValid = st.hasV5
            ? ((st.motionFlags & vision_link::MotionOdomValid) != 0)
            : st.hasV3;
        samp.yawLeftPosRad = st.hasV5 ? (static_cast<double>(st.yawMrad) * 0.001) : 0.0;
        samp.yawValid = st.hasV5 && ((st.motionFlags & vision_link::MotionYawValid) != 0);
        samp.gyroFresh = st.hasV5 && ((st.motionFlags & vision_link::MotionGyroFresh) != 0);
        samp.gyroLeftPosRadS = samp.gyroFresh ? (static_cast<float>(st.gyroMradS) * 0.001f) : 0.f;
        samp.pwmSat = st.hasV5 && ((st.motionFlags & vision_link::MotionPwmSat) != 0);
        samp.speedMps = st.hasSpeed ? (static_cast<float>(st.speedMmps) * 0.001f) : 0.f;
        samp.hasSpeed = st.hasSpeed;
        samp.hasV5 = st.hasV5;

        // 保证时间轴严格单调递增（防止偏移下沿轻微下移造成旧样本次序反转）。
        if (!samples_.empty() && samp.hostUs <= samples_.back().hostUs) {
            samp.hostUs = samples_.back().hostUs + 1;
        }
        samples_.push_back(samp);

        // 保持 1 秒滚动窗口。
        const std::int64_t cutoff = samp.hostUs - kHistoryWindowUs;
        while (samples_.size() > 2 && samples_.front().hostUs < cutoff) {
            samples_.pop_front();
        }
    }

    // 计算两个图像时间戳 [prevImageUs, imageUs] 间的实测运动增量。
    // prevImageUs / imageUs 为同一香橙派单调微秒时钟。
    RingMotionDelta delta(std::int64_t prevImageUs, std::int64_t imageUs) {
        RingMotionDelta out{};
        if (samples_.empty() || !hasOffset_) {
            out.source = MotionSource::None;
            return out;
        }

        const Sample& latest = samples_.back();
        out.speedMps = latest.speedMps;
        out.gyroFresh = latest.gyroFresh;
        out.gyroRateRadSec = latest.gyroFresh ? latest.gyroLeftPosRadS : 0.f;
        out.pwmSat = latest.pwmSat;

        // 重复或倒退图像时间戳：不得重复累加进度！
        if (imageUs <= prevImageUs || (hasQueried_ && imageUs <= lastQueriedImageUs_)) {
            out.ageMs = static_cast<float>(std::max<std::int64_t>(0, imageUs - latest.hostUs)) * 0.001f;
            out.source = latest.hasV5
                ? (latest.gyroFresh ? MotionSource::V5GyroFused : MotionSource::V5WheelDiff)
                : MotionSource::V4CompatSpeed;
            out.hasYawDelta = latest.yawValid;
            out.valid = (imageUs - latest.hostUs) <= kStaleCutoffUs;
            if (!out.valid) out.source = MotionSource::Stale;
            return out;
        }

        // 先检查过期：超 100 ms 无新样本立即判 Stale，绝不靠截断 dt 续命。
        const std::int64_t ageUs = imageUs - latest.hostUs;
        out.ageMs = static_cast<float>(std::max<std::int64_t>(0, ageUs)) * 0.001f;
        if (ageUs > kStaleCutoffUs) {
            out.source = MotionSource::Stale;
            out.valid = false;
            lastQueriedImageUs_ = imageUs;
            hasQueried_ = true;
            return out;
        }

        // 跨清空/中断后的重锚：不补算缓存起点之前的未知增量。
        const std::int64_t effectivePrevUs = std::max(prevImageUs, hasQueried_ ? lastQueriedImageUs_ : prevImageUs);
        if (effectivePrevUs < samples_.front().hostUs - kMaxExtrapUs) {
            // 起始端点落在当前有效纪元缓存之前：等待下一帧重锚，不跳变推进。
            out.source = MotionSource::None;
            out.valid = false;
            lastQueriedImageUs_ = imageUs;
            hasQueried_ = true;
            return out;
        }

        const double dtSec = static_cast<double>(imageUs - effectivePrevUs) * 1e-6;
        if (!(dtSec > 0.0) || dtSec > 0.35) {
            out.source = MotionSource::Stale;
            out.valid = false;
            lastQueriedImageUs_ = imageUs;
            hasQueried_ = true;
            return out;
        }

        EvalPoint p0{}, p1{};
        if (!evalAt(effectivePrevUs, p0) || !evalAt(imageUs, p1)) {
            out.source = MotionSource::None;
            out.valid = false;
            lastQueriedImageUs_ = imageUs;
            hasQueried_ = true;
            return out;
        }

        const bool anyExtrap = p0.extrapolated || p1.extrapolated;
        double ds = 0.0;
        bool dsOk = false;
        if (p0.odomValid && p1.odomValid) {
            ds = p1.odomM - p0.odomM;
            dsOk = true;
        } else if (latest.hasSpeed) {
            ds = static_cast<double>(latest.speedMps) * dtSec;
            dsOk = true;
        }

        double dYawRight = 0.0;
        bool yawOk = false;
        if (p0.yawValid && p1.yawValid) {
            // F407 累计航向左正，视觉内部右正：dYawRightRad = -(yawNow - yawPrev)。
            dYawRight = -(p1.yawLeftPosRad - p0.yawLeftPosRad);
            yawOk = true;
        }

        // 离群值拦截（防单帧编码器/航向跳变瞬间跳到 OUT）：
        // 最大物理速度 <= 3.5 m/s，最大物理角速度 <= 10.5 rad/s。
        const double maxDs = std::max(0.25, 3.8 * dtSec);
        const double maxDYaw = std::max(0.45, 11.0 * dtSec);
        if (!dsOk || !std::isfinite(ds) || std::abs(ds) > maxDs ||
            (yawOk && (!std::isfinite(dYawRight) || std::abs(dYawRight) > maxDYaw))) {
            out.source = MotionSource::None;
            out.valid = false;
            lastQueriedImageUs_ = imageUs;
            hasQueried_ = true;
            return out;
        }

        out.dsM = static_cast<float>(ds);
        out.dYawRightRad = yawOk ? static_cast<float>(dYawRight) : 0.f;
        out.hasYawDelta = yawOk;
        out.valid = true;
        if (!latest.hasV5) {
            out.source = MotionSource::V4CompatSpeed;
        } else if (anyExtrap) {
            out.source = MotionSource::Extrapolated;
        } else if (p0.gyroFresh && p1.gyroFresh) {
            out.source = MotionSource::V5GyroFused;
        } else {
            out.source = MotionSource::V5WheelDiff;
        }

        lastQueriedImageUs_ = imageUs;
        hasQueried_ = true;
        return out;
    }

    std::size_t size() const { return samples_.size(); }
    bool empty() const { return samples_.empty(); }
    std::int64_t clockOffsetUs() const { return clockOffsetUs_; }
    std::uint8_t epoch() const { return epoch_; }

private:
    struct Sample {
        std::int64_t boardUs = 0;
        std::int64_t hostUs = 0;
        std::int64_t rxUs = 0;
        double odomM = 0.0;
        double yawLeftPosRad = 0.0;
        float speedMps = 0.f;
        float gyroLeftPosRadS = 0.f;
        bool odomValid = false;
        bool yawValid = false;
        bool gyroFresh = false;
        bool pwmSat = false;
        bool hasSpeed = false;
        bool hasV5 = false;
    };

    struct OffsetObs {
        std::int64_t rxUs = 0;
        std::int64_t offsetUs = 0;
    };

    struct EvalPoint {
        double odomM = 0.0;
        double yawLeftPosRad = 0.0;
        bool odomValid = false;
        bool yawValid = false;
        bool gyroFresh = false;
        bool extrapolated = false;
    };

    void clearTimeline() {
        samples_.clear();
        offsetHistory_.clear();
        hasOffset_ = false;
        clockOffsetUs_ = 0;
        hasUptime_ = false;
        lastUptimeMs32_ = 0;
        uptimeWrapHigh_ = 0;
        hasQueried_ = false;
        lastQueriedImageUs_ = -1;
    }

    bool evalAt(std::int64_t targetUs, EvalPoint& out) const {
        if (samples_.empty()) return false;
        const Sample& first = samples_.front();
        const Sample& last = samples_.back();

        if (targetUs < first.hostUs) {
            // 仅容忍极短前缀对齐（<= 40 ms）
            if (first.hostUs - targetUs > kMaxExtrapUs) return false;
            out.odomM = first.odomM;
            out.yawLeftPosRad = first.yawLeftPosRad;
            out.odomValid = first.odomValid;
            out.yawValid = first.yawValid;
            out.gyroFresh = first.gyroFresh;
            out.extrapolated = true;
            return true;
        }
        if (targetUs > last.hostUs) {
            const std::int64_t overUs = targetUs - last.hostUs;
            if (overUs > kStaleCutoffUs) return false;
            // 首轮严格限制外推 <= 40 ms，绝不把超过 40 ms 的盲段继续按线性外推放大。
            const double extrapSec = static_cast<double>(std::min(overUs, kMaxExtrapUs)) * 1e-6;
            double vEst = last.hasSpeed ? static_cast<double>(last.speedMps) : 0.0;
            double wEst = 0.0;
            bool haveW = false;
            if (last.gyroFresh) {
                wEst = static_cast<double>(last.gyroLeftPosRadS);
                haveW = true;
            } else if (samples_.size() >= 2) {
                const Sample& prev = samples_[samples_.size() - 2];
                const double spanS = static_cast<double>(last.hostUs - prev.hostUs) * 1e-6;
                if (spanS > 1e-4 && spanS <= 0.15) {
                    if (!last.hasSpeed && last.odomValid && prev.odomValid) {
                        vEst = (last.odomM - prev.odomM) / spanS;
                    }
                    if (last.yawValid && prev.yawValid) {
                        wEst = (last.yawLeftPosRad - prev.yawLeftPosRad) / spanS;
                        haveW = true;
                    }
                }
            }
            out.odomM = last.odomM + vEst * extrapSec;
            out.yawLeftPosRad = last.yawLeftPosRad + (haveW ? (wEst * extrapSec) : 0.0);
            out.odomValid = last.odomValid;
            out.yawValid = last.yawValid;
            out.gyroFresh = last.gyroFresh;
            out.extrapolated = true;
            return true;
        }

        // 在 [first.hostUs, last.hostUs] 内精确线性插值。
        for (std::size_t i = 1; i < samples_.size(); ++i) {
            if (samples_[i].hostUs >= targetUs) {
                const Sample& a = samples_[i - 1];
                const Sample& b = samples_[i];
                const double span = static_cast<double>(b.hostUs - a.hostUs);
                const double alpha = (span > 0.0)
                    ? std::clamp(static_cast<double>(targetUs - a.hostUs) / span, 0.0, 1.0)
                    : 1.0;
                out.odomM = a.odomM + alpha * (b.odomM - a.odomM);
                out.yawLeftPosRad = a.yawLeftPosRad + alpha * (b.yawLeftPosRad - a.yawLeftPosRad);
                out.odomValid = a.odomValid && b.odomValid;
                out.yawValid = a.yawValid && b.yawValid;
                out.gyroFresh = a.gyroFresh && b.gyroFresh;
                out.extrapolated = false;
                return true;
            }
        }
        out.odomM = last.odomM;
        out.yawLeftPosRad = last.yawLeftPosRad;
        out.odomValid = last.odomValid;
        out.yawValid = last.yawValid;
        out.gyroFresh = last.gyroFresh;
        out.extrapolated = false;
        return true;
    }

    std::deque<Sample> samples_;
    std::deque<OffsetObs> offsetHistory_;
    bool hasSession_ = false;
    std::uint32_t session_ = 0;
    bool hasEpoch_ = false;
    std::uint8_t epoch_ = 0;
    bool hasUptime_ = false;
    std::uint32_t lastUptimeMs32_ = 0;
    std::uint64_t uptimeWrapHigh_ = 0;
    bool hasOffset_ = false;
    std::int64_t clockOffsetUs_ = 0;
    std::int64_t lastQueriedImageUs_ = -1;
    bool hasQueried_ = false;
};

} // namespace ring_motion
