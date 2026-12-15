#pragma once
#include <cmath>
#include <cstdint>

namespace vision_link {

// 发送门禁的结果。ageMs 只在 send=true 时可用，过期值不会被压成 200ms。
struct Freshness {
    bool send = false;
    std::uint16_t ageMs = 0;
};

// 传入 imageAgeMs：capture.read 返回到发送前的本地耗时 + 标定的相机曝光→到达延迟
// （--camera-delay-ms；未标定时为 0）。仍无法测量驱动在读取前积压的队列延迟。
// 上限采用接收协议的 200ms；低速控制所需的更严格期限仍须单独验证。
inline Freshness checkFreshness(double elapsedMs) {
    if (!std::isfinite(elapsedMs) || elapsedMs < 0 || elapsedMs > 200.0) return {};
    return {true, static_cast<std::uint16_t>(std::ceil(elapsedMs))};
}

} // namespace vision_link
