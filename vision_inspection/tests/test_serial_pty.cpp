// 用 Linux 伪终端模拟 F407，真实收发字节验证握手与帧格式。
// 这不是实车/实板测试：只证明本进程的串口读写与组帧逻辑正确。
#include "vision_serial.hpp"
#include <pty.h>
#include <chrono>
#include <poll.h>
#include <thread>
#include <unistd.h>
#include <iostream>
#include <stdexcept>
#include <vector>

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 组一帧 F407 -> Pi 的 STATUS（36 字节，8 字节帧头）。
std::vector<std::uint8_t> statusFrame(std::uint16_t seq, vision_link::F407State state,
                                      std::uint8_t flags, vision_link::Reject reject,
                                      std::uint32_t bound, std::uint16_t age, std::uint32_t uptime) {
    std::vector<std::uint8_t> f{vision_link::kStatusSync0, vision_link::kStatusSync1,
                                vision_link::kVersion, vision_link::kTypeStatus};
    vision_link::appendU16(f, static_cast<std::uint16_t>(vision_link::kStatusPayloadSize));
    vision_link::appendU16(f, seq);
    f.push_back(static_cast<std::uint8_t>(state));
    f.push_back(0);
    f.push_back(flags);
    f.push_back(static_cast<std::uint8_t>(reject));
    vision_link::appendU32(f, bound);
    vision_link::appendU32(f, 1);
    vision_link::appendU32(f, 0);
    vision_link::appendU32(f, 0);
    vision_link::appendU16(f, age);
    vision_link::appendU32(f, uptime);
    vision_link::appendU16(f, vision_link::crc16(f.data() + 2, f.size() - 2));
    return f;
}

// 把一段字节写到伪终端的 F407 一侧；写失败直接让用例失败。
void writeFromF407(int fd, const std::vector<std::uint8_t>& bytes) {
    const auto n = ::write(fd, bytes.data(), bytes.size());
    if (n != static_cast<ssize_t>(bytes.size())) throw std::runtime_error("pty write failed");
}

// 收下 master 端当前可读的全部字节；超时返回已收到的部分。
std::vector<std::uint8_t> drain(int fd, int timeoutMs) {
    std::vector<std::uint8_t> out;
    std::array<std::uint8_t, 256> buffer{};
    pollfd p{fd, POLLIN, 0};
    const int ready = ::poll(&p, 1, timeoutMs);
    if (ready <= 0) return out;
    const auto n = ::read(fd, buffer.data(), buffer.size());
    if (n <= 0) return out;
    out.insert(out.end(), buffer.begin(), buffer.begin() + n);
    return out;
}

// 主循环是"每帧轮询一次非阻塞读"，所以测试也必须按这个方式反复调用，
// 不能假设一次 readStatus 就能把内核缓冲里的整帧取完。
template <class OnStatus>
bool pump(vision_link::SerialSender& sender, OnStatus onStatus, int maxIterations = 400) {
    bool got = false;
    for (int i = 0; i < maxIterations && !got; ++i) {
        sender.readStatus([&](const vision_link::F407Status& status) {
            if (got) return;
            got = true;
            onStatus(status);
        });
        if (!got) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return got;
}

int main() {
    try {
        using namespace vision_link;
        int master = -1, slave = -1;
        char name[256] = {0};
        if (::openpty(&master, &slave, name, nullptr, nullptr) != 0)
            throw std::runtime_error("openpty failed");
        ::close(slave);

        Handshake link(0x11112222u);
        SerialSender sender(name, link.session());

        // 0) 未绑定会话时，业务帧（TYPE=1/TYPE=2）一律不得写出串口。
        check(!maySendBusiness(link), "unbound session must not publish business frames");
        if (maySendBusiness(link)) {  // 若门控失效，这里会把帧写出去
            sender.sendTrack(5, TrackObservation{});
            sender.sendTile(5, 0, {1, 2, 3, 4, 5, 6, 0, 0, 0});
        }
        check(drain(master, 100).empty(), "no TYPE=1/TYPE=2 bytes reach the wire before binding");

        // 1) F407 停着、允许 HELLO、未绑定 -> 状态机要求重绑。
        writeFromF407(master, statusFrame(1, F407State::Stop, AllowHello | SessionValid, Reject::None,
                                          0, kNoObservation, 100));
        check(pump(sender, [&](const F407Status& s) {
                  link.observe(s, 100, [](std::uint32_t, std::uint32_t) { return 0x33334444u; });
              }), "a STATUS frame is received and parsed");
        check(link.session() == 0x33334444u, "STATUS drives the replacement session");
        check(link.helloDue(100), "HELLO is due after an unbound STOP status");

        // 2) 发 HELLO，并在对端核对线上字节。
        sender.setSession(link.session());
        sender.sendHello();
        link.helloAttempted(100);
        const auto hello = drain(master, 200);
        check(hello == encodeHello(0x33334444u), "HELLO on the wire matches the encoder byte for byte");

        // 3) F407 绑定该会话 -> 允许发 TYPE=1。
        writeFromF407(master, statusFrame(2, F407State::Stop, AllowHello | SessionValid, Reject::None,
                                          0x33334444u, 30, 200));
        check(pump(sender, [&](const F407Status& s) {
                  link.observe(s, 200, [](std::uint32_t, std::uint32_t) { return 0x55556666u; });
              }), "a bound STATUS frame is received");
        check(link.canTrack(), "matching bound_session enables TYPE=1");
        check(maySendBusiness(link), "maySendBusiness turns true only after binding");
        check(!link.helloDue(200), "HELLO stops once bound");

        // 4) TYPE=1 必须带当前会话且序号从 1 开始。
        TrackObservation o;
        o.validMask = CurvatureValid;
        o.confidence = 1000;
        o.curvatureMilli = -1234;
        sender.sendTrack(7, o);
        const auto track = drain(master, 200);
        check(track.size() == kTrackFrameSize && track[3] == kTypeTrack,
              "TYPE=1 is emitted with the frozen 32-byte layout");
        check(readU32(track.data() + 8) == 0x33334444u, "TYPE=1 carries the bound session");
        check(readU16(track.data() + 6) == 1, "business sequence starts at 1 after a rebind");

        // 5) 17 字节相机状态。
        sender.sendCameraStatus(true);
        const auto camera = drain(master, 200);
        check(camera.size() == kCameraFrameSize && camera[3] == kTypeCameraStatus && camera[14] == 1,
              "CAMERA_STATUS is 17 bytes and reports streaming=1");

        // 6) 垃圾字节不能破坏同步：先塞噪声，再塞一帧合法 STATUS。
        writeFromF407(master, {0x00, 0x5a, 0x11, 0xa5, 0x5a});
        writeFromF407(master, statusFrame(3, F407State::Run, Autonomous, Reject::None, 0,
                                          kNoObservation, 300));
        F407Status seen;
        check(pump(sender, [&](const F407Status& s) {
                  seen = s;
                  link.observe(s, 300, [](std::uint32_t, std::uint32_t) { return 0x77778888u; });
              }), "a valid STATUS is found after a garbage prefix");
        check(seen.uptimeMs == 300, "resync after garbage finds the following valid STATUS");
        check(!link.canTrack(), "RUN status with no binding suspends TYPE=1");
        check(!link.helloDue(300), "RUN never triggers HELLO even after a garbage prefix");

        // 7) STATUS v2/v3/v4/v5 分帧、粘包、分片及逐帧回调（每次 readStatus 回调记录每条样本）。
        auto makeStatusVersion = [](std::uint8_t ver, std::uint16_t seq, std::uint32_t uptime,
                                    std::int32_t yawMrad, std::int16_t gyroMradS,
                                    std::uint8_t mflags, std::uint8_t epoch) {
            std::size_t plen = vision_link::kStatusPayloadSize;
            if (ver == 2) plen = vision_link::kStatusV2PayloadSize;
            else if (ver == 3) plen = vision_link::kStatusV3PayloadSize;
            else if (ver == 4) plen = vision_link::kStatusV4PayloadSize;
            else if (ver == 5) plen = vision_link::kStatusV5PayloadSize;
            std::vector<std::uint8_t> f{vision_link::kStatusSync0, vision_link::kStatusSync1,
                                        ver, vision_link::kTypeStatus};
            vision_link::appendU16(f, static_cast<std::uint16_t>(plen));
            vision_link::appendU16(f, seq);
            f.push_back(static_cast<std::uint8_t>(vision_link::F407State::Run));
            f.push_back(0);
            f.push_back(static_cast<std::uint8_t>(vision_link::SessionValid | vision_link::Autonomous));
            f.push_back(0);
            vision_link::appendU32(f, 0x33334444u);
            vision_link::appendU32(f, 10);
            vision_link::appendU32(f, 0);
            vision_link::appendU32(f, 0);
            vision_link::appendU16(f, 20);
            vision_link::appendU32(f, uptime);
            if (ver >= 2) vision_link::appendI16(f, 1100);
            if (ver >= 3) {
                f.push_back(1);
                f.push_back(0);
                vision_link::appendU32(f, static_cast<std::uint32_t>(1000 + static_cast<std::int32_t>(uptime)));
            }
            if (ver >= 4) {
                f.push_back(130); f.push_back(95); f.push_back(120); f.push_back(90); f.push_back(100); f.push_back(2);
            }
            if (ver >= 5) {
                vision_link::appendU32(f, static_cast<std::uint32_t>(yawMrad));
                vision_link::appendI16(f, gyroMradS);
                f.push_back(mflags);
                f.push_back(epoch);
                vision_link::appendI16(f, 950);
                vision_link::appendI16(f, 1150);
            }
            vision_link::appendU16(f, vision_link::crc16(f.data() + 2, f.size() - 2));
            return f;
        };

        // 7a) 连续粘包发送 v1/v2/v3/v4/v5 五帧，验证一次读循环按序触发 5 次回调。
        std::vector<std::uint8_t> coalesced;
        for (std::uint8_t ver = 1; ver <= 5; ++ver) {
            auto fr = makeStatusVersion(ver, static_cast<std::uint16_t>(10 + ver), 400u + ver * 20u,
                                        -1200 * ver, static_cast<std::int16_t>(300 * ver),
                                        static_cast<std::uint8_t>(MotionYawValid | MotionGyroFresh | MotionOdomValid), 2);
            coalesced.insert(coalesced.end(), fr.begin(), fr.end());
        }
        writeFromF407(master, coalesced);
        std::vector<F407Status> batch;
        for (int i = 0; i < 400 && batch.size() < 5; ++i) {
            sender.readStatus([&](const F407Status& st) { batch.push_back(st); });
            if (batch.size() < 5) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        check(batch.size() == 5 && !batch[0].hasSpeed && batch[1].hasSpeed && !batch[1].hasV3 &&
              batch[2].hasV3 && !batch[2].hasV4 && batch[3].hasV4 && !batch[3].hasV5 &&
              batch[4].hasV5 && batch[4].yawMrad == -6000 && batch[4].gyroMradS == 1500 && batch[4].motionEpoch == 2,
              "coalesced v1..v5 STATUS frames each trigger callback in exact order");

        // 7b) 分片写入一帧 62 B STATUS v5（含 seq 回绕 0xFFFF -> 0），验证残帧重组无丢包。
        const auto frag1 = makeStatusVersion(5, 0xFFFF, 600, -3210, 450,
                                             static_cast<std::uint8_t>(MotionYawValid | MotionOdomValid), 2);
        const auto frag2 = makeStatusVersion(5, 0x0000, 620, -3350, 460,
                                             static_cast<std::uint8_t>(MotionYawValid | MotionGyroFresh | MotionOdomValid), 3);
        writeFromF407(master, {frag1.begin(), frag1.begin() + 17});
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        sender.readStatus([&](const F407Status& st) { batch.push_back(st); });
        check(batch.size() == 5, "partial v5 fragment does not fire callback prematurely");
        writeFromF407(master, {frag1.begin() + 17, frag1.begin() + 45});
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        writeFromF407(master, {frag1.begin() + 45, frag1.end()});
        writeFromF407(master, frag2);
        for (int i = 0; i < 400 && batch.size() < 7; ++i) {
            sender.readStatus([&](const F407Status& st) { batch.push_back(st); });
            if (batch.size() < 7) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        check(batch.size() == 7 && batch[5].seq == 0xFFFF && batch[5].yawMrad == -3210 &&
              batch[6].seq == 0 && batch[6].yawMrad == -3350 && batch[6].motionEpoch == 3,
              "fragmented v5 frame and seq 0xFFFF->0 wrap reassemble cleanly");

        // 模拟对端停读：写满后必须快速返回，解除拥塞后下一包应完整可读。
        bool blocked = false;
        for (int n = 0; n < 8192 && !blocked; ++n) {
            const auto before = std::chrono::steady_clock::now();
            try { sender.sendTrack(7, o); }
            catch (const std::runtime_error& e) {
                blocked = std::string(e.what()).find("would block") != std::string::npos;
                if (!blocked) throw;
                const auto elapsed = std::chrono::steady_clock::now() - before;
                check(elapsed < std::chrono::milliseconds(20), "backpressure releases within a frame");
            }
        }
        check(blocked, "paused reader saturates PTY");
        while (!drain(master, 10).empty()) {}
        sender.sendTrack(7, o);
        const auto resumed = drain(master, 200);
        check(resumed.size() == kTrackFrameSize && resumed[3] == kTypeTrack,
              "track transmission resumes after backpressure");
        ::close(master);
        std::cout << "All pseudo-terminal serial tests passed. Real F407 and wiring remain untested.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
