#include "armgs/camera/g305.hpp"
#include "armgs/capture_session.hpp"
#include <chrono>
#include <iostream>
#include <nlohmann/json.hpp>
#include <memory>
#include <optional>
#include <thread>

int main(int argc, char **argv) try {
    if (argc != 3 || std::string_view(argv[1]) != "--can") {
        std::cerr << "Usage: gs_telemetry --can can0   Stream stationary RGB-D samples as CBOR to "
                     "the ArmGS bridge\n";
        return argc == 2 && std::string_view(argv[1]) == "--help" ? 0 : 2;
    }
    // Keep one passive SocketCAN driver for the entire stream.
    std::unique_ptr<armgs::Feedback, decltype(&armgs::armgs_feedback_close)> feedback(
        armgs::armgs_feedback_open(argv[2]), armgs::armgs_feedback_close);
    if (!feedback)
        throw std::runtime_error("cannot open PiPER feedback");
    int misses = 0;
    constexpr int max_misses = 50;
    constexpr int retries = 2;
    auto read = [&]() -> std::optional<armgs::Pose> {
        for (int attempt = 0; attempt <= retries; ++attempt) {
            armgs::Pose p{};
            if (armgs::armgs_feedback_pose(feedback.get(), &p) == 0) {
                misses = 0;
                return p;
            }
            if (attempt < retries)
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (++misses >= max_misses)
            throw std::runtime_error("PiPER feedback unavailable");
        return std::nullopt;
    };
    using nlohmann::json;
    armgs::G305 camera;
    camera.start();
    camera.capture();
    while (std::cout) {
        const auto before = read();
        if (!before)
            continue;
        // 丢弃读取位姿前已经在队列里的帧，再取一帧确认拍摄发生在 before 之后。
        camera.capture();
        auto frame = camera.capture();
        const auto after = read();
        if (!after || after->host_us <= before->host_us)
            continue;
        try {
            armgs::check_motion(*before, *after);
        } catch (const armgs::MotionDetected &) {
            continue;
        }
        const auto &v = after->values;
        json sample = {{"camera",
                        {{"width", frame.width},
                         {"height", frame.height},
                         {"fx", frame.fx},
                         {"fy", frame.fy},
                         {"cx", frame.cx},
                         {"cy", frame.cy},
                         {"color_us", frame.color_us},
                         {"depth_us", frame.depth_us},
                         {"mm_per_unit", frame.mm_per_unit}}},
                       {"pose",
                        {{"x_m", v[0]},
                         {"y_m", v[1]},
                         {"z_m", v[2]},
                         {"rx_rad", v[3]},
                         {"ry_rad", v[4]},
                         {"rz_rad", v[5]},
                         {"host_us", after->host_us}}},
                       {"rgb", json::binary(std::move(frame.rgb))},
                       {"depth", json::binary(std::move(frame.depth_le))}};
        const auto bytes = json::to_cbor(sample);
        std::cout.write(reinterpret_cast<const char *>(bytes.data()), bytes.size()).flush();
    }
} catch (const std::exception &e) {
    std::cerr << "gs_telemetry: " << e.what() << '\n';
    return 1;
}
