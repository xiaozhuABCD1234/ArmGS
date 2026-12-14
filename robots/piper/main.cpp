#include "robots/piper/piper.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <thread>

// `--pose` 读取一次末端位姿；`--joints` 以 20 Hz 持续输出关节角 JSON 行，
// 供上位机桥接发布 /joint_states。两者都只打开被动反馈，不发送控制帧。
int main(int argc, char** argv) {
    if (argc == 3 && std::string_view(argv[1]) == "--joints") {
        armgs::Feedback* feedback = armgs::armgs_feedback_open(argv[2]);
        if (!feedback) {
            std::cerr << "PiPER: connection failed\n";
            return 2;
        }
        constexpr int max_misses = 100; // 20 ms 轮询，约 2 秒无有效反馈才退出
        int misses = 0;
        auto next = std::chrono::steady_clock::now();
        while (std::cout) {
            armgs::JointFeedback joints{};
            if (armgs::armgs_feedback_joints(feedback, &joints) == 0) {
                misses = 0;
                std::cout << "{\"joints\":[" << std::fixed << std::setprecision(9)
                          << joints.values[0] << ',' << joints.values[1] << ',' << joints.values[2]
                          << ',' << joints.values[3] << ',' << joints.values[4] << ','
                          << joints.values[5] << "],\"can_us\":" << joints.can_us
                          << ",\"host_us\":" << joints.host_us << "}\n"
                          << std::flush;
            } else if (++misses >= max_misses) {
                armgs::armgs_feedback_close(feedback);
                std::cerr << "PiPER: joint feedback unavailable\n";
                return 3;
            }
            next += std::chrono::milliseconds(50);
            const auto now = std::chrono::steady_clock::now();
            if (next < now) next = now;
            std::this_thread::sleep_until(next);
        }
        armgs::armgs_feedback_close(feedback);
        return 0;
    }
    if (argc != 3 || std::string_view(argv[1]) != "--pose") {
        std::cout << "Usage: piper --pose CAN_INTERFACE | piper --joints CAN_INTERFACE\n";
        return argc == 2 && std::string_view(argv[1]) == "--help" ? 0 : 1;
    }
    armgs::Pose pose{};
    int status = armgs::armgs_read_pose(argv[2], &pose);
    if (status) {
        std::cerr << "PiPER: " << (status == 1 ? "invalid interface" :
            status == 2 ? "connection failed" : status == 3 ? "missing or stale pose" :
            "driver error") << '\n';
        return status;
    }
    std::cout << "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n" << std::setprecision(16);
    for (double value : pose.values) std::cout << value << ',';
    std::cout << pose.can_us << ',' << pose.host_us << '\n';
}
