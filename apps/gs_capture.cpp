#include "armgs/camera/g305.hpp"
#include "armgs/scan.hpp"
#include <charconv>
#include <iostream>
#include <thread>

int main(int argc, char **argv) try {
    std::string calibration, output, can = "can0";
    unsigned count = 0;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--help") {
            std::cout
                << "Usage: gs_capture --calibration FILE --output NEW_DIR --count N [--can can0]\n"
                   "Read-only PiPER feedback. Pause at each view until saved. Ctrl-C to stop.\n";
            return 0;
        }
        if (++i >= argc)
            throw std::invalid_argument("missing value for " + arg);
        std::string value = argv[i];
        if (arg == "--calibration")
            calibration = value;
        else if (arg == "--output")
            output = value;
        else if (arg == "--can")
            can = value;
        else if (arg == "--count") {
            auto end = value.data() + value.size();
            auto result = std::from_chars(value.data(), end, count);
            if (result.ec != std::errc{} || result.ptr != end || !count)
                throw std::invalid_argument("expected positive count");
        } else
            throw std::invalid_argument("unknown option: " + arg);
    }
    if (calibration.empty() || output.empty() || !count || can.empty() || can.size() >= 16)
        throw std::invalid_argument("invalid or missing arguments, see --help");
    armgs::Scan scan(output, armgs::hand_eye::load_calibration(calibration).calibration);
    armgs::G305 camera;
    auto read = [&] {
        armgs::Pose p{};
        int status = armgs::armgs_read_pose(can.c_str(), &p);
        if (status)
            throw std::runtime_error("PiPER feedback error " + std::to_string(status));
        return p;
    };
    std::cout << "Waiting for stable views. Hold still until saved." << std::endl;
    while (scan.size() < count) {
        if (scan.poll(camera, read))
            std::cout << "Saved " << scan.size() << "/" << count << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
} catch (const std::exception &e) {
    std::cerr << "gs_capture: " << e.what() << '\n';
    return 1;
}
