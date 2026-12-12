#include "armgs/camera/g305.hpp"
#include "armgs/capture_session.hpp"
#include <iostream>
#include <termios.h>
#include <unistd.h>

namespace {
int key() {
    if (!isatty(STDIN_FILENO))
        return std::cin.get();
    termios saved{};
    if (tcgetattr(STDIN_FILENO, &saved))
        throw std::system_error(errno, std::generic_category(), "tcgetattr");
    auto mode = saved;
    mode.c_lflag &= ~(ICANON | ECHO | ISIG);
    mode.c_cc[VMIN] = 1;
    mode.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &mode))
        throw std::system_error(errno, std::generic_category(), "tcsetattr");
    unsigned char c;
    auto n = read(STDIN_FILENO, &c, 1);
    if (tcsetattr(STDIN_FILENO, TCSANOW, &saved))
        throw std::system_error(errno, std::generic_category(), "restore terminal");
    return n == 1 ? c : EOF;
}
} // namespace
int main(int argc, char **argv) try {
    std::filesystem::path root = "captures/calib";
    std::string can = "can0";
    armgs::hand_eye::CalibrationOptions options;
    bool once = false;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--help") {
            std::cout
                << "Usage: calibrate_capture [--output DIR] [--can can0] "
                   "[--initial x,y,z,rx,ry,rz]\n"
                   "                         [--trim 0.9] [--max-distance 0.1] [--once]\n"
                      << "G305 + PiPER wrist calibration. Initial pose in metres and radians.\n"
                      << "Space: capture   N: new session   D: archive last   C: calibrate\n"
                      << "Q: quit\n";
            return 0;
        }
        if (arg == "--once") {
            once = true;
            continue;
        }
        if (++i >= argc)
            throw std::invalid_argument("missing value for " + arg);
        if (arg == "--output")
            root = argv[i];
        else if (arg == "--can")
            can = argv[i];
        else if (arg == "--initial")
            options.initial = armgs::hand_eye::parse_initial(argv[i]);
        else if (arg == "--trim")
            options.trim = armgs::hand_eye::parse_number(argv[i]);
        else if (arg == "--max-distance")
            options.max_distance_m = armgs::hand_eye::parse_number(argv[i]);
        else
            throw std::invalid_argument("unknown option: " + arg);
    }
    if (root.empty() || can.empty() || can.size() >= 16)
        throw std::invalid_argument("invalid output or CAN interface");
    armgs::CaptureSession session(root);
    armgs::G305 camera;
    auto read_pose = [&] {
        armgs::Pose p{};
        int status = armgs::armgs_read_pose(can.c_str(), &p);
        if (status)
            throw std::runtime_error("PiPER " + can +
                                     (status == 3
                                          ? ": missing or stale feedback"
                                          : ": read failed, code " + std::to_string(status)));
        return p;
    };
    std::cout << "G305 + PiPER (" << can << ") | wrist | " << std::filesystem::absolute(root)
              << '\n';
    for (;;) {
        if (!once) {
            std::cout << session.size() << " views | " << session.sessions()
                      << (session.sessions() == 1 ? " session" : " sessions");
            if (!session.current().empty())
                std::cout << " | " << session.current().filename().string();
            std::cout << "\n[Space] Capture\n[N]     New session\n[D]     Archive last\n"
                         "[C]     Calibrate\n[Q]     Quit"
                      << std::endl;
        }
        int c = once ? ' ' : key();
        if (c == EOF || c == 3 || c == 4 || c == 'q' || c == 'Q')
            return 0;
        try {
            if (c == ' ') {
                std::cout << "Capturing... hold still." << std::endl;
                auto dir = session.capture(camera, read_pose);
                std::cout << "Saved " << dir << '\n';
            } else if (c == 'n' || c == 'N') {
                auto before = session.current();
                auto dir = session.new_session();
                if (dir == before)
                    std::cout << "Already capturing into empty " << dir.filename().string()
                              << ".\n";
                else
                    std::cout << "New session " << dir.filename().string() << ".\n";
                continue;
            } else if (c == 'd' || c == 'D') {
                auto dir = session.undo();
                std::cout << "Archived " << dir << '\n';
            } else if (c == 'c' || c == 'C') {
                std::cout << "Calibrating..." << std::endl;
                auto r = session.solve(options);
                std::cout << "ee_from_camera | RMSE " << r.rmse_m * 1000 << " mm | " << r.matches
                          << " matches | " << r.iterations << " iterations\n"
                          << "Saved " << (root / "handeye.json") << '\n';
                continue;
            } else
                continue;
            if (std::filesystem::exists(root / "handeye.json"))
                std::cout << "Views changed. Recalibrate to update the existing matrix.\n";
            if (once)
                return 0;
        } catch (const std::exception &e) {
            std::cerr << "calibrate_capture: " << e.what() << '\n';
            if (once)
                return 1;
        }
    }
} catch (const std::exception &e) {
    std::cerr << "calibrate_capture: " << e.what() << '\n';
    return 1;
}
