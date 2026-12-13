#pragma once
#include "armgs/scan.hpp"

namespace armgs {
struct OrbitPoint {
    Pose target;
    bool capture;
};
std::vector<OrbitPoint> orbit(const hand_eye::Calibration &calibration, Eigen::Vector3d center,
                              double radius, double start, double sweep, double elevation,
                              unsigned count, double roll, std::vector<double> extra = {});
bool close_to(const Pose &actual, const Pose &target);
void check_path(const std::vector<OrbitPoint> &points);

// read() raises MotionDetected while the controller reports motion.
// Other errors propagate immediately. tick() handles pacing and cancellation.
void follow(const std::vector<OrbitPoint> &path, Scan &scan, Camera &camera,
            const std::function<Pose()> &read, const std::function<void(const Pose &)> &move,
            const std::function<void(size_t)> &tick);
} // namespace armgs
