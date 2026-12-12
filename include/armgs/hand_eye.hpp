#pragma once
#include <Eigen/Geometry>
#include <vector>

namespace armgs::hand_eye {
using Pose = Eigen::Isometry3d;
using Cloud = std::vector<Eigen::Vector3d>;
struct Observation {
    Pose base_from_ee;
    Cloud points; // camera coordinates in metres
};
enum class Mount { wrist, fixed };
struct CalibrationOptions {
    Mount mount = Mount::wrist;
    Pose initial = Pose::Identity();
    int max_iterations = 100;
    double trim = 0.9;
    double max_distance_m = 0.1;
    double tolerance_rad = 1e-6;
    double tolerance_m = 1e-6;
};
struct Calibration {
    Pose camera_to_parent; // parent = end effector (wrist) or base (fixed)
    double rmse_m;
    double condition;
    int iterations;
    std::size_t matches;
    Mount mount = Mount::wrist; // names the parent frame the matrix refers to
    std::size_t views = 0;      // observations that produced the result
};
// Local trimmed point-to-point ICP. Throws on invalid data, degeneracy or nonconvergence.
Calibration calibrate(const std::vector<Observation> &views,
                      const CalibrationOptions &options = {});
} // namespace armgs::hand_eye
