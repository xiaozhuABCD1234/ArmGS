#pragma once
#include "armgs/orbit.hpp"
#include <array>
#include <vector>

namespace armgs {
using Joints = Eigen::Matrix<double, 6, 1>;
struct Sphere {
    Eigen::Vector3d center;
    double radius;
};
struct Scene {
    double table, clearance;
    // Base, upper arm, forearm, wrist, camera mount.
    std::array<double, 5> radii;
    std::vector<Sphere> obstacles;
};
hand_eye::Pose forward(const Joints &q);
Joints inverse_pose(const hand_eye::Pose &target, Joints seed);
void check_collision(const Joints &q, const hand_eye::Pose &wrist, const Scene &scene);
std::vector<Joints> validate_motion(const std::vector<OrbitPoint> &path,
                                    const hand_eye::Pose &wrist, const Scene &scene, Joints seed);
} // namespace armgs
