#pragma once

#include "armgs/hand_eye.hpp"
#include <Eigen/Geometry>
#include <array>
#include <string>
#include <vector>

namespace armgs::sim {

using Joints = Eigen::Matrix<double, 6, 1>;

// Orbit parameters use the same conventions as gs_orbit:
// angles in degrees, azimuth from +X toward +Y, elevation above the table.
struct OrbitParams {
    Eigen::Vector3d center{0.32, 0.0, 0.10};
    double radius = 0.16;
    // 腕部 J5 限位（±1.22 rad）对低目标中心很敏感：点选「顶面 + 桌面」得到的
    // 真实中心 z≈0.07 时，45/57/69 会在第二层触发 IK 分支跳变；50/60/70
    // 既覆盖默认中心，也能覆盖这类点选中心。改动后请运行 //sim:planner_test。
    std::vector<double> elevations{50.0, 60.0, 70.0};
    unsigned count = 8;
    double start = 158.0;
    double sweep = 44.0;
    double roll = 0.0;
};

struct SceneConfig {
    double table_z = 0.0;
    double clearance = 0.005;
    // Base, upper arm, forearm, wrist, camera mount capsule radii.
    std::array<double, 5> radii{0.060, 0.045, 0.035, 0.030, 0.045};
    double object_radius = 0.10;
    std::vector<Eigen::Vector4d> obstacles;
    Joints seed{0.2, 1.1, -1.0, 0.3, 0.55, -0.2};
};

struct OrbitView {
    unsigned index = 0;
    double azimuth_deg = 0;
    double elevation_deg = 0;
    Eigen::Vector3d camera_xyz = Eigen::Vector3d::Zero();
    Eigen::Vector3d ee_xyz = Eigen::Vector3d::Zero();
    Joints joints = Joints::Zero();
};

struct Waypoint {
    Joints joints = Joints::Zero();
    bool capture = false;
    unsigned capture_index = 0;
};

struct Plan {
    OrbitParams params;
    std::vector<Waypoint> waypoints;
    std::vector<OrbitView> views;
    std::vector<Eigen::Vector3d> camera_points;
    bool valid = false;
    std::string error;
};

hand_eye::Pose forward(const Joints &q);
Joints inverse_pose(const hand_eye::Pose &target, Joints seed);
void check_collision(const Joints &q, const hand_eye::Pose &wrist, const SceneConfig &scene);

// Camera optical frame (+Z forward, +Y down) at an orbit pose, matching orbit.cpp.
hand_eye::Pose camera_from_orbit(const Eigen::Vector3d &center, double radius,
                                 double azimuth_deg, double elevation_deg, double roll_deg);

// Plans and collision-checks the orbit, mirroring the real gs_orbit planner.
// Returns a plan with valid=false and a reason on failure; never throws for
// reachability or collision problems.
Plan plan_orbit(const OrbitParams &params, const hand_eye::Pose &camera_to_ee,
                const SceneConfig &scene);

bool close_to(const hand_eye::Pose &a, const hand_eye::Pose &b, double metres, double radians);

// RPY (ZYX) in radians from a rotation matrix, as used by the PiPER feedback.
Eigen::Vector3d rpy_from_matrix(const Eigen::Matrix3d &r);
Eigen::Vector4d quat_xyzw_from_matrix(const Eigen::Matrix3d &r);

} // namespace armgs::sim
