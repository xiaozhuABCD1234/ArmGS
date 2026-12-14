#include "armgs/sim/planner.hpp"
#include "armgs/calibration_io.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <fstream>
#include <iostream>

using namespace armgs;
using namespace armgs::sim;

namespace {
int failures = 0;
void check(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        ++failures;
    }
}
SceneConfig load_scene() {
    std::ifstream in("sim/config/scene.json");
    if (!in) throw std::runtime_error("cannot open sim/config/scene.json");
    auto j = nlohmann::json::parse(in);
    SceneConfig scene;
    auto seed = j.at("seed_rad").get<std::vector<double>>();
    for (int i = 0; i < 6; ++i) scene.seed[i] = seed[i];
    scene.table_z = j.at("table_z_m").get<double>();
    scene.clearance = j.at("clearance_m").get<double>();
    auto radii = j.at("radii_m").get<std::vector<double>>();
    for (int i = 0; i < 5; ++i) scene.radii[i] = radii[i];
    scene.object_radius = j.at("object_radius_m").get<double>();
    return scene;
}
} // namespace

int main() {
    // FK reference from tests/kinematics.cpp (piper_sdk 0.6.2 CalFK), in metres/radians.
    const Joints q{{0.2, 1.1, -1.0, 0.3, 0.55, -0.2}};
    const auto tip = forward(q);
    const Eigen::Vector3d expected_pos(0.2268298932085, 0.06032286629786, 0.364545437941);
    const Eigen::Vector3d expected_rpy(165.79514723 * M_PI / 180.0, 58.24775128 * M_PI / 180.0,
                                       -174.77214512 * M_PI / 180.0);
    check((tip.translation() - expected_pos).norm() < 1e-8, "FK 与 piper_sdk 参考值一致");
    check((rpy_from_matrix(tip.linear()) - expected_rpy).norm() < 1e-4, "FK 姿态与参考值一致");

    // IK round-trip.
    Joints seed = q + Joints::Constant(0.04);
    const auto solved = inverse_pose(tip, seed);
    check((solved - q).norm() < 0.005, "IK 回代到原关节角附近");

    const auto calib = hand_eye::load_calibration("sim/config/handeye.json");
    const SceneConfig scene = load_scene();
    const OrbitParams defaults;
    const Plan plan = plan_orbit(defaults, calib.calibration.camera_to_parent, scene);
    check(plan.valid, std::string("默认轨迹可达: ") + plan.error);
    check(plan.views.size() == 24, "默认计划 24 个视角");
    check(plan.waypoints.size() == 74, "默认计划 74 个航点");
    check(plan.camera_points.size() == plan.waypoints.size(), "轨迹点与航点数量一致");
    int capture_count = 0;
    for (const auto &wp : plan.waypoints) capture_count += wp.capture ? 1 : 0;
    check(capture_count == 24, "航点中拍摄点数量为 24");

    // Every planned camera pose aims at the target and sits at the requested radius.
    double max_aim = 0, max_radius = 0;
    for (const auto &view : plan.views) {
        const auto ee = forward(view.joints);
        const auto camera = ee * calib.calibration.camera_to_parent;
        const Eigen::Vector3d to_target = defaults.center - camera.translation();
        const double radius = to_target.norm();
        max_radius = std::max(max_radius, std::abs(radius - defaults.radius));
        const double alignment = to_target.normalized().dot(camera.linear().col(2));
        max_aim = std::max(max_aim, std::acos(std::clamp(alignment, -1.0, 1.0)));
        check(view.joints.allFinite(), "视角关节角有限");
        check((view.ee_xyz - ee.translation()).norm() < 1e-3, "规划视角 ee_xyz 为末端位置");
        check((view.camera_xyz - camera.translation()).norm() < 1e-3, "规划视角 camera_xyz 与手眼链一致");
    }
    check(max_radius < 1e-4, "相机到目标距离等于规划半径");
    check(max_aim < 1e-3, "相机光轴指向目标中心");

    // 点选「顶面 + 桌面」得到的真实中心约 z=0.074；默认 50/60/70 必须仍可规划，
    // 否则上位机「用于轨迹测试」的自动规划会在第二层触发 IK 分支跳变。
    OrbitParams picked = defaults;
    picked.center = Eigen::Vector3d(0.3178, -0.0005, 0.0741);
    const Plan picked_plan = plan_orbit(picked, calib.calibration.camera_to_parent, scene);
    check(picked_plan.valid, std::string("点选目标中心可达: ") + picked_plan.error);
    check(picked_plan.views.size() == 24, "点选目标计划 24 个视角");
    check(picked_plan.waypoints.size() == 74, "点选目标计划 74 个航点");

    // Deterministic and independent of repeated calls.
    const Plan again = plan_orbit(defaults, calib.calibration.camera_to_parent, scene);
    check(again.valid && again.views.size() == plan.views.size(), "重复规划结果一致");
    check((again.views.front().joints - plan.views.front().joints).norm() < 1e-12, "首视角关节解稳定");

    // Invalid parameters are rejected with a readable reason.
    auto invalid = defaults;
    invalid.count = 1;
    check(!plan_orbit(invalid, calib.calibration.camera_to_parent, scene).valid, "拒绝 count=1");
    invalid = defaults;
    invalid.elevations = {60.0, 50.0};
    check(!plan_orbit(invalid, calib.calibration.camera_to_parent, scene).valid, "拒绝下降的仰角层");
    invalid = defaults;
    invalid.sweep = 0;
    check(!plan_orbit(invalid, calib.calibration.camera_to_parent, scene).valid, "拒绝零扫掠角");

    // A wide orbit around the base-side workspace is not reachable with this wrist
    // mount and joint limits; the plan should fail cleanly instead of moving the arm.
    OrbitParams wide = defaults;
    wide.start = 40.0;
    wide.sweep = 220.0;
    const Plan unreachable = plan_orbit(wide, calib.calibration.camera_to_parent, scene);
    check(!unreachable.valid && !unreachable.error.empty(), "不可达大范围轨迹被拒绝并给出原因");

    // 观察位（home）与两段回零的收拢位（retract）都必须无碰撞。
    const SceneConfig with_object = [&] {
        SceneConfig s = scene;
        s.obstacles.insert(s.obstacles.begin(), Eigen::Vector4d(defaults.center.x(), defaults.center.y(),
                                                                defaults.center.z(), scene.object_radius));
        return s;
    }();
    const std::vector<std::pair<std::string, Joints>> safe_poses = {
        {"home (观察位)", (Joints() << 0.9518, 1.1104, -0.5279, -0.7906, 1.1288, 1.8209).finished()},
        {"retract (收拢位)", (Joints() << 0.2, 1.1, -1.0, 0.3, 0.55, -0.2).finished()},
    };
    for (const auto &[name, pose] : safe_poses) {
        try {
            check_collision(pose, calib.calibration.camera_to_parent, with_object);
        } catch (const std::exception &e) {
            check(false, name + " 位姿碰撞检查: " + e.what());
        }
    }

    if (failures) {
        std::cerr << failures << " checks failed\n";
        return 1;
    }
    std::cout << "planner_test: all checks passed\n";
    return 0;
}
