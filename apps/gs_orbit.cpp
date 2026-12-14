#include "armgs/camera/g305.hpp"
#include "armgs/kinematics.hpp"
#include <algorithm>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <numbers>
#include <thread>

namespace {
using namespace armgs;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t cancelled = 0;
void cancel(int) { cancelled = 1; }
volatile std::sig_atomic_t paused = 0;
void pause(int) { paused = 1; }
void resume(int) { paused = 0; }

// Mirrors the URDF joint limits used by src/kinematics.cpp. Real feedback at
// the folded/stowed pose can sit a few hundredths of a radian outside a limit
// (for example J2=-0.042 and J3=0.040 while both limits are 0), so collision
// checking clamps the measured start pose within a small tolerance instead of
// rejecting the entire start state. Targets are still checked strictly.
const Joints joint_lower{-2.618, 0, -2.967, -1.745, -1.22, -2.0944};
const Joints joint_upper{2.168, 3.14, 0, 1.745, 1.22, 2.0944};
constexpr double joint_limit_excess = 0.10;

Joints checked_start(const Joints &q) {
    if (!q.allFinite())
        throw std::runtime_error("current joint feedback is not finite");
    Joints clamped = q;
    for (int i = 0; i < 6; ++i) {
        if (q[i] < joint_lower[i] - joint_limit_excess ||
            q[i] > joint_upper[i] + joint_limit_excess)
            throw std::runtime_error("current joints outside URDF limits");
        clamped[i] = std::clamp(q[i], joint_lower[i], joint_upper[i]);
    }
    return clamped;
}

// Shift every rpy angle by whole turns so it is numerically closest to the
// measured pose. Same rotation, but the driver guard and the controller see a
// continuous track instead of a jump at the +-pi branch cut.
Pose continuous(const Pose &target, const Pose &measured) {
    Pose command = target;
    for (int j = 3; j < 6; ++j)
        command.values[j] += 2 * std::numbers::pi *
                             std::round((measured.values[j] - command.values[j]) /
                                        (2 * std::numbers::pi));
    return command;
}

Pose to_pose(const hand_eye::Pose &pose) {
    Pose target{};
    Eigen::Map<Eigen::Vector3d>(target.values) = pose.translation();
    const Eigen::Matrix3d r = pose.linear();
    target.values[3] = std::atan2(r(2, 1), r(2, 2));
    target.values[4] = std::atan2(-r(2, 0), std::hypot(r(2, 1), r(2, 2)));
    target.values[5] = std::atan2(r(1, 0), r(0, 0));
    return target;
}

// Straight-line approach from the current pose to the first orbit point in
// steps small enough for the driver guard (< 2 cm and 0.12 rad per MoveL).
// No IK is needed: every command is a Cartesian target the controller resolves.
void approach(Motion *driver, const Pose &goal) {
    Pose start{};
    if (armgs_motion_state(driver, &start) < 0)
        throw std::runtime_error("require enabled, idle CAN MoveL before approach");
    const hand_eye::Pose a = base_from_ee(start), b = base_from_ee(goal);
    const double distance = (b.translation() - a.translation()).norm();
    const double angle = Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle();
    // Per step well inside the driver guard: 1.5 cm and 0.06 rad of rotation.
    const int steps =
        std::max(1, int(std::ceil(std::max(distance / 0.015, angle / 0.06))));
    std::cout << "Approach " << distance << " m, " << angle << " rad, " << steps << " steps"
              << std::endl;
    const Eigen::Quaterniond from(a.linear()), to(b.linear());
    for (int k = 1; k <= steps; ++k) {
        if (cancelled)
            throw std::runtime_error("interrupted during approach");
        const double t = double(k) / steps;
        hand_eye::Pose pose = hand_eye::Pose::Identity();
        pose.translation() = (1 - t) * a.translation() + t * b.translation();
        pose.linear() = from.slerp(t, to).toRotationMatrix();
        Pose measured{};
        if (armgs_motion_state(driver, &measured) < 0)
            throw std::runtime_error("lost valid CAN MoveL state during approach");
        const Pose target = continuous(to_pose(pose), measured);
        if (armgs_move_linear(driver, &target))
            throw std::runtime_error("approach MoveL rejected or transmission failed");
        auto deadline = Clock::now() + 20s;
        while (true) {
            std::this_thread::sleep_for(40ms);
            Pose now{};
            int state = armgs_motion_state(driver, &now);
            if (state < 0)
                throw std::runtime_error("invalid PiPER state or stale feedback during approach");
            // motion_status=1 means "not arrived" and can stay set after the
            // arm stops inside the servo deadband; trust the measured pose.
            if (state >= 0 && close_to(now, target))
                break;
            if (cancelled || Clock::now() > deadline)
                throw std::runtime_error("approach stalled, no further commands");
        }
        std::cout << "Approach step " << k << "/" << steps << std::endl;
    }
}


void wait_arrival(Motion *driver, const Pose &target, std::chrono::seconds limit) {
    auto deadline = Clock::now() + limit;
    while (true) {
        std::this_thread::sleep_for(50ms);
        Pose now{};
        int state = armgs_motion_state(driver, &now);
        if (state < 0)
            throw std::runtime_error("invalid PiPER state or stale feedback");
        if (state >= 0 && close_to(now, target))
            return;
        if (cancelled || Clock::now() > deadline)
            throw std::runtime_error("target not reached, no further commands");
    }
}

// PiPER reports motion_status (flags[7]) as 0 = arrived / 1 = not arrived.
// Once a target lands inside the servo deadband the flag can remain 1 even
// though the arm has stopped. Treat the arm as settled when the flag is 0 or
// the measured joints stay constant for a short window; caller must still
// verify the pose against the target.
bool wait_stationary(Motion *driver, int &status_out, std::chrono::milliseconds limit) {
    Pose pose{};
    Joints a{}, b{};
    auto deadline = Clock::now() + limit;
    status_out = armgs_motion_state(driver, &pose);
    if (status_out < 0 || armgs_motion_joints(driver, a.data()) != 0)
        return false;
    if (status_out == 0)
        return true;
    while (Clock::now() < deadline) {
        std::this_thread::sleep_for(120ms);
        status_out = armgs_motion_state(driver, &pose);
        if (status_out < 0 || armgs_motion_joints(driver, b.data()) != 0)
            return false;
        if ((b - a).cwiseAbs().maxCoeff() < 0.002)
            return true;
        a = b;
    }
    return false;
}

// Move to a joint target through the controller's joint interpolation. The
// Cartesian approach cannot start here: this folded pose sits on a joint limit,
// so every small Cartesian step needs a joint outside its range.
void joint_approach(Motion *driver, const Joints &goal,
                    const std::function<void(const Joints &)> &safety = {}) {
    Joints start{};
    if (armgs_motion_joints(driver, start.data()) != 0)
        throw std::runtime_error("missing joint feedback before joint approach");
    const double delta = (goal - start).cwiseAbs().maxCoeff();
    const int steps = std::max(1, int(std::ceil(delta / 0.15)));
    std::cout << "Joint approach " << delta << " rad, " << steps << " steps" << std::endl;
    for (int k = 1; k <= steps; ++k) {
        if (cancelled)
            throw std::runtime_error("interrupted during joint approach");
        const Joints target = start + (goal - start) * (double(k) / steps);
        std::cout << "Joint step " << k << "/" << steps << " -> " << target.transpose()
                  << std::endl;
        if (armgs_move_joint(driver, target.data()) != 0)
            throw std::runtime_error("joint command rejected");
        auto deadline = Clock::now() + 20s;
        while (true) {
            std::this_thread::sleep_for(50ms);
            int flags[9]{};
            Joints now{};
            if (armgs_motion_flags(driver, flags) != 0 ||
                armgs_motion_joints(driver, now.data()) != 0)
                throw std::runtime_error("missing feedback during joint approach");
            if (flags[3] != 0)
                throw std::runtime_error("PiPER reported robot_status " +
                                         std::to_string(flags[3]));
            if (safety)
                safety(now);
            // Accept a measured pose within our step tolerance: motion_status
            // (1 = not arrived) may stay set after stopping in the deadband
            // (e.g. a 0.004 rad target that settles at 0.000).
            if ((now - target).cwiseAbs().maxCoeff() < 0.03)
                break;
            if (cancelled || Clock::now() > deadline)
                throw std::runtime_error("joint approach stalled");
        }
    }
}

enum class Collision { none, self, table, obstacle };

// check_collision reports capsule hits as runtime_error strings; argument and
// scene errors stay invalid_argument and propagate unchanged.
Collision collision_kind(const Joints &q, const hand_eye::Pose &wrist, const Scene &scene,
                         std::string &message) {
    try {
        check_collision(q, wrist, scene);
        return Collision::none;
    } catch (const std::invalid_argument &) {
        throw;
    } catch (const std::runtime_error &e) {
        message = e.what();
        if (message.rfind("self collision:", 0) == 0)
            return Collision::self;
        if (message.rfind("table collision:", 0) == 0)
            return Collision::table;
        if (message.rfind("obstacle collision:", 0) == 0)
            return Collision::obstacle;
        throw;
    }
}

struct JointPath {
    bool safe = false;
    bool tolerated_self = false;
    std::string reason;
};

// Joint interpolation sampled at <= 0.01 rad per step. Table and obstacle hits
// always reject; self collisions are tolerated only when the start pose already
// reports one under the conservative capsule model (for example the folded pose
// while unfolding), because the model over-approximates near the stowed joints.
JointPath check_joint_path(const Joints &start, const Joints &goal, const hand_eye::Pose &wrist,
                           const Scene &scene) {
    JointPath result;
    std::string message;
    const Collision first = collision_kind(start, wrist, scene, message);
    if (first == Collision::table || first == Collision::obstacle) {
        result.reason = message;
        return result;
    }
    const bool tolerate_self = first == Collision::self;
    const double delta = (goal - start).cwiseAbs().maxCoeff();
    const int steps = std::max(1, int(std::ceil(delta / 0.01)));
    for (int k = 1; k <= steps; ++k) {
        const Joints q = start + (goal - start) * (double(k) / steps);
        const Collision c = collision_kind(q, wrist, scene, message);
        if (c == Collision::none || (c == Collision::self && tolerate_self))
            continue;
        result.reason = message;
        return result;
    }
    result.safe = true;
    result.tolerated_self = tolerate_self;
    return result;
}

struct CartesianPath {
    bool safe = false;
    std::string reason;
};

// Straight-line approach geometry identical to approach(): at most 1.5 cm and
// 0.06 rad per step, with inverse_pose from the previous joint solution and a
// capsule check at every sample. Any collision rejects the Cartesian fallback.
CartesianPath check_cartesian_path(const Pose &start_pose, const Joints &start_joints,
                                   const Pose &goal_pose, const hand_eye::Pose &wrist,
                                   const Scene &scene) {
    CartesianPath result;
    std::string message;
    const hand_eye::Pose a = base_from_ee(start_pose), b = base_from_ee(goal_pose);
    const double distance = (b.translation() - a.translation()).norm();
    const double angle = Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle();
    const int steps = std::max(1, int(std::ceil(std::max(distance / 0.015, angle / 0.06))));
    try {
        if (collision_kind(start_joints, wrist, scene, message) != Collision::none) {
            result.reason = message;
            return result;
        }
        const Eigen::Quaterniond from(a.linear()), to(b.linear());
        Joints seed = start_joints;
        for (int k = 1; k <= steps; ++k) {
            const double t = double(k) / steps;
            hand_eye::Pose pose = hand_eye::Pose::Identity();
            pose.translation() = (1 - t) * a.translation() + t * b.translation();
            pose.linear() = from.slerp(t, to).toRotationMatrix();
            const Joints q = inverse_pose(pose, seed);
            if (collision_kind(q, wrist, scene, message) != Collision::none) {
                result.reason = message;
                return result;
            }
            seed = q;
        }
    } catch (const std::exception &e) {
        result.reason = e.what();
        return result;
    }
    result.safe = true;
    return result;
}

// Switch to MoveJ, drive to the first planned waypoint, then restore MoveL and
// make a small Cartesian correction if the controller stopped near the target.
void joint_start_to_first(Motion *driver, const std::vector<OrbitPoint> &path,
                          const std::vector<Joints> &planned,
                          const std::function<void(const Joints &)> &safety = {}) {
    if (armgs_set_move_mode(driver, 1))
        throw std::runtime_error("cannot switch to MoveJ");
    std::this_thread::sleep_for(300ms);
    joint_approach(driver, planned.front(), safety);
    if (armgs_set_move_mode(driver, 2))
        throw std::runtime_error("cannot switch back to MoveL");
    std::this_thread::sleep_for(300ms);
    Pose current{};
    if (armgs_motion_state(driver, &current) < 0)
        throw std::runtime_error("missing valid MoveL feedback after the joint approach");
    if (!close_to(current, path.front().target)) {
        const Pose command = continuous(path.front().target, current);
        if (armgs_move_linear(driver, &command))
            throw std::runtime_error("start correction MoveL rejected");
        wait_arrival(driver, command, 20s);
    }
}

void execute(const std::vector<OrbitPoint> &path, const hand_eye::Calibration &calibration,
             const std::string &can, const std::string &output, const Scene &scene,
             const std::vector<Joints> &planned, bool approach_start, bool switch_mode,
             int speed_percent, bool joint_start, bool auto_start) {
    check_path(path);
    cancelled = 0;
    paused = 0;
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
    std::signal(SIGUSR1, pause);
    std::signal(SIGUSR2, resume);
    std::unique_ptr<Motion, decltype(&armgs_motion_close)> driver(armgs_motion_open(can.c_str()),
                                                                  armgs_motion_close);
    if (!driver)
        throw std::runtime_error("cannot open PiPER");
    Pose actual{};
    if (switch_mode) {
        if (armgs_set_mode(driver.get(), speed_percent))
            throw std::runtime_error("cannot switch to CAN control in MoveL mode");
        std::this_thread::sleep_for(300ms);
    }
    auto deadline = Clock::now() + (switch_mode ? 8s : 2s);
    int status;
    do {
        std::this_thread::sleep_for(20ms);
        status = armgs_motion_state(driver.get(), &actual);
    } while (status < 0 && !cancelled && Clock::now() < deadline);
    if (status < 0)
        throw std::runtime_error(
            "require enabled CAN MoveL with fresh feedback at the first pose");
    if (!close_to(actual, path.front().target)) {
        if (auto_start) {
            if (status != 0) {
                int settled = -1;
                if (!wait_stationary(driver.get(), settled, 2s))
                    throw std::runtime_error(
                        "require idle CAN MoveL before auto start (arm is still moving)");
                std::cout << "Motion status " << status
                          << " but joints are stationary; continuing auto start" << std::endl;
                armgs_motion_state(driver.get(), &actual);
            }
            Joints start_joints{};
            if (armgs_motion_joints(driver.get(), start_joints.data()) != 0)
                throw std::runtime_error("missing joint feedback before auto start");
            try {
                start_joints = checked_start(start_joints);
            } catch (const std::exception &e) {
                throw std::runtime_error(std::string("auto start failed: ") + e.what() +
                                         "; home first");
            }
            const auto wrist = calibration.camera_to_parent;
            const JointPath joint =
                check_joint_path(start_joints, planned.front(), wrist, scene);
            if (joint.safe) {
                std::cout << "Auto start: joint approach" << std::endl;
                joint_start_to_first(driver.get(), path, planned,
                                     [&](const Joints &q) {
                                         check_collision(checked_start(q), calibration.camera_to_parent,
                                                         scene);
                                     });
            } else {
                const CartesianPath cartesian = check_cartesian_path(
                    actual, start_joints, path.front().target, wrist, scene);
                if (!cartesian.safe)
                    throw std::runtime_error("auto start failed: joint: " + joint.reason +
                                             "; cartesian: " + cartesian.reason + "; home first");
                std::cout << "Auto start: Cartesian approach" << std::endl;
                approach(driver.get(), path.front().target);
            }
        } else {
            if (!approach_start)
                throw std::runtime_error(
                    "require enabled, idle CAN MoveL at first pose with fresh feedback");
            if (!joint_start && status != 0)
                throw std::runtime_error("require idle CAN MoveL before the Cartesian approach");
            if (joint_start)
                joint_start_to_first(driver.get(), path, planned,
                                     [&](const Joints &q) {
                                         check_collision(checked_start(q), calibration.camera_to_parent,
                                                         scene);
                                     });
            else
                approach(driver.get(), path.front().target);
        }
        if (armgs_motion_state(driver.get(), &actual) < 0 ||
            !close_to(actual, path.front().target))
            throw std::runtime_error("approach ended away from the first pose");
    } else if (status != 0) {
        int settled = -1;
        if (!wait_stationary(driver.get(), settled, 2s))
            throw std::runtime_error("require idle CAN MoveL at the first pose (arm is still moving)");
        std::cout << "Motion status " << status
                  << " but joints are stationary; continuing at the first pose" << std::endl;
    }
    auto verify = [&](size_t index, bool arrived) {
        Joints q;
        if (armgs_motion_joints(driver.get(), q.data()) != 0)
            throw std::runtime_error("missing or stale joint feedback");
        const Joints checked = checked_start(q);
        check_collision(checked, calibration.camera_to_parent, scene);
        if (arrived && (checked - planned.at(index)).cwiseAbs().maxCoeff() > .035)
            throw std::runtime_error("measured joints differ from planned IK branch");
    };
    verify(0, true);
    Scan scan(output, calibration);
    G305 camera;
    size_t current = path.size();
    auto wait_while_paused = [&] {
        bool announced = false;
        while (paused && !cancelled) {
            if (!announced) {
                const size_t shown = std::min(current + 1, path.size());
                std::cout << "Paused at waypoint " << shown << "/" << path.size() << std::endl;
                announced = true;
            }
            std::this_thread::sleep_for(100ms);
        }
        if (announced && !cancelled) {
            deadline = Clock::now() + 15s;
            const size_t shown = std::min(current + 1, path.size());
            std::cout << "Resumed at waypoint " << shown << "/" << path.size() << std::endl;
        }
    };
    auto check = [&] {
        wait_while_paused();
        if (cancelled || Clock::now() >= deadline)
            throw std::runtime_error("interrupted or timed out, no further commands");
    };
    auto tick = [&](size_t index) {
        if (index != current) {
            current = index;
            deadline = Clock::now() + 15s;
            std::cout << "Waypoint " << index + 1 << "/" << path.size() << ", saved " << scan.size()
                      << std::endl;
        }
        std::this_thread::sleep_for(30ms);
        check();
    };
    auto read = [&] {
        check();
        Pose pose{};
        int state = armgs_motion_state(driver.get(), &pose);
        if (state < 0)
            throw std::runtime_error("invalid PiPER state or stale feedback");
        const bool at_target = close_to(pose, path[current].target);
        verify(current, at_target);
        if (!at_target)
            throw MotionDetected("moving");
        return pose;
    };
    auto move = [&](const Pose &target) {
        check();
        verify(current - 1, true);
        Pose measured{};
        if (armgs_motion_state(driver.get(), &measured) < 0)
            throw std::runtime_error("require idle CAN MoveL before each move");
        const Pose command = continuous(target, measured);
        // Another safe-point check right before issuing the target, so a pause
        // requested while the pose was being read still blocks the MoveL.
        check();
        if (armgs_move_linear(driver.get(), &command))
            throw std::runtime_error("MoveL rejected or transmission failed");
    };
    follow(path, scan, camera, read, move, tick);
    std::cout << "Saved " << scan.size() << " views" << std::endl;
}

struct SceneFile {
    Scene scene;
    Joints seed;
};

SceneFile load_scene_file(const std::string &path, const Eigen::Vector3d *object_center) {
    std::ifstream in(path);
    if (!in)
        throw std::invalid_argument("cannot open scene");
    auto j = nlohmann::json::parse(in);
    auto array = [](const nlohmann::json &v, size_t n) {
        if (!v.is_array() || v.size() != n)
            throw std::invalid_argument("invalid scene array length");
        return v.get<std::vector<double>>();
    };
    auto seed = array(j.at("seed_rad"), 6);
    SceneFile result;
    result.seed = Eigen::Map<const Joints>(seed.data());
    result.scene.table = j.at("table_z_m").get<double>();
    result.scene.clearance = j.at("clearance_m").get<double>();
    auto radii = array(j.at("radii_m"), 5);
    std::copy(radii.begin(), radii.end(), result.scene.radii.begin());
    if (object_center)
        result.scene.obstacles.push_back({*object_center, j.at("object_radius_m").get<double>()});
    if (!j.at("spheres_m").is_array())
        throw std::invalid_argument("expected spheres_m array");
    for (auto &item : j.at("spheres_m")) {
        auto v = array(item, 4);
        result.scene.obstacles.push_back({{v[0], v[1], v[2]}, v[3]});
    }
    return result;
}

Joints read_joints(Motion *driver, const char *what) {
    const auto deadline = Clock::now() + 2s;
    Joints q{};
    while (armgs_motion_joints(driver, q.data()) != 0) {
        if (cancelled || Clock::now() >= deadline)
            throw std::runtime_error(std::string("missing joint feedback ") + what);
        std::this_thread::sleep_for(20ms);
    }
    return q;
}

void validate_joint_target(const Joints &q, const std::string &label) {
    if (!q.allFinite())
        throw std::invalid_argument(label + " must be finite");
    try {
        (void)forward(q);
    } catch (const std::invalid_argument &e) {
        if (std::string(e.what()).find("outside URDF limits") != std::string::npos)
            throw std::invalid_argument(label + " outside URDF joint limits");
        throw;
    }
}

// Require an enabled, idle CAN MoveL controller; --setup-mode enables the axes
// and selects CAN MoveL first, matching the orbit --execute behaviour.
void ensure_motion_ready(Motion *driver, bool switch_mode, int speed_percent, const char *mode) {
    Pose pose{};
    if (switch_mode) {
        if (armgs_set_mode(driver, speed_percent))
            throw std::runtime_error("cannot switch to CAN control in MoveL mode");
        std::this_thread::sleep_for(300ms);
    }
    auto deadline = Clock::now() + (switch_mode ? 8s : 2s);
    int status;
    do {
        std::this_thread::sleep_for(20ms);
        status = armgs_motion_state(driver, &pose);
    } while (status < 0 && !cancelled && Clock::now() < deadline);
    if (cancelled)
        throw std::runtime_error(std::string("interrupted before ") + mode);
    if (status < 0)
        throw std::runtime_error(std::string("require enabled CAN MoveL with fresh feedback before ") +
                                 mode);
    if (status != 0) {
        int settled = -1;
        if (!wait_stationary(driver, settled, 2s))
            throw std::runtime_error(std::string("require idle CAN MoveL before ") + mode +
                                     " (arm is still moving)");
        std::cout << "Motion status " << status << " but joints are stationary; continuing"
                  << std::endl;
    }
}

// Joint targets in <= 0.15 rad steps, waiting for idle and a small arrival
// tolerance; robot_status (flags[3]) faults abort immediately.
void move_joint_path(Motion *driver, const Joints &goal) {
    Joints start{};
    if (armgs_motion_joints(driver, start.data()) != 0)
        throw std::runtime_error("missing joint feedback before MoveJ");
    const double delta = (goal - start).cwiseAbs().maxCoeff();
    const int steps = std::max(1, int(std::ceil(delta / 0.15)));
    for (int k = 1; k <= steps; ++k) {
        if (cancelled)
            throw std::runtime_error("interrupted during MoveJ");
        const Joints target = start + (goal - start) * (double(k) / steps);
        if (armgs_move_joint(driver, target.data()) != 0)
            throw std::runtime_error("MoveJ command rejected");
        auto deadline = Clock::now() + 20s;
        while (true) {
            std::this_thread::sleep_for(50ms);
            int flags[9]{};
            Joints now{};
            if (armgs_motion_flags(driver, flags) != 0 ||
                armgs_motion_joints(driver, now.data()) != 0)
                throw std::runtime_error("missing feedback during MoveJ");
            if (flags[3] != 0)
                throw std::runtime_error("PiPER reported robot_status " +
                                         std::to_string(flags[3]));
            if ((now - target).cwiseAbs().maxCoeff() < 0.03)
                break;
            if (cancelled || Clock::now() > deadline)
                throw std::runtime_error("MoveJ target not reached, no further commands");
        }
    }
}

void run_joint_motion(Motion *driver, const std::vector<Joints> &goals) {
    if (armgs_set_move_mode(driver, 1))
        throw std::runtime_error("cannot switch to MoveJ");
    std::this_thread::sleep_for(300ms);
    try {
        for (const auto &goal : goals)
            move_joint_path(driver, goal);
    } catch (...) {
        // Best effort: leave the controller in MoveL even when a leg fails.
        armgs_set_move_mode(driver, 2);
        throw;
    }
    if (armgs_set_move_mode(driver, 2))
        throw std::runtime_error("cannot switch back to MoveL");
    std::this_thread::sleep_for(300ms);
}

void run_home(const hand_eye::Calibration &calibration, const SceneFile &loaded,
              const std::string &can, bool switch_mode, int speed_percent) {
    const auto &wrist = calibration.camera_to_parent;
    const Joints target = loaded.seed;
    // Away pose used when the direct joint path is unsafe.
    const Joints retract = (Joints() << 0.2, 1.1, -1.0, 0.3, 0.55, -0.2).finished();
    validate_joint_target(target, "home target");
    std::string message;
    const Collision target_collision = collision_kind(target, wrist, loaded.scene, message);
    if (target_collision == Collision::table || target_collision == Collision::obstacle)
        throw std::runtime_error("home target collision: " + message);
    cancelled = 0;
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
    std::unique_ptr<Motion, decltype(&armgs_motion_close)> driver(
        armgs_motion_open(can.c_str()), armgs_motion_close);
    if (!driver)
        throw std::runtime_error("cannot open PiPER");
    const Joints current = checked_start(read_joints(driver.get(), "before home"));
    const JointPath direct = check_joint_path(current, target, wrist, loaded.scene);
    JointPath first, second;
    bool via_retract = false;
    if (!direct.safe) {
        first = check_joint_path(current, retract, wrist, loaded.scene);
        second = check_joint_path(retract, target, wrist, loaded.scene);
        via_retract = first.safe && second.safe;
    }
    if (!direct.safe && !via_retract) {
        std::string reason = "home path unsafe: direct: " + direct.reason;
        if (!first.safe) {
            reason += "; via retract: " + first.reason;
            if (!second.safe)
                reason += "; retract to home: " + second.reason;
        } else {
            reason += "; via retract: " + second.reason;
        }
        throw std::runtime_error(reason);
    }
    ensure_motion_ready(driver.get(), switch_mode, speed_percent, "--home");
    if (direct.safe) {
        std::cout << "Home: direct" << std::endl;
        run_joint_motion(driver.get(), {target});
    } else {
        std::cout << "Home: via retract" << std::endl;
        run_joint_motion(driver.get(), {retract, target});
    }
    std::cout << "Home reached" << std::endl;
}

void run_jog(const hand_eye::Calibration &calibration, const SceneFile &loaded, const Joints &target,
             const std::string &can, bool switch_mode, int speed_percent) {
    const auto &wrist = calibration.camera_to_parent;
    validate_joint_target(target, "jog target");
    std::string message;
    const Collision target_collision = collision_kind(target, wrist, loaded.scene, message);
    if (target_collision != Collision::none)
        throw std::runtime_error("jog target collision: " + message);
    cancelled = 0;
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
    std::unique_ptr<Motion, decltype(&armgs_motion_close)> driver(
        armgs_motion_open(can.c_str()), armgs_motion_close);
    if (!driver)
        throw std::runtime_error("cannot open PiPER");
    const Joints current = checked_start(read_joints(driver.get(), "before jog"));
    const JointPath path = check_joint_path(current, target, wrist, loaded.scene);
    if (!path.safe)
        throw std::runtime_error("jog path unsafe: " + path.reason);
    ensure_motion_ready(driver.get(), switch_mode, speed_percent, "--jog");
    run_joint_motion(driver.get(), {target});
    std::cout << "Jog reached" << std::endl;
}
} // namespace
int main(int argc, char **argv) try {
    if (argc >= 2 && std::string(argv[1]) == "--state") {
        const char *can = argc >= 3 ? argv[2] : "can0";
        std::unique_ptr<Motion, decltype(&armgs_motion_close)> driver(armgs_motion_open(can),
                                                                      armgs_motion_close);
        if (!driver)
            throw std::runtime_error("cannot open PiPER");
        std::this_thread::sleep_for(300ms);
        int flags[9]{};
        if (armgs_motion_flags(driver.get(), flags))
            throw std::runtime_error("no control feedback");
        std::cout << "control_mode=" << flags[0] << " move_mode=" << flags[1]
                  << " teach_status=" << flags[2] << " robot_status=" << flags[3]
                  << " fault_angle_limit=" << flags[4] << " fault_comm=" << flags[5]
                  << " enabled_mask=" << flags[6] << " motion_status=" << flags[7]
                  << " is_enabled=" << flags[8] << '\n';
        Pose pose{};
        std::cout << "motion_state=" << armgs_motion_state(driver.get(), &pose) << '\n';
        Joints joints;
        if (armgs_motion_joints(driver.get(), joints.data()) == 0)
            std::cout << "joints_rad=" << joints.transpose() << '\n';
        return 0;
    }
    if (argc >= 2 && std::string(argv[1]) == "--resume") {
        const char *can = argc >= 3 ? argv[2] : "can0";
        std::unique_ptr<Motion, decltype(&armgs_motion_close)> driver(armgs_motion_open(can),
                                                                      armgs_motion_close);
        if (!driver)
            throw std::runtime_error("cannot open PiPER");
        if (armgs_resume(driver.get()))
            throw std::runtime_error("resume rejected");
        std::this_thread::sleep_for(500ms);
        int flags[9]{};
        armgs_motion_flags(driver.get(), flags);
        std::cout << "robot_status=" << flags[3] << " motion_status=" << flags[7] << '\n';
        return 0;
    }
    std::map<std::string, std::string> args;
    bool run = false, approach_start = false, switch_mode = false, joint_start = false;
    bool auto_start = false, home = false, jog = false;
    int speed_percent = 10;
    std::vector<double> extra;
    Joints jog_target{};
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (key == "--state") {
            throw std::invalid_argument("--state must be the first argument");
        }
        if (key == "--help") {
            std::cout << "gs_orbit --calibration FILE (--center X Y Z | --target FILE) --radius M "
                         "--start DEG "
                         "--sweep DEG --elevation DEG --count N [--roll DEG] [--layer DEG ...] "
                         "[--scene FILE]\n"
                         "Default: CSV preview. --scene FILE --execute --output NEW_DIR [--can "
                         "can0] sends "
                         "MoveL to an already enabled arm. Add --goto-start to drive from the "
                         "current pose to the first point first (or --goto-start-joint when the "
                         "first point sits on a joint limit), and --setup-mode [SPEED] to switch "
                         "the arm to CAN control in MoveL mode first.\n"
                         "With --execute, --auto-start chooses a collision-checked joint-space "
                         "MoveJ or Cartesian straight-line approach from the current pose to "
                         "the first point; if neither is safe it exits and asks for homing. "
                         "During --execute SIGUSR1 pauses between waypoints and SIGUSR2 "
                         "resumes; Ctrl-C/SIGTERM still cancels.\n"
                         "Standalone: gs_orbit --home --calibration FILE --scene FILE [--can "
                         "CAN] [--setup-mode [SPEED]] drives to the scene seed_rad (direct or "
                         "via a retract pose); gs_orbit --jog J1 J2 J3 J4 J5 J6 --calibration "
                         "FILE --scene FILE [--can CAN] [--setup-mode [SPEED]] moves to the "
                         "requested joint target. Both validate collisions before moving.\n"
                         "Diagnostics: gs_orbit --state [CAN] prints control flags, pose and "
                         "joints; gs_orbit --resume [CAN] clears an emergency stop or fault.\n";
            return 0;
        }
        if (key == "--layer") {
            if (++i >= argc)
                throw std::invalid_argument("missing layer elevation");
            extra.push_back(hand_eye::parse_number(argv[i]));
            continue;
        }
        if (key == "--execute") {
            run = true;
            continue;
        }
        if (key == "--goto-start") {
            approach_start = true;
            continue;
        }
        if (key == "--goto-start-joint") {
            approach_start = true;
            joint_start = true;
            continue;
        }
        if (key == "--auto-start") {
            auto_start = true;
            continue;
        }
        if (key == "--home") {
            home = true;
            continue;
        }
        if (key == "--jog") {
            if (jog)
                throw std::invalid_argument("repeated --jog");
            for (int j = 0; j < 6; ++j) {
                if (i + 1 >= argc)
                    throw std::invalid_argument("missing --jog values");
                const std::string value = argv[++i];
                if (value.rfind("--", 0) == 0)
                    throw std::invalid_argument("missing --jog values");
                jog_target[j] = hand_eye::parse_number(value);
            }
            jog = true;
            continue;
        }
        if (key == "--setup-mode") {
            switch_mode = true;
            if (i + 1 < argc && argv[i + 1][0] != '-')
                speed_percent = int(hand_eye::parse_number(argv[++i]));
            if (!(speed_percent >= 1 && speed_percent <= 100))
                throw std::invalid_argument("speed must be 1..100");
            continue;
        }
        auto take = [&](const std::string &name) {
            if (++i >= argc || !args.emplace(name, argv[i]).second)
                throw std::invalid_argument("missing or repeated " + name);
        };
        if (key == "--center") {
            take("x");
            take("y");
            take("z");
        } else if (key == "--calibration" || key == "--radius" || key == "--start" ||
                   key == "--sweep" || key == "--elevation" || key == "--roll" ||
                   key == "--target" || key == "--scene" || key == "--count" || key == "--output" ||
                   key == "--can")
            take(key);
        else
            throw std::invalid_argument("unknown option " + key);
    }
    auto required = [&](std::string key) {
        if (args[key].empty())
            throw std::invalid_argument("missing " + key + ", see --help");
        return args[key];
    };
    auto number = [&](std::string key) { return hand_eye::parse_number(required(key)); };
    if (home && jog)
        throw std::invalid_argument("choose either --home or --jog");
    if (auto_start && !run)
        throw std::invalid_argument("--auto-start requires --execute");
    if (auto_start && (approach_start || joint_start))
        throw std::invalid_argument(
            "--auto-start cannot be combined with --goto-start or --goto-start-joint");
    auto calibration = hand_eye::load_calibration(required("--calibration")).calibration;
    if (home || jog) {
        if (run || approach_start || joint_start || auto_start || !extra.empty() ||
            args.contains("x") || args.contains("y") || args.contains("z") ||
            args.contains("--radius") || args.contains("--start") || args.contains("--sweep") ||
            args.contains("--elevation") || args.contains("--roll") ||
            args.contains("--target") || args.contains("--count") || args.contains("--output"))
            throw std::invalid_argument("--home/--jog cannot be combined with orbit options");
        auto can = args.contains("--can") ? required("--can") : "can0";
        if (can.size() >= 16)
            throw std::invalid_argument("invalid interface");
        auto loaded = load_scene_file(required("--scene"), nullptr);
        if (home)
            run_home(calibration, loaded, can, switch_mode, speed_percent);
        else
            run_jog(calibration, loaded, jog_target, can, switch_mode, speed_percent);
        return 0;
    }
    double n = number("--count");
    if (n < 2 || n > 1000 || n != std::floor(n))
        throw std::invalid_argument("invalid count");
    Eigen::Vector3d center;
    if (args.contains("--target")) {
        if (args.contains("x"))
            throw std::invalid_argument("choose either --target or --center");
        std::ifstream in(required("--target"));
        if (!in)
            throw std::invalid_argument("cannot open target file");
        auto target = nlohmann::json::parse(in);
        const auto &xyz = target.at("center_m");
        const auto &matrix = target.at("wrist_matrix");
        if (target.at("schema") != "armgs.target/1" || target.at("frame") != "base" ||
            !xyz.is_array() || xyz.size() != 3 || !matrix.is_array() || matrix.size() != 4)
            throw std::invalid_argument("invalid target file");
        for (int i = 0; i < 4; ++i) {
            if (!matrix[i].is_array() || matrix[i].size() != 4)
                throw std::invalid_argument("invalid target calibration");
            for (int j = 0; j < 4; ++j)
                if (std::abs(matrix[i][j].get<double>() -
                             calibration.camera_to_parent.matrix()(i, j)) > 1e-12)
                    throw std::invalid_argument("target calibration mismatch");
        }
        for (int i = 0; i < 3; ++i)
            center[i] = xyz[i].get<double>();
        std::cerr << "Picked center (base, m): " << center.transpose() << '\n';
    } else {
        center = Eigen::Vector3d(number("x"), number("y"), number("z"));
    }
    auto points = orbit(calibration, center, number("--radius"), number("--start"),
                        number("--sweep"), number("--elevation"), unsigned(n),
                        args.contains("--roll") ? number("--roll") : 0., extra);
    Scene scene{};
    std::vector<Joints> planned;
    if (run || args.contains("--scene")) {
        auto loaded = load_scene_file(required("--scene"), &center);
        scene = loaded.scene;
        planned = validate_motion(points, calibration.camera_to_parent, scene, loaded.seed);
        std::cerr << "IK and sampled collision checks passed for " << planned.size()
                  << " waypoints.\n";
    }
    if (run) {
        auto can = args.contains("--can") ? required("--can") : "can0";
        if (can.size() >= 16)
            throw std::invalid_argument("invalid interface");
        execute(points, calibration, can, required("--output"), scene, planned, approach_start,
                switch_mode, speed_percent, joint_start, auto_start);
    } else {
        std::cout << "capture,x_m,y_m,z_m,rx_rad,ry_rad,rz_rad";
        if (!planned.empty())
            std::cout << ",j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad";
        std::cout << '\n' << std::setprecision(12);
        size_t index = 0;
        for (auto &p : points) {
            std::cout << p.capture;
            for (double v : p.target.values)
                std::cout << ',' << v;
            if (!planned.empty())
                for (double v : planned[index++])
                    std::cout << ',' << v;
            std::cout << '\n';
        }
        check_path(points);
        if (planned.empty())
            std::cerr << "Preview only. Reachability and collisions are unchecked.\n";
    }
} catch (const std::exception &e) {
    std::cerr << "gs_orbit: " << e.what() << '\n';
    return 1;
}
