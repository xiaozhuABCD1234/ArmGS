#include "armgs/camera/g305.hpp"
#include "armgs/kinematics.hpp"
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
    if (armgs_motion_state(driver, &start) != 0)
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
        if (armgs_motion_state(driver, &measured) != 0)
            throw std::runtime_error("lost idle CAN MoveL state during approach");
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
            if (state == 0 && close_to(now, target))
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
        if (state == 0 && close_to(now, target))
            return;
        if (cancelled || Clock::now() > deadline)
            throw std::runtime_error("target not reached, no further commands");
    }
}

// Move to a joint target through the controller's joint interpolation. The
// Cartesian approach cannot start here: this folded pose sits on a joint limit,
// so every small Cartesian step needs a joint outside its range.
void joint_approach(Motion *driver, const Joints &goal) {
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
            if (flags[7] == 0 && (now - target).cwiseAbs().maxCoeff() < 0.03)
                break;
            if (cancelled || Clock::now() > deadline)
                throw std::runtime_error("joint approach stalled");
        }
    }
}

void execute(const std::vector<OrbitPoint> &path, const hand_eye::Calibration &calibration,
             const std::string &can, const std::string &output, const Scene &scene,
             const std::vector<Joints> &planned, bool approach_start, bool switch_mode,
             int speed_percent, bool joint_start) {
    check_path(path);
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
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
            "require enabled, idle CAN MoveL at the first pose with fresh feedback");
    if (!close_to(actual, path.front().target)) {
        if (!approach_start)
            throw std::runtime_error(
                "require enabled, idle CAN MoveL at first pose with fresh feedback");
        if (!joint_start && status != 0)
            throw std::runtime_error("require idle CAN MoveL before the Cartesian approach");
        if (joint_start) {
            if (armgs_set_move_mode(driver.get(), 1))
                throw std::runtime_error("cannot switch to MoveJ");
            std::this_thread::sleep_for(300ms);
            joint_approach(driver.get(), planned.front());
            if (armgs_set_move_mode(driver.get(), 2))
                throw std::runtime_error("cannot switch back to MoveL");
            std::this_thread::sleep_for(300ms);
            Pose current{};
            if (armgs_motion_state(driver.get(), &current) != 0)
                throw std::runtime_error("controller is not idle after the joint approach");
            if (!close_to(current, path.front().target)) {
                const Pose command = continuous(path.front().target, current);
                if (armgs_move_linear(driver.get(), &command))
                    throw std::runtime_error("start correction MoveL rejected");
                wait_arrival(driver.get(), command, 20s);
            }
        } else {
            approach(driver.get(), path.front().target);
        }
        if (armgs_motion_state(driver.get(), &actual) != 0 ||
            !close_to(actual, path.front().target))
            throw std::runtime_error("approach ended away from the first pose");
    } else if (status != 0) {
        throw std::runtime_error("require idle CAN MoveL at the first pose with fresh feedback");
    }
    auto verify = [&](size_t index, bool arrived) {
        Joints q;
        if (armgs_motion_joints(driver.get(), q.data()) != 0)
            throw std::runtime_error("missing or stale joint feedback");
        check_collision(q, calibration.camera_to_parent, scene);
        if (arrived && (q - planned.at(index)).cwiseAbs().maxCoeff() > .035)
            throw std::runtime_error("measured joints differ from planned IK branch");
    };
    verify(0, true);
    Scan scan(output, calibration);
    G305 camera;
    size_t current = path.size();
    auto check = [&] {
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
        verify(current, state == 0 && close_to(pose, path[current].target));
        if (state)
            throw MotionDetected("moving");
        return pose;
    };
    auto move = [&](const Pose &target) {
        check();
        verify(current - 1, true);
        Pose measured{};
        if (armgs_motion_state(driver.get(), &measured) != 0)
            throw std::runtime_error("require idle CAN MoveL before each move");
        const Pose command = continuous(target, measured);
        if (armgs_move_linear(driver.get(), &command))
            throw std::runtime_error("MoveL rejected or transmission failed");
    };
    follow(path, scan, camera, read, move, tick);
    std::cout << "Saved " << scan.size() << " views" << std::endl;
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
    int speed_percent = 10;
    std::vector<double> extra;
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
    auto calibration = hand_eye::load_calibration(required("--calibration")).calibration;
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
        std::ifstream in(required("--scene"));
        if (!in)
            throw std::invalid_argument("cannot open scene");
        auto j = nlohmann::json::parse(in);
        auto array = [](const nlohmann::json &v, size_t n) {
            if (!v.is_array() || v.size() != n)
                throw std::invalid_argument("invalid scene array length");
            return v.get<std::vector<double>>();
        };
        auto seed = array(j.at("seed_rad"), 6);
        scene.table = j.at("table_z_m").get<double>();
        scene.clearance = j.at("clearance_m").get<double>();
        auto radii = array(j.at("radii_m"), 5);
        std::copy(radii.begin(), radii.end(), scene.radii.begin());
        scene.obstacles.push_back({center, j.at("object_radius_m").get<double>()});
        if (!j.at("spheres_m").is_array())
            throw std::invalid_argument("expected spheres_m array");
        for (auto &item : j.at("spheres_m")) {
            auto v = array(item, 4);
            scene.obstacles.push_back({{v[0], v[1], v[2]}, v[3]});
        }
        planned = validate_motion(points, calibration.camera_to_parent, scene,
                                  Eigen::Map<const Joints>(seed.data()));
        std::cerr << "IK and sampled collision checks passed for " << planned.size()
                  << " waypoints.\n";
    }
    if (run) {
        auto can = args.contains("--can") ? required("--can") : "can0";
        if (can.size() >= 16)
            throw std::invalid_argument("invalid interface");
        execute(points, calibration, can, required("--output"), scene, planned, approach_start,
                switch_mode, speed_percent, joint_start);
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
