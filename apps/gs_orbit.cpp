#include "armgs/camera/g305.hpp"
#include "armgs/kinematics.hpp"
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <thread>

namespace {
using namespace armgs;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t cancelled = 0;
void cancel(int) { cancelled = 1; }

void execute(const std::vector<OrbitPoint> &path, const hand_eye::Calibration &calibration,
             const std::string &can, const std::string &output, const Scene &scene,
             const std::vector<Joints> &planned) {
    check_path(path);
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
    std::unique_ptr<Motion, decltype(&armgs_motion_close)> driver(armgs_motion_open(can.c_str()),
                                                                  armgs_motion_close);
    if (!driver)
        throw std::runtime_error("cannot open PiPER");
    Pose actual{};
    auto deadline = Clock::now() + 2s;
    int status;
    do {
        std::this_thread::sleep_for(20ms);
        status = armgs_motion_state(driver.get(), &actual);
    } while (status < 0 && !cancelled && Clock::now() < deadline);
    if (status != 0 || !close_to(actual, path.front().target))
        throw std::runtime_error(
            "require enabled, idle CAN MoveL at first pose with fresh feedback");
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
        if (armgs_move_linear(driver.get(), &target))
            throw std::runtime_error("MoveL rejected or transmission failed");
    };
    follow(path, scan, camera, read, move, tick);
    std::cout << "Saved " << scan.size() << " views" << std::endl;
}
} // namespace
int main(int argc, char **argv) try {
    std::map<std::string, std::string> args;
    bool run = false;
    std::vector<double> extra;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (key == "--help") {
            std::cout << "gs_orbit --calibration FILE (--center X Y Z | --target FILE) --radius M "
                         "--start DEG "
                         "--sweep DEG --elevation DEG --count N [--roll DEG] [--layer DEG ...] "
                         "[--scene FILE]\n"
                         "Default: CSV preview. --scene FILE --execute --output NEW_DIR [--can "
                         "can0] sends "
                         "MoveL to an already enabled arm at the first pose.\n";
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
        execute(points, calibration, can, required("--output"), scene, planned);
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
