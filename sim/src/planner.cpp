#include "armgs/sim/planner.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <stdexcept>

namespace armgs::sim {
namespace {
using Transform3 = hand_eye::Pose;
constexpr double kDeg = std::numbers::pi / 180.0;

// Joint limits and modified DH chain from the existing ArmGS planner
// (src/kinematics.cpp, derived from AgileX piper_sdk 0.6.2).
const Joints kLower{-2.618, 0, -2.967, -1.745, -1.22, -2.0944};
const Joints kUpper{2.168, 3.14, 0, 1.745, 1.22, 2.0944};

struct Chain {
    std::array<Eigen::Vector3d, 6> origin, axis;
    Transform3 tip = Transform3::Identity();
    explicit Chain(const Joints &q) {
        if (!q.allFinite() || (q.array() < kLower.array() - 1e-9).any() ||
            (q.array() > kUpper.array() + 1e-9).any())
            throw std::invalid_argument("joint outside URDF limits");
        static const Eigen::Vector3d xyz[] = {{0, 0, .123},          {0, 0, 0},
                                              {.28503, 0, 0},       {-.02198, -.25075, 0},
                                              {0, 0, 0},            {0, -.091, 0}};
        constexpr double half = std::numbers::pi / 2;
        constexpr double rx[] = {0, -half, 0, half, -half, half};
        constexpr double rz[] = {0, -172.22 * kDeg, -102.78 * kDeg, 0, 0, 0};
        for (int i = 0; i < 6; ++i) {
            tip.translate(xyz[i]);
            tip.rotate(Eigen::AngleAxisd(rx[i], Eigen::Vector3d::UnitX()));
            origin[i] = tip.translation();
            axis[i] = tip.linear().col(2);
            tip.rotate(Eigen::AngleAxisd(q[i] + rz[i], Eigen::Vector3d::UnitZ()));
        }
    }
};

struct Capsule {
    Eigen::Vector3d a, b;
    double radius;
};

double capsule_distance(const Capsule &a, const Capsule &b) {
    Eigen::Vector3d u = a.b - a.a, v = b.b - b.a, w = a.a - b.a;
    double uu = u.squaredNorm(), vv = v.squaredNorm(), uv = u.dot(v), uw = u.dot(w),
           vw = v.dot(w);
    auto clamp = [](double x) { return std::clamp(x, 0.0, 1.0); };
    auto length = [&](double s, double t) { return (w + s * u - t * v).norm(); };
    double best = length(0, 0);
    if (uu > 0)
        for (double t : {0.0, 1.0})
            best = std::min(best, length(clamp((uv * t - uw) / uu), t));
    if (vv > 0)
        for (double s : {0.0, 1.0})
            best = std::min(best, length(s, clamp((vw + uv * s) / vv)));
    double det = uu * vv - uv * uv;
    if (det > 0)
        best = std::min(best, length(clamp((uv * vw - vv * uw) / det),
                                     clamp((uu * vw - uv * uw) / det)));
    return best - a.radius - b.radius;
}

// Damped least-squares IK, same step and tolerances as src/kinematics.cpp.
bool solve_ik(const Transform3 &target, Joints &q, int iterations = 120) {
    using Matrix6 = Eigen::Matrix<double, 6, 6>;
    q = q.cwiseMax(kLower).cwiseMin(kUpper);
    for (int iter = 0; iter < iterations; ++iter) {
        Chain c(q);
        Eigen::AngleAxisd rotation(target.linear() * c.tip.linear().transpose());
        Joints error;
        error.head<3>() = target.translation() - c.tip.translation();
        error.tail<3>() = rotation.axis() * rotation.angle();
        if (error.head<3>().norm() < 0.0001 && rotation.angle() < 0.0005)
            return true;
        Matrix6 j;
        for (int k = 0; k < 6; ++k) {
            j.col(k).head<3>() = c.axis[k].cross(c.tip.translation() - c.origin[k]);
            j.col(k).tail<3>() = c.axis[k];
        }
        Joints dq = (j.transpose() * j + 0.000025 * Matrix6::Identity()).ldlt().solve(j.transpose() * error);
        Joints next = (q + dq / std::max(1.0, dq.norm() / 0.2)).cwiseMax(kLower).cwiseMin(kUpper);
        if ((next - q).norm() < 1e-12)
            break;
        q = next;
    }
    Chain c(q);
    Eigen::AngleAxisd rotation(target.linear() * c.tip.linear().transpose());
    return (target.translation() - c.tip.translation()).norm() < 0.0002 &&
           rotation.angle() < 0.001;
}

// Ordered list of azimuths/elevations matching orbit.cpp's layered sweep.
struct Sample {
    double azimuth, elevation;
    bool capture;
};

std::vector<Sample> orbit_samples(const OrbitParams &p) {
    const double step = p.sweep / (std::abs(p.sweep) == 360 ? p.count : p.count - 1);
    const double reach = p.radius + 0.25; // conservative offset bound for sampling
    const int parts = int(std::ceil(std::abs(step) * kDeg * std::max(1.0 / 0.04, reach / 0.018)));
    std::vector<Sample> out;
    bool reverse = false;
    const unsigned last = (p.count - 1) * parts;
    for (size_t layer = 0; layer < p.elevations.size(); ++layer) {
        const double height = p.elevations[layer];
        if (layer > 0) {
            const double low = p.elevations[layer - 1];
            const int steps = int(std::ceil((height - low) * kDeg * std::max(1.0 / 0.04, reach / 0.018)));
            const double azimuth = p.start + (reverse ? step * (p.count - 1) : 0);
            for (int k = 1; k < steps; ++k)
                out.push_back({azimuth, low + (height - low) * k / steps, false});
        }
        for (unsigned i = 0; i <= last; ++i) {
            const double idx = reverse ? (last - i) : i;
            out.push_back({p.start + step * idx / parts, height, i % parts == 0});
        }
        reverse = !reverse;
    }
    return out;
}

std::string validate_params(const OrbitParams &p) {
    if (!p.center.allFinite() || p.center.norm() > 2) return "目标中心超出合理范围";
    if (!(p.radius > 0.05 && p.radius <= 0.8)) return "半径需在 0.05–0.8 m 之间";
    if (p.count < 2 || p.count > 1000) return "每层张数需在 2–1000 之间";
    if (!(std::abs(p.start) <= 360)) return "起始方位角需在 ±360° 内";
    if (!(std::abs(p.sweep) > 0 && std::abs(p.sweep) <= 360)) return "扫掠角需在 (0, 360]° 内";
    if (std::abs(p.roll) > 360) return "滚转角需在 ±360° 内";
    if (p.elevations.empty() || p.elevations.size() > 30) return "仰角层数需在 1–30 之间";
    for (size_t i = 0; i < p.elevations.size(); ++i) {
        const double e = p.elevations[i];
        if (!(e >= 0 && e < 90)) return "仰角需在 [0, 90)° 内";
        if (i && !(e >= p.elevations[i - 1] + 3)) return "仰角层需严格递增且间隔至少 3°";
    }
    const double step = p.sweep / (std::abs(p.sweep) == 360 ? p.count : p.count - 1);
    if (std::abs(step) < 3) return "相邻拍摄点至少间隔 3°";
    if (std::abs(p.sweep) > 357 && std::abs(p.sweep) < 360) return "扫掠角接近整圈时请设为 360°";
    if (!(p.center.z() - p.radius > -1.0)) return "目标位置异常";
    return {};
}

} // namespace

hand_eye::Pose forward(const Joints &q) { return Chain(q).tip; }

Joints inverse_pose(const Transform3 &target, Joints seed) {
    if (!solve_ik(target, seed))
        throw std::runtime_error("IK 未在关节限位内收敛");
    return seed;
}

void check_collision(const Joints &q, const Transform3 &wrist, const SceneConfig &scene) {
    Chain c(q);
    const auto &p = c.origin;
    const auto &r = scene.radii;
    Capsule links[] = {{Eigen::Vector3d::Zero(), p[0], r[0]},
                       {p[1], p[2], r[1]},
                       {p[2], p[3], r[2]},
                       {p[4], c.tip.translation(), r[3]},
                       {c.tip.translation(), (c.tip * wrist).translation(), r[4]}};
    for (int i = 0; i < 5; ++i) {
        const auto &link = links[i];
        if (!(r[i] > 0 && r[i] < 1)) throw std::invalid_argument("invalid capsule radius");
        if (i && std::min(link.a.z(), link.b.z()) - r[i] <= scene.table_z + scene.clearance)
            throw std::runtime_error("碰撞：连杆 " + std::to_string(i) + " 低于桌面");
        for (int j = 0; j < i - 1; ++j) {
            if (capsule_distance(link, links[j]) <= scene.clearance)
                throw std::runtime_error("自碰撞：连杆 " + std::to_string(j) + " 与 " + std::to_string(i));
        }
        for (size_t oi = 0; oi < scene.obstacles.size(); ++oi) {
            const auto &o = scene.obstacles[oi];
            if (!(o.w() > 0) || !o.head<3>().allFinite()) throw std::invalid_argument("invalid obstacle");
            if (capsule_distance(link, {o.head<3>(), o.head<3>(), o.w()}) <= scene.clearance)
                throw std::runtime_error(std::string(oi == 0 ? "碰撞：连杆接近目标物体 " : "碰撞：连杆接近障碍物 ") +
                                         std::to_string(i));
        }
    }
}

Transform3 camera_from_orbit(const Eigen::Vector3d &center, double radius, double azimuth_deg,
                             double elevation_deg, double roll_deg) {
    const double a = azimuth_deg * kDeg, e = elevation_deg * kDeg;
    const Eigen::Vector3d radial(std::cos(a) * std::cos(e), std::sin(a) * std::cos(e), std::sin(e));
    Transform3 camera = Transform3::Identity();
    camera.translation() = center + radius * radial;
    camera.linear().col(2) = -radial;
    camera.linear().col(0) = Eigen::Vector3d(-std::sin(a), std::cos(a), 0);
    camera.linear().col(1) = camera.linear().col(2).cross(camera.linear().col(0));
    camera.rotate(Eigen::AngleAxisd(roll_deg * kDeg, Eigen::Vector3d::UnitZ()));
    return camera;
}

bool close_to(const Transform3 &a, const Transform3 &b, double metres, double radians) {
    auto delta = a.inverse() * b;
    return delta.translation().norm() <= metres &&
           Eigen::AngleAxisd(delta.linear()).angle() <= radians;
}

Eigen::Vector3d rpy_from_matrix(const Eigen::Matrix3d &r) {
    return {std::atan2(r(2, 1), r(2, 2)), std::atan2(-r(2, 0), std::hypot(r(2, 1), r(2, 2))),
            std::atan2(r(1, 0), r(0, 0))};
}

Eigen::Vector4d quat_xyzw_from_matrix(const Eigen::Matrix3d &r) {
    Eigen::Quaterniond q(r);
    q.normalize();
    return {q.x(), q.y(), q.z(), q.w()};
}

Plan plan_orbit(const OrbitParams &params, const Transform3 &camera_to_ee, const SceneConfig &scene) {
    Plan plan;
    plan.params = params;
    const std::string bad = validate_params(params);
    if (!bad.empty()) {
        plan.error = bad;
        return plan;
    }
    try {
        const auto samples = orbit_samples(params);
        SceneConfig local = scene;
        local.obstacles.insert(local.obstacles.begin(), Eigen::Vector4d(params.center.x(), params.center.y(), params.center.z(), scene.object_radius));
        auto target_at = [&](const Sample &s) {
            return camera_from_orbit(params.center, params.radius, s.azimuth, s.elevation, params.roll) *
                   camera_to_ee.inverse();
        };
        auto first_target = target_at(samples.front());

        // Candidate seeds: configured seed, known-good seeds from earlier PiPER runs,
        // then deterministic random restarts. Each candidate must track the whole arc.
        std::vector<Joints> candidates;
        candidates.push_back(scene.seed);
        candidates.push_back((Joints() << 0.9518, 1.1104, -0.5279, -0.7906, 1.1288, 1.8209).finished());
        candidates.push_back((Joints() << 0.2, 1.1, -1.0, 0.3, 0.55, -0.2).finished());
        std::mt19937 rng(20261214);
        // The orbit arc is often only reachable from a narrow IK branch. Seed the
        // first waypoint from solutions at robust anchor azimuths (180 deg and the
        // arc midpoint) so warm-starting follows a continuous branch.
        const double first_el = params.elevations.front();
        const std::array<double, 3> anchors = {180.0, params.start + params.sweep * 0.5,
                                              params.start + params.sweep};
        for (int i = 0; i < 32; ++i) {
            Joints anchor_seed;
            for (int k = 0; k < 6; ++k)
                anchor_seed[k] = std::uniform_real_distribution<double>(kLower[k] + 0.02, kUpper[k] - 0.02)(rng);
            for (double anchor_az : anchors) {
                Joints qa = anchor_seed;
                const auto anchor_target =
                    camera_from_orbit(params.center, params.radius, anchor_az, first_el, params.roll) *
                    camera_to_ee.inverse();
                if (!solve_ik(anchor_target, qa)) continue;
                Joints qf = qa;
                if (!solve_ik(first_target, qf)) continue;
                candidates.push_back(qf);
            }
        }
        for (int i = 0; i < 64; ++i) {
            Joints q;
            for (int k = 0; k < 6; ++k)
                q[k] = std::uniform_real_distribution<double>(kLower[k] + 0.05, kUpper[k] - 0.05)(rng);
            candidates.push_back(q);
        }

        std::string last_error = "IK 未收敛";
        for (const Joints &candidate : candidates) {
            try {
                std::vector<Joints> solved;
                solved.reserve(samples.size());
                Joints q = candidate;
                if (!solve_ik(first_target, q)) continue;
                check_collision(q, camera_to_ee, local);
                solved.push_back(q);
                bool ok = true;
                for (size_t i = 1; i < samples.size() && ok; ++i) {
                    Joints next = q;
                    if (!solve_ik(target_at(samples[i]), next)) {
                        last_error = "视角 " + std::to_string(i + 1) + " 逆运动学无解";
                        ok = false;
                        break;
                    }
                    const double delta = (next - q).cwiseAbs().maxCoeff();
                    // Dense samples are ~1.5-2 deg apart; near the wrist the tool roll
                    // can legitimately change by ~0.25 rad per sample. Only reject
                    // real branch flips (which move a joint by a large amount).
                    if (delta > 0.5) {
                        last_error = "视角 " + std::to_string(i + 1) + " IK 分支跳变";
                        ok = false;
                        break;
                    }
                    try {
                        check_collision(next, camera_to_ee, local);
                    } catch (const std::exception &e) {
                        last_error = "视角 " + std::to_string(i + 1) + "：" + e.what();
                        ok = false;
                        break;
                    }
                    q = next;
                    solved.push_back(q);
                }
                if (!ok) continue;

                // Build waypoints and capture views from the verified joint path.
                unsigned capture_index = 0;
                for (size_t i = 0; i < samples.size(); ++i) {
                    const auto &s = samples[i];
                    const auto target = target_at(s);
                    plan.waypoints.push_back({solved[i], s.capture, 0});
                    plan.camera_points.push_back((target * camera_to_ee).translation());
                    if (s.capture) {
                        ++capture_index;
                        plan.waypoints.back().capture_index = capture_index;
                        const auto cam_pose = camera_from_orbit(params.center, params.radius, s.azimuth, s.elevation, params.roll);
                        OrbitView view;
                        view.index = capture_index;
                        view.azimuth_deg = s.azimuth;
                        view.elevation_deg = s.elevation;
                        view.camera_xyz = cam_pose.translation();
                        view.ee_xyz = target.translation();
                        view.joints = solved[i];
                        plan.views.push_back(view);
                    }
                }
                plan.valid = true;
                plan.error.clear();
                return plan;
            } catch (const std::exception &e) {
                last_error = e.what();
            }
        }
        plan.error = "轨迹不可达或碰撞：" + last_error;
    } catch (const std::exception &e) {
        plan.error = e.what();
    }
    return plan;
}

} // namespace armgs::sim
