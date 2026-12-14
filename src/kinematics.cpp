#include "armgs/kinematics.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <numbers>

namespace armgs {
namespace {
using namespace Eigen;
using Transform3 = hand_eye::Pose;
// Joint limits from piper-sdk-rs d36b849 piper_description.urdf.
// Modified DH from AgileX piper_sdk 0.6.2 piper_fk.py (dh_is_offset=1).
const Joints lower{-2.618, 0, -2.967, -1.745, -1.22, -2.0944};
const Joints upper{2.168, 3.14, 0, 1.745, 1.22, 2.0944};
struct Chain {
    std::array<Vector3d, 6> origin, axis;
    Transform3 tip = Transform3::Identity();
    explicit Chain(const Joints &q) {
        if (!q.allFinite() || (q.array() < lower.array()).any() ||
            (q.array() > upper.array()).any())
            throw std::invalid_argument("joint outside URDF limits");
        static const Vector3d xyz[] = {{0, 0, .123},          {0, 0, 0}, {.28503, 0, 0},
                                       {-.02198, -.25075, 0}, {0, 0, 0}, {0, -.091, 0}};
        constexpr double half = std::numbers::pi / 2;
        constexpr double rx[] = {0, -half, 0, half, -half, half};
        constexpr double rz[] = {
            0, -172.22 * std::numbers::pi / 180, -102.78 * std::numbers::pi / 180, 0, 0, 0};
        for (int i = 0; i < 6; ++i) {
            tip.translate(xyz[i]);
            tip.rotate(AngleAxisd(rx[i], Vector3d::UnitX()));
            origin[i] = tip.translation();
            axis[i] = tip.linear().col(2);
            tip.rotate(AngleAxisd(q[i] + rz[i], Vector3d::UnitZ()));
        }
    }
};

struct Capsule {
    Vector3d a, b;
    double radius;
};
double distance(const Capsule &a, const Capsule &b) {
    Vector3d u = a.b - a.a, v = b.b - b.a, w = a.a - b.a;
    double uu = u.squaredNorm(), vv = v.squaredNorm(), uv = u.dot(v), uw = u.dot(w), vw = v.dot(w);
    auto clamp = [](double x) { return std::clamp(x, 0., 1.); };
    // Minimise over the four edges of the unit square and its stationary point.
    auto length = [&](double s, double t) { return (w + s * u - t * v).norm(); };
    double best = length(0, 0);
    if (uu > 0)
        for (double t : {0., 1.})
            best = std::min(best, length(clamp((uv * t - uw) / uu), t));
    if (vv > 0)
        for (double s : {0., 1.})
            best = std::min(best, length(s, clamp((vw + uv * s) / vv)));
    double det = uu * vv - uv * uv;
    if (det > 0)
        best = std::min(best,
                        length(clamp((uv * vw - vv * uw) / det), clamp((uu * vw - uv * uw) / det)));
    return best - a.radius - b.radius;
}
} // namespace
hand_eye::Pose forward(const Joints &q) { return Chain(q).tip; }

Joints inverse_pose(const hand_eye::Pose &target, Joints q) {
    using Matrix6 = Matrix<double, 6, 6>;
    for (int iter = 0; iter < 120; ++iter) {
        Chain c(q);
        AngleAxisd rotation(target.linear() * c.tip.linear().transpose());
        Joints error;
        error.head<3>() = target.translation() - c.tip.translation();
        error.tail<3>() = rotation.axis() * rotation.angle();
        if (error.head<3>().norm() < 0.0001 && rotation.angle() < 0.0005)
            return q;
        Matrix6 j;
        for (int k = 0; k < 6; ++k) {
            j.col(k).head<3>() = c.axis[k].cross(c.tip.translation() - c.origin[k]);
            j.col(k).tail<3>() = c.axis[k];
        }
        Joints dq = (j.transpose() * j + 0.000025 * Matrix6::Identity())
                        .ldlt()
                        .solve(j.transpose() * error);
        q = (q + dq / std::max(1., dq.norm() / 0.2)).cwiseMax(lower).cwiseMin(upper);
    }
    throw std::runtime_error("no IK convergence within joint limits, check seed and reach");
}

void check_collision(const Joints &q, const hand_eye::Pose &wrist, const Scene &scene) {
    Chain c(q);
    auto &p = c.origin;
    auto &r = scene.radii;
    Capsule links[] = {{Vector3d::Zero(), p[0], r[0]},
                       {p[1], p[2], r[1]},
                       {p[2], p[3], r[2]},
                       {p[4], c.tip.translation(), r[3]},
                       {c.tip.translation(), (c.tip * wrist).translation(), r[4]}};
    if (!std::isfinite(scene.table) || !(scene.clearance >= 0 && scene.clearance < 1) ||
        !wrist.matrix().allFinite())
        throw std::invalid_argument("invalid scene");
    for (int i = 0; i < 5; ++i) {
        auto &link = links[i];
        if (!(r[i] > 0 && r[i] < 1))
            throw std::invalid_argument("invalid capsule radius");
        if (i && std::min(link.a.z(), link.b.z()) - r[i] <= scene.table + scene.clearance)
            throw std::runtime_error("table collision: link " + std::to_string(i));
        for (int j = 0; j < i - 1; ++j)
            if (distance(link, links[j]) <= scene.clearance)
                throw std::runtime_error("self collision: links " + std::to_string(j) + " and " +
                                         std::to_string(i));
        for (auto &o : scene.obstacles) {
            if (!o.center.allFinite() || !(o.radius > 0 && std::isfinite(o.radius)))
                throw std::invalid_argument("invalid obstacle");
            if (distance(link, {o.center, o.center, o.radius}) <= scene.clearance)
                throw std::runtime_error("obstacle collision: link " + std::to_string(i));
        }
    }
}

std::vector<Joints> validate_motion(const std::vector<OrbitPoint> &path,
                                    const hand_eye::Pose &wrist, const Scene &scene, Joints seed) {
    check_path(path);
    std::vector<Joints> result;
    for (size_t i = 0; i < path.size(); ++i)
        try {
            auto target = base_from_ee(path[i].target);
            auto from = i ? base_from_ee(path[i - 1].target) : target;
            Quaterniond a(from.linear()), b(target.linear());
            int samples = std::max(
                {1, int(std::ceil((target.translation() - from.translation()).norm() / .003)),
                 int(std::ceil(a.angularDistance(b) / .01))});
            for (int k = 1; k <= samples; ++k) {
                double t = double(k) / samples;
                auto pose = Transform3::Identity();
                pose.translation() = (1 - t) * from.translation() + t * target.translation();
                pose.linear() = a.slerp(t, b).toRotationMatrix();
                Joints q = inverse_pose(pose, seed);
                if (i) {
                    double delta = (q - seed).cwiseAbs().maxCoeff();
                    if (delta > .15)
                        throw std::runtime_error("IK branch discontinuity");
                    int n = std::ceil(delta / .01);
                    for (int m = 1; m < n; ++m)
                        check_collision(seed + (q - seed) * double(m) / n, wrist, scene);
                }
                check_collision(q, wrist, scene);
                seed = q;
            }
            result.push_back(seed);
        } catch (const std::exception &e) {
            throw std::runtime_error("waypoint " + std::to_string(i + 1) + ": " + e.what());
        }
    return result;
}
} // namespace armgs
