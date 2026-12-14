#include "armgs/orbit.hpp"
#include <cmath>
#include <numbers>

namespace armgs {
bool close_to(const Pose &actual, const Pose &target) {
    auto delta = base_from_ee(actual).inverse() * base_from_ee(target);
    return delta.translation().norm() <= 0.002 &&
           Eigen::AngleAxisd(delta.linear()).angle() <= 0.015;
}

void check_path(const std::vector<OrbitPoint> &points) {
    for (size_t i = 0; i < points.size(); ++i) {
        auto &p = points[i].target;
        if (std::abs(std::cos(p.values[4])) < 0.05)
            throw std::invalid_argument("near Euler singularity, adjust roll or elevation");
        if (!i)
            continue;
        auto &prev = points[i - 1].target;
        if ((base_from_ee(p).translation() - base_from_ee(prev).translation()).norm() > 0.020)
            throw std::invalid_argument("translation step too large");
        // Whole turns are the same rotation, so compare wrapped differences.
        for (int j = 3; j < 6; ++j)
            if (std::abs(std::remainder(p.values[j] - prev.values[j], 2 * std::numbers::pi)) > 0.12)
                throw std::invalid_argument("Euler discontinuity, split arc or adjust roll");
    }
}

std::vector<OrbitPoint> orbit(const hand_eye::Calibration &calibration, Eigen::Vector3d center,
                              double radius, double start, double sweep, double elevation,
                              unsigned count, double roll, std::vector<double> extra) {
    using namespace Eigen;
    constexpr double deg = std::numbers::pi / 180;
    if (calibration.mount != hand_eye::Mount::wrist || !center.allFinite() || center.norm() > 2 ||
        !(radius > 0 && radius <= 2) || !(std::abs(start) <= 360) ||
        !(std::abs(sweep) > 0 && std::abs(sweep) <= 360) || !(std::abs(elevation) < 90) ||
        !(std::abs(roll) <= 360) || count < 2 || count > 1000)
        throw std::invalid_argument("invalid orbit or non-wrist calibration");
    double step = sweep / (std::abs(sweep) == 360 ? count : count - 1);
    if (std::abs(step) < 3 || (std::abs(sweep) > 357 && std::abs(sweep) < 360))
        throw std::invalid_argument("minimum spacing 3 degrees, including across arc ends");
    // Bound chord length even with an offset between optical centre and flange.
    double reach = radius + calibration.camera_to_parent.translation().norm();
    if (!(reach <= 3))
        throw std::invalid_argument("invalid wrist offset");
    int parts = std::ceil(std::abs(step) * deg * std::max(1. / 0.04, reach / 0.018));
    std::vector<OrbitPoint> points;
    auto append = [&](double azimuth, double height, bool capture) {
        double a = azimuth * deg, e = height * deg;
        Vector3d radial(std::cos(a) * std::cos(e), std::sin(a) * std::cos(e), std::sin(e));
        auto camera = hand_eye::Pose::Identity();
        camera.translation() = center + radius * radial;
        camera.linear().col(2) = -radial;
        camera.linear().col(0) = Vector3d(-std::sin(a), std::cos(a), 0);
        camera.linear().col(1) = camera.linear().col(2).cross(camera.linear().col(0));
        camera.rotate(AngleAxisd(roll * deg, Vector3d::UnitZ()));
        auto ee = camera * calibration.camera_to_parent.inverse();
        auto r = ee.linear();
        Pose target{};
        Eigen::Map<Vector3d>(target.values) = ee.translation();
        target.values[3] = std::atan2(r(2, 1), r(2, 2));
        target.values[4] = std::atan2(-r(2, 0), std::hypot(r(2, 1), r(2, 2)));
        target.values[5] = std::atan2(r(1, 0), r(0, 0));
        points.push_back({target, capture});
    };
    if (extra.size() > 29)
        throw std::invalid_argument("maximum 30 layers");
    double previous = elevation;
    bool reverse = false;
    extra.insert(extra.begin(), elevation);
    const unsigned last = (count - 1) * parts;
    for (double height : extra) {
        if (!points.empty()) {
            if (!(height >= previous + 3 && height < 90 && elevation >= 0))
                throw std::invalid_argument(
                    "hemisphere elevations must increase by >=3 degrees below 90");
            int steps = std::ceil((height - previous) * deg * std::max(1. / 0.04, reach / 0.018));
            double azimuth = start + (reverse ? step * (count - 1) : 0);
            for (int k = 1; k < steps; ++k)
                append(azimuth, previous + (height - previous) * k / steps, false);
        }
        for (unsigned i = 0; i <= last; ++i)
            append(start + step * (reverse ? last - i : i) / parts, height, i % parts == 0);
        reverse = !reverse;
        previous = height;
    }
    return points;
}

void follow(const std::vector<OrbitPoint> &path, Scan &scan, Camera &camera,
            const std::function<Pose()> &read, const std::function<void(const Pose &)> &move,
            const std::function<void(size_t)> &tick) {
    if (path.empty() || !path.front().capture)
        throw std::invalid_argument("expected initial capture point");
    check_path(path);
    for (size_t i = 0; i < path.size(); ++i) {
        const auto &point = path[i];
        tick(i);
        if (i)
            move(point.target);
        auto at_target = [&] {
            Pose pose = read();
            if (!close_to(pose, point.target))
                throw MotionDetected("not at target");
            return pose;
        };
        // Dense arcs can contain a capture point already covered by an earlier
        // view. The arm still has to reach it, but there is nothing new to save.
        const bool duplicate = point.capture && scan.covered(point.target);
        unsigned settled = 0;
        uint64_t last = 0;
        while (true) {
            tick(i);
            try {
                auto sample = at_target();
                if (sample.host_us <= last)
                    continue;
                last = sample.host_us;
                if (++settled < 3)
                    continue;
                if (!point.capture || duplicate || scan.poll(camera, at_target))
                    break;
            } catch (const MotionDetected &) {
                settled = 0;
            }
        }
    }
}
} // namespace armgs
