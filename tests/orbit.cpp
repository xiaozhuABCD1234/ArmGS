#include "armgs/orbit.hpp"
#include "support.hpp"
using namespace armgs;
struct CameraStub : Camera {
    void start(CameraConfig) override {}
    void stop() override {}
    Frame capture() override {
        return {
            3, 2, 100, 101, 1, 1, 1, 10, 10, std::vector<uint8_t>(18), std::vector<uint8_t>(12, 1)};
    }
};

int main() {
    hand_eye::Calibration c{};
    c.camera_to_parent = hand_eye::Pose::Identity();
    c.camera_to_parent.translation().x() = 0.03;
    c.camera_to_parent.rotate(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()));
    Eigen::Vector3d center(0.3, 0, 0.1);
    auto path = orbit(c, center, 0.2, -20, 40, 25, 5, 10);
    REQUIRE(path.size() > 5);
    check_path(path);
    unsigned captures = 0;
    for (auto &point : path) {
        auto camera = base_from_ee(point.target) * c.camera_to_parent;
        REQUIRE((camera.translation() + 0.2 * camera.linear().col(2) - center).norm() < 1e-9);
        captures += point.capture;
    }
    REQUIRE(captures == 5);
    auto circle = orbit(c, center, 0.2, 0, -360, 20, 36, 0);
    REQUIRE(!close_to(circle.front().target, circle.back().target));
    // A whole turn is the same rotation, so the branch cut at +-pi must pass.
    check_path(circle);
    // Anything that is not a whole turn is still a discontinuity.
    auto jump = circle;
    jump[1].target.values[5] += 0.5;
    test::require_throws([&] { check_path(jump); }, "Euler discontinuity");
    test::require_throws([&] { orbit(c, center, -1, 0, 90, 10, 5, 0); }, "radius");
    test::TempDir tmp("orbit");
    Scan scan(tmp / "data", c);
    CameraStub camera;
    auto actual = path.front().target;
    size_t moves = 0, ticks = 0;
    bool moving = false;
    uint64_t time = 0;
    auto tick = [&](size_t) { REQUIRE(++ticks < 1000); };
    auto read = [&] {
        if (moving) {
            moving = false;
            throw MotionDetected("moving");
        }
        actual.host_us = (time += 100000);
        return actual;
    };
    auto move = [&](const Pose &goal) {
        REQUIRE(scan.size() > 0);
        actual = goal;
        moving = true;
        ++moves;
    };
    follow(path, scan, camera, read, move, tick);
    REQUIRE(moves == path.size() - 1 && scan.size() == 5);
    moves = 0;
    test::require_throws(
        [&] {
            follow(path, scan, camera, read, move,
                   [](size_t) { throw std::runtime_error("timeout"); });
        },
        "timeout");
    REQUIRE(!moves);
}
