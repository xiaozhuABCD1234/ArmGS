#include "armgs/kinematics.hpp"
#include "support.hpp"
using namespace armgs;
int main() {
    Joints q{0.2, 1.1, -1.0, 0.3, 0.55, -0.2};
    auto tip = forward(q);
    // Independent reference from piper_sdk 0.6.2 CalFK(q), mm and degrees.
    Pose reference{
        {.2268298932085, .06032286629786, .364545437941, 165.79514723, 58.24775128, -174.77214512},
        0,
        0};
    for (int i = 3; i < 6; ++i)
        reference.values[i] *= std::acos(-1.) / 180;
    REQUIRE((tip.matrix() - base_from_ee(reference).matrix()).norm() < 1e-8);
    auto solved = inverse_pose(tip, q + Joints::Constant(.04));
    REQUIRE((solved - q).norm() < .005);
    auto far = tip;
    far.translation().x() += 2;
    test::require_throws([&] { inverse_pose(far, q); }, "unreachable");
    test::require_throws([&] { forward(Joints::Constant(4)); }, "joint limits");
    Scene scene{0, .002, {.04, .03, .025, .02, .025}, {}};
    auto wrist = hand_eye::Pose::Identity();
    check_collision(q, wrist, scene);
    auto blocked = scene;
    blocked.table = .12;
    test::require_throws([&] { check_collision(q, wrist, blocked); }, "table");
    blocked = scene;
    blocked.radii[4] = .15;
    test::require_throws([&] { check_collision(q, wrist, blocked); }, "self collision");
    blocked = scene;
    blocked.obstacles.push_back({tip.translation(), .01});
    test::require_throws([&] { check_collision(q, wrist, blocked); }, "obstacle");

    hand_eye::Calibration c{};
    c.camera_to_parent = wrist;
    Eigen::Vector3d center(.35, 0, .12);
    auto path = orbit(c, center, .2, -20, 40, 20, 5, 0, {35, 55});
    check_path(path);
    int views = 0;
    for (auto &p : path) {
        auto camera = base_from_ee(p.target);
        REQUIRE((camera.translation() + .2 * camera.linear().col(2) - center).norm() < 1e-9);
        if (!p.capture)
            continue;
        int row = views / 5, col = views % 5;
        double a = std::atan2(camera.translation().y(), camera.translation().x() - .35);
        REQUIRE(std::abs(a * 180 / std::acos(-1.) - (row % 2 ? 20 - 10 * col : -20 + 10 * col)) <
                1e-7);
        ++views;
    }
    REQUIRE(views == 15);
    test::require_throws([&] { orbit(c, center, .2, 0, 40, 20, 5, 0, {19}); }, "descending layer");
    // Construct a virtual camera whose first view coincides with the known arm configuration.
    center = tip.translation() - .1 * Eigen::Vector3d(std::cos(.35), 0, std::sin(.35));
    auto first = orbit(c, center, .1, 0, 4, 20, 2, 0);
    c.camera_to_parent = tip.inverse() * base_from_ee(first.front().target);
    auto arc = orbit(c, center, .1, 0, 4, 20, 2, 0, {24});
    auto joints = validate_motion(arc, c.camera_to_parent, scene, q);
    REQUIRE(joints.size() == arc.size());
    for (size_t i = 0; i < arc.size(); ++i)
        REQUIRE((forward(joints[i]).matrix() - base_from_ee(arc[i].target).matrix()).norm() < .001);
    test::require_throws([&] { validate_motion(arc, c.camera_to_parent, blocked, q); },
                         "blocked path");
}
