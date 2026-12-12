#include "armgs/capture_session.hpp"
#include "support.hpp"
#include <fstream>
#include <numbers>

namespace {
namespace fs = std::filesystem;
using namespace armgs;
using namespace armgs::test;

// Camera stub that reprograms only what the session consumes.
struct MockCamera : Camera {
    bool active = false;
    bool truncate_depth = false;
    int starts = 0;

    void start(CameraConfig) override {
        REQUIRE(!active);
        active = true;
        ++starts;
    }
    void stop() override {
        REQUIRE(active);
        active = false;
    }
    Frame capture() override {
        REQUIRE(active);
        Frame frame{3, 3, 10, 10, 1, 1, 1, 1, 1, std::vector<uint8_t>(27), {}};
        for (int i = 0; i < 9; ++i)
            frame.depth_le.insert(frame.depth_le.end(), {0xe8, 0x03});
        if (truncate_depth)
            frame.depth_le.pop_back();
        return frame;
    }
};

constexpr double pi = std::numbers::pi;
} // namespace

int main() {
    TempDir scratch("armgs-capture");
    const fs::path root = scratch / "views";
    MockCamera camera;
    CaptureSession session(root);
    Pose pose{};

    // Nothing to undo before the first view.
    require_throws([&] { session.undo(); }, "undo on an empty session");

    // A moving arm is rejected and leaves no trace behind.
    require_throws(
        [&] {
            session.capture(camera, [&] {
                pose.values[0] += 0.001;
                return pose;
            });
        },
        "a 1 mm translation during capture");
    pose = {};
    require_throws(
        [&] {
            session.capture(camera, [&] {
                pose.values[4] += 0.01;
                return pose;
            });
        },
        "a 0.01 rad rotation during capture");
    pose = {};
    REQUIRE(session.size() == 0);
    REQUIRE(fs::is_empty(root));
    REQUIRE(!camera.active);

    // A camera that yields a malformed frame must not publish either.
    camera.truncate_depth = true;
    require_throws([&] { session.capture(camera, [&] { return pose; }); },
                   "a truncated depth frame");
    REQUIRE(fs::is_empty(root));
    REQUIRE(!camera.active);
    camera.truncate_depth = false;

    // First capture publishes 001 with the complete on-disk record.
    REQUIRE(session.capture(camera, [&] { return pose; }) == root / "001");
    for (auto name : {"color.ppm", "depth.pgm", "camera.csv", "pose.csv"})
        REQUIRE(fs::is_regular_file(root / "001" / name));
    // Each attempt powers the device on once; only the accepted one publishes.
    REQUIRE(camera.starts == 4);
    REQUIRE(!camera.active);

    // A new session resumes the existing numbering.
    CaptureSession resumed(root);
    REQUIRE(resumed.size() == 1);
    pose.values[2] = 2;
    pose.values[3] = pi;
    REQUIRE(resumed.capture(camera, [&] { return pose; }) == root / "002");
    pose.values[3] = 0;
    pose.values[4] = pi;
    resumed.capture(camera, [&] { return pose; });

    // Solving writes the matrix and reports matching statistics.
    const auto result = resumed.solve({});
    REQUIRE(result.rmse_m < 1e-8);
    REQUIRE(result.matches > 0);
    const auto matrix = root / "handeye_matrix.csv";
    REQUIRE(fs::file_size(matrix) > 0);
    const auto bytes = fs::file_size(matrix);

    // Undo archives the newest view and removes it from the session.
    const auto archived = resumed.undo();
    REQUIRE(fs::exists(archived / "pose.csv"));
    REQUIRE(!fs::exists(root / "003"));
    REQUIRE(resumed.size() == 2);

    // Solving now fails but the previous matrix survives untouched.
    require_throws([&] { resumed.solve({}); }, "solving fewer than three views");
    REQUIRE(fs::file_size(matrix) == bytes);

    // The recovered slot is reused and persisted.
    REQUIRE(resumed.capture(camera, [&] { return pose; }) == root / "003");
    REQUIRE(CaptureSession(root).size() == 3);

    // An incomplete view is refused at startup rather than mid-session.
    fs::remove(root / "001/pose.csv");
    require_throws([&] { auto reloaded = CaptureSession(root); (void)reloaded; },
                   "a view without pose.csv");
}
