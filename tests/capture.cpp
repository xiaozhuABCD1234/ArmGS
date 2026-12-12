#include "armgs/capture_session.hpp"
#include "support.hpp"
#include <fstream>
#include <numbers>
#include <nlohmann/json.hpp>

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
    REQUIRE(session.sessions() == 0);
    REQUIRE(session.current().empty());

    // A moving arm is rejected and leaves no trace behind, not even a batch.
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

    // First capture publishes session_001/001 with the complete on-disk record.
    const auto first = root / "session_001" / "001";
    REQUIRE(session.capture(camera, [&] { return pose; }) == first);
    for (auto name : {"color.ppm", "depth.pgm", "camera.csv", "pose.csv"})
        REQUIRE(fs::is_regular_file(first / name));
    // Each attempt powers the device on once; only the accepted one publishes.
    REQUIRE(camera.starts == 4);
    REQUIRE(!camera.active);
    REQUIRE(session.sessions() == 1);
    REQUIRE(session.current() == root / "session_001");

    // Two more views stay in the same batch and keep ascending.
    pose.values[2] = 2;
    pose.values[3] = pi;
    REQUIRE(session.capture(camera, [&] { return pose; }) == root / "session_001" / "002");
    pose.values[3] = 0;
    pose.values[4] = pi;
    REQUIRE(session.capture(camera, [&] { return pose; }) == root / "session_001" / "003");

    // A new batch continues the running view number instead of restarting it.
    REQUIRE(session.new_session() == root / "session_002");
    REQUIRE(session.current() == root / "session_002");
    REQUIRE(session.sessions() == 2);
    REQUIRE(session.size() == 3);
    // Ask twice before capturing: the empty batch is reused, not duplicated.
    REQUIRE(session.new_session() == root / "session_002");
    REQUIRE(!fs::exists(root / "session_003"));

    // Rotating back to the pose of 002 keeps the synthetic clouds aligned.
    pose.values[4] = 0;
    pose.values[3] = pi;
    REQUIRE(session.capture(camera, [&] { return pose; }) == root / "session_002" / "004");
    auto destination = scratch / "scene";
    hand_eye::Calibration wrist{hand_eye::Pose::Identity(), 0, 1, 1, 6};
    wrist.camera_to_parent.translation().z() = 0.25;
    CaptureSession(root).export_3dgs(destination, wrist);
    auto views = nlohmann::json::parse(std::ifstream(destination / "transforms.json")).at("frames");
    REQUIRE(views.size() == 4);
    REQUIRE(views[0]["fl_x"] == 10);
    REQUIRE(views[0]["transform_matrix"][1][1] == -1);
    REQUIRE(views[0]["transform_matrix"][2][2] == -1);
    REQUIRE(views[1]["transform_matrix"][2][3] == 1.75);
    REQUIRE(fs::is_regular_file(destination / views[3]["file_path"].get<std::string>()));
    require_throws([&] { session.export_3dgs(destination, wrist); }, "overwrite dataset");

    // Reloading keeps both batches, their numbering and the current batch.
    CaptureSession resumed(root);
    REQUIRE(resumed.size() == 4);
    REQUIRE(resumed.sessions() == 2);
    REQUIRE(resumed.current() == root / "session_002");

    // Solving reads every batch and writes the matrix at the root.
    const auto result = resumed.solve({});
    REQUIRE(result.rmse_m < 1e-8);
    REQUIRE(result.matches > 0);
    REQUIRE(result.mount == hand_eye::Mount::wrist);
    REQUIRE(result.views == 4);
    const auto matrix = root / "handeye.json";
    REQUIRE(fs::file_size(matrix) > 0);
    const auto bytes = fs::file_size(matrix);
    // The file keeps the meaning of the matrix and the batches it came from.
    const auto saved = hand_eye::load_calibration(matrix);
    REQUIRE(saved.calibration.mount == hand_eye::Mount::wrist);
    REQUIRE(saved.calibration.views == 4);
    REQUIRE(saved.calibration.matches == result.matches);
    REQUIRE(saved.calibration.rmse_m == result.rmse_m);
    const std::vector<std::string> batches{"session_001", "session_002"};
    REQUIRE(saved.source.sessions == batches);
    REQUIRE(saved.source.root == root.string());

    // Undo archives the newest view inside its own batch and removes it.
    const auto archived = resumed.undo();
    REQUIRE(fs::exists(archived / "pose.csv"));
    REQUIRE(archived.filename() == "004");
    REQUIRE(archived.parent_path().parent_path() == root / "session_002");
    REQUIRE(archived.parent_path().filename().string().starts_with(".undo-"));
    REQUIRE(!fs::exists(root / "session_002" / "004"));
    REQUIRE(resumed.size() == 3);
    resumed.undo();
    REQUIRE(resumed.size() == 2);

    // Solving now fails but the previous matrix survives untouched.
    require_throws([&] { resumed.solve({}); }, "solving fewer than three views");
    REQUIRE(fs::file_size(matrix) == bytes);

    // The recovered slot is reused in the same batch.
    REQUIRE(resumed.capture(camera, [&] { return pose; }) == root / "session_002" / "003");
    // A later batch still numbers after the highest existing one.
    const auto third = resumed.new_session();
    REQUIRE(third == root / "session_003");

    // Views left outside a session are reported instead of silently ignored.
    const auto legacy = scratch / "legacy";
    REQUIRE(fs::create_directories(legacy / "001"));
    try {
        CaptureSession invalid(legacy);
        throw std::runtime_error("expected a flat view to be rejected");
    } catch (const std::runtime_error &e) {
        REQUIRE(std::string(e.what()).find("session_001") != std::string::npos);
    }

    // A gap in the global numbering is ambiguous, so it is refused.
    const auto gap = scratch / "gap";
    fs::copy(root, gap, fs::copy_options::recursive);
    fs::remove_all(gap / "session_001" / "002");
    require_throws([&] { auto rejected = CaptureSession(gap); (void)rejected; },
                   "a gap in view numbering");

    // An incomplete view is refused at startup rather than mid-session.
    fs::remove(root / "session_001" / "001" / "pose.csv");
    require_throws([&] { auto reloaded = CaptureSession(root); (void)reloaded; },
                   "a view without pose.csv");
}
