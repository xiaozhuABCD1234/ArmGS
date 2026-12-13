#include "armgs/calibration_io.hpp"
#include "support.hpp"
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <sstream>

// Exercises the calibrate CLI's I/O layer against both on-disk layouts and the
// versioned calibration file.
namespace {
namespace fs = std::filesystem;
using namespace armgs;
using namespace armgs::test;
using hand_eye::Calibration;
using hand_eye::CalibrationFile;
using hand_eye::CalibrationOptions;
using hand_eye::Mount;

constexpr double pi = std::numbers::pi;

// Three views of a symmetric square: the truth transform is identity.
void write_frame_views(const fs::path &dir) {
    for (int i = 1; i <= 3; ++i) {
        const double z = i == 1 ? 0 : 2;
        const double rx = i == 2 ? pi : 0;
        const double ry = i == 3 ? pi : 0;
        auto view = dir / ("00" + std::to_string(i));
        REQUIRE(fs::create_directories(view));
        std::ofstream(view / "pose.csv")
            << "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n"
            << "0,0," << z << ',' << rx << ',' << ry << ",0,1,2\n";
        std::ofstream(view / "camera.csv")
            << "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\n"
            << "3,3,10,10,1,1,1,0,1\n";
        std::ofstream depth(view / "depth.pgm", std::ios::binary);
        depth << "P5\n3 3\n65535\n";
        for (int pixel = 0; pixel < 9; ++pixel) {
            const char bytes[2] = {'\x03', '\xe8'};
            depth.write(bytes, 2);
        }
    }
}

// Legacy layout: RobotPoses.dat plus view1d.pcd, poses in millimetres.
void write_pcd_views(const fs::path &dir) {
    std::ofstream poses(dir / "RobotPoses.dat");
    for (int i = 1; i <= 3; ++i) {
        poses << (i == 2 ? pi : 0) << ' ' << (i == 3 ? pi : 0) << " 0 0 0 "
              << (i == 1 ? 0 : 2000) << '\n';
        std::ofstream view(dir / ("view" + std::to_string(i) + "d.pcd"));
        view << "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 9\nDATA ascii\n";
        for (double x : {-0.1, 0.0, 0.1})
            for (double y : {-0.1, 0.0, 0.1})
                view << x << ' ' << y << " 1\n";
    }
}

std::string document(const Calibration &r) {
    std::ostringstream out;
    hand_eye::write_calibration(out, r, {"captures/calib", {"session_001"}});
    return out.str();
}

CalibrationFile read(const std::string &text) {
    std::istringstream in(text);
    return hand_eye::read_calibration(in);
}

std::string replaced(std::string text, std::string_view from, std::string_view to) {
    const auto at = text.find(from);
    REQUIRE(at != std::string::npos);
    return text.replace(at, from.size(), to);
}

void require_rejected(const std::string &text, std::string_view message) {
    try {
        read(text);
    } catch (const std::exception &e) {
        REQUIRE(std::string_view(e.what()).find(message) != std::string_view::npos);
        return;
    }
    REQUIRE(false);
}

bool contains(const std::string &text, std::string_view needle) {
    return text.find(needle) != std::string::npos;
}

// The path apps/calibrate.cpp takes: dataset -> calibrate -> write_calibration.
int run(const fs::path &dir, Mount mount) {
    try {
        CalibrationOptions options;
        options.mount = mount;
        hand_eye::Source source;
        std::ostringstream out;
        hand_eye::write_calibration(
            out, hand_eye::calibrate(hand_eye::dataset(dir, &source), options), source);
        return 0;
    } catch (const std::exception &) {
        return 1;
    }
}

// A hand-written document the reader must accept. The writer is covered by the
// round trip below; this literal pins the on-disk contract independently.
const char *valid_document = R"({
  "schema": "armgs.handeye/1",
  "created_utc": "2026-12-12T15:40:48Z",
  "mount": "wrist",
  "parent_frame": "ee",
  "child_frame": "camera",
  "units": "m",
  "row_major": true,
  "matrix": [
    [1.0, 0.0, 0.0, 0.05],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.03],
    [0.0, 0.0, 0.0, 1.0]
  ],
  "stats": {"views": 9, "matches": 1234, "iterations": 12, "rmse_m": 0.0012, "condition": 42.5},
  "input": {"root": "captures/calib", "sessions": ["session_001", "session_002"]},
  "tool": {"name": "armgs", "version": "0.0.1"}
})";
} // namespace

int main() {
    TempDir scratch("armgs-calibrate");
    const Eigen::Matrix4d identity = Eigen::Matrix4d::Identity();

    // Both layouts describe the same geometry and recover identity.
    for (auto layout : {"frames", "pcd"}) {
        auto dir = scratch / layout;
        REQUIRE(fs::create_directories(dir));
        if (std::string_view(layout) == "frames")
            write_frame_views(dir);
        else
            write_pcd_views(dir);
        const auto r = hand_eye::calibrate(hand_eye::dataset(dir));
        // Point-to-point registration converges to ~1e-6, not exact identity.
        REQUIRE(r.camera_to_parent.matrix().isApprox(identity, 1e-5));
        REQUIRE(r.rmse_m < 1e-6);
        REQUIRE(r.matches > 0);
        REQUIRE(r.condition >= 1);
        REQUIRE(r.iterations >= 1);
        REQUIRE(r.mount == Mount::wrist);
        REQUIRE(r.views == 3);
        REQUIRE(run(dir, Mount::wrist) == 0);

        // The published file carries the transform plus its meaning, and the
        // numbers survive the JSON round trip unchanged.
        const auto text = document(r);
        REQUIRE(contains(text, "\"schema\": \"armgs.handeye/1\""));
        REQUIRE(contains(text, "\"parent_frame\": \"ee\""));
        REQUIRE(contains(text, "\"child_frame\": \"camera\""));
        REQUIRE(contains(text, "\"units\": \"m\""));
        const auto file = read(text);
        REQUIRE(file.calibration.mount == Mount::wrist);
        REQUIRE(file.calibration.views == 3);
        REQUIRE(file.calibration.matches == r.matches);
        REQUIRE(file.calibration.iterations == r.iterations);
        REQUIRE(file.calibration.condition == r.condition);
        REQUIRE(file.calibration.rmse_m == r.rmse_m);
        REQUIRE(
            (file.calibration.camera_to_parent.matrix().array() ==
             r.camera_to_parent.matrix().array())
                .all());
        REQUIRE(file.source.root == "captures/calib");
        REQUIRE(file.source.sessions.size() == 1);
        REQUIRE(file.source.sessions[0] == "session_001");
        REQUIRE(file.created_utc.size() == 20);
        REQUIRE(file.tool_name == "armgs");
        REQUIRE(!file.tool_version.empty());
    }

    // Fixed mount reads the same frames; the arm poses are inverted.
    auto frames = scratch / "frames";
    CalibrationOptions fixed;
    fixed.mount = Mount::fixed;
    const auto fixed_result = hand_eye::calibrate(hand_eye::dataset(frames), fixed);
    REQUIRE(fixed_result.camera_to_parent.matrix().allFinite());
    REQUIRE(fixed_result.mount == Mount::fixed);
    const auto fixed_text = document(fixed_result);
    REQUIRE(contains(fixed_text, "\"mount\": \"fixed\""));
    REQUIRE(contains(fixed_text, "\"parent_frame\": \"base\""));
    REQUIRE(read(fixed_text).calibration.mount == Mount::fixed);

    // The loader reports the layout it actually read: a flat directory has no
    // batches.
    hand_eye::Source flat_source;
    REQUIRE(hand_eye::dataset(frames, &flat_source).size() == 3);
    REQUIRE(flat_source.root == frames.string());
    REQUIRE(flat_source.sessions.empty());

    // The writer applies the same semantic checks as the reader.
    auto two_views = fixed_result;
    two_views.views = 2;
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(out, two_views, {"captures/calib", {}});
        },
        "a two-view calibration");
    auto zero_iterations = fixed_result;
    zero_iterations.iterations = 0;
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(out, zero_iterations, {"captures/calib", {}});
        },
        "a calibration without iterations");
    auto nonfinite = fixed_result;
    nonfinite.camera_to_parent.translation().x() = std::numeric_limits<double>::quiet_NaN();
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(out, nonfinite, {"captures/calib", {}});
        },
        "a non-finite transform");
    auto non_rigid = fixed_result;
    non_rigid.camera_to_parent.linear()(0, 0) = 2.0;
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(out, non_rigid, {"captures/calib", {}});
        },
        "a non-orthonormal transform");
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(out, fixed_result, {"", {}});
        },
        "an empty source root");
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(out, fixed_result, {"captures/calib", {"batch"}});
        },
        "a source name that is not a batch");
    require_throws(
        [&] {
            std::ostringstream out;
            hand_eye::write_calibration(
                out, fixed_result, {"captures/calib", {"session_001", "session_001"}});
        },
        "a duplicated source session");

    // Session directories are recorded in capture order.
    auto batched = scratch / "batched";
    REQUIRE(fs::create_directories(batched / "session_002"));
    REQUIRE(fs::create_directories(batched / "session_001"));
    const std::vector<std::string> ordered{"session_001", "session_002"};
    fs::copy(frames / "001", batched / "session_001" / "001", fs::copy_options::recursive);
    fs::copy(frames / "002", batched / "session_002" / "002", fs::copy_options::recursive);
    REQUIRE(fs::is_regular_file(batched / "session_001" / "001" / "pose.csv"));
    hand_eye::Source batch_source;
    REQUIRE(hand_eye::dataset(batched, &batch_source).size() == 2);
    REQUIRE(batch_source.root == batched.string());
    REQUIRE(batch_source.sessions == ordered);

    // A legacy layout wins over session directories, and provenance reports
    // only what was read.
    auto mixed = scratch / "mixed";
    REQUIRE(fs::create_directories(mixed / "session_001"));
    write_pcd_views(mixed);
    hand_eye::Source mixed_source;
    REQUIRE(hand_eye::dataset(mixed, &mixed_source).size() == 3);
    REQUIRE(mixed_source.root == mixed.string());
    REQUIRE(mixed_source.sessions.empty());

    // A hand-written document is accepted as long as it states the same meaning.
    const auto base = read(valid_document);
    REQUIRE(base.calibration.mount == Mount::wrist);
    REQUIRE(base.calibration.camera_to_parent.translation().isApprox(
        Eigen::Vector3d(0.05, 0.0, 0.03)));
    REQUIRE(base.calibration.views == 9);
    REQUIRE(base.calibration.matches == 1234);
    REQUIRE(base.calibration.iterations == 12);
    REQUIRE(base.calibration.rmse_m == 0.0012);
    REQUIRE(base.calibration.condition == 42.5);
    REQUIRE(base.source.sessions.size() == 2);
    REQUIRE(base.created_utc == "2026-12-12T15:40:48Z");
    REQUIRE(base.tool_version == "0.0.1");

    // Every field that names the transform or its provenance is checked.
    const std::string valid = valid_document;
    require_rejected(replaced(valid, "armgs.handeye/1", "armgs.handeye/2"),
                     "unsupported calibration schema");
    require_rejected(replaced(valid, "\"mount\": \"wrist\"", "\"mount\": \"fixed\""),
                     "parent_frame=base");
    require_rejected(replaced(valid, "\"mount\": \"wrist\"", "\"mount\": \"sideways\""),
                     "mount must be wrist or fixed");
    require_rejected(replaced(valid, "\"parent_frame\": \"ee\"", "\"parent_frame\": \"piper_ee\""),
                     "parent_frame=ee");
    require_rejected(replaced(valid, "\"child_frame\": \"camera\"", "\"child_frame\": \"left\""),
                     "child_frame must be camera");
    require_rejected(replaced(valid, "\"units\": \"m\"", "\"units\": \"mm\""), "units must be m");
    require_rejected(replaced(valid, "\"row_major\": true", "\"row_major\": false"), "row major");
    require_rejected(replaced(valid, "2026-12-12T15:40:48Z", "2026-12-12 15:40:48"),
                     "UTC timestamp");
    require_rejected(replaced(valid, "2026-12-12T15:40:48Z", "2026-02-30T15:40:48Z"),
                     "UTC timestamp");
    require_rejected(replaced(valid, "2026-12-12T15:40:48Z", "2026-12-12T24:00:00Z"),
                     "UTC timestamp");
    require_rejected(replaced(valid, "2026-12-12T15:40:48Z", "20xx-12-12T15:40:48Z"),
                     "UTC timestamp");
    REQUIRE(read(replaced(valid, "2026-12-12T15:40:48Z", "2024-02-29T15:40:48Z")).created_utc ==
            "2024-02-29T15:40:48Z");
    require_rejected(replaced(valid, "\"matrix\": [", "\"matrix_old\": ["),
                     "missing field: matrix");
    require_rejected(replaced(valid, "[1.0, 0.0, 0.0, 0.05]", "[1.0, 0.0, 0.05]"),
                     "four values");
    require_rejected(replaced(valid, "[1.0, 0.0, 0.0, 0.05]", "[null, 0.0, 0.0, 0.05]"),
                     "finite numbers");
    require_rejected(replaced(valid, "[1.0, 0.0, 0.0, 0.05]", "[2.0, 0.0, 0.0, 0.05]"),
                     "not orthonormal");
    require_rejected(replaced(valid, "[0.0, 0.0, 0.0, 1.0]", "[0.0, 0.0, 0.1, 1.0]"),
                     "bottom row");
    require_rejected(replaced(valid, "\"views\": 9", "\"views\": 2"),
                     "at least three views");
    require_rejected(replaced(valid, "\"matches\": 1234", "\"matches\": 0"),
                     "at least one match");
    require_rejected(replaced(valid, "\"iterations\": 12", "\"iterations\": 0"),
                     "at least one iteration");
    require_rejected(replaced(valid, "\"rmse_m\": 0.0012", "\"rmse_m\": -0.0012"),
                     "non-negative");
    require_rejected(replaced(valid, "\"condition\": 42.5", "\"condition\": 0.5"),
                     "at least one");
    require_rejected(replaced(valid, "\"views\": 9", "\"views\": \"9\""), "expected an integer");
    require_rejected(replaced(valid, "\"rmse_m\": 0.0012", "\"rmse_m\": null"),
                     "expected a number");
    require_rejected(replaced(valid, "\"session_002\"", "\"batch_002\""), "invalid session name");
    require_rejected(replaced(valid, "\"session_002\"", "\"session_001\""), "duplicate session");
    require_rejected(replaced(valid, "\"units\": \"m\",\n", ""), "missing field: units");
    require_rejected(valid + "\n{}", "invalid calibration JSON");
    require_rejected("{}", "missing field: schema");
    require_rejected("[]", "must be a JSON object");

    // Loading reports the path, so a wrong directory is easy to spot.
    auto calibration = scratch / "handeye.json";
    std::ofstream(calibration) << valid;
    REQUIRE(hand_eye::load_calibration(calibration).calibration.views == 9);
    require_throws([&] { hand_eye::load_calibration(scratch / "absent.json"); },
                   "a missing calibration file");

    // Empty frames are reported per view instead of producing a matrix.
    auto truncated = scratch / "truncated";
    REQUIRE(fs::create_directories(truncated / "001"));
    for (auto name : {"pose.csv", "camera.csv", "depth.pgm"})
        std::ofstream(truncated / "001" / name);
    require_throws([&] { hand_eye::dataset(truncated); }, "an empty view directory");
    REQUIRE(run(truncated, Mount::wrist) == 1);

    // A pose row without its PCD file is a mismatch, not a silent skip.
    std::ofstream(frames / "RobotPoses.dat") << "0 0 0 0 0 0\n";
    require_throws([&] { hand_eye::dataset(frames); }, "a pose without a matching PCD");
    REQUIRE(run(frames, Mount::wrist) == 1);

    // One view cannot constrain the transform.
    auto single = scratch / "single";
    REQUIRE(fs::create_directories(single));
    fs::copy(frames / "001", single / "001");
    REQUIRE(fs::is_regular_file(single / "001" / "pose.csv"));
    REQUIRE(run(single, Mount::wrist) == 1);

    // Argument parsing shared with the binary.
    const auto pose = hand_eye::parse_initial("0.1,0.2,0.3,0.4,0.5,0.6");
    REQUIRE(pose.translation().isApprox(Eigen::Vector3d(0.1, 0.2, 0.3)));
    REQUIRE(pose.linear().isApprox(
        (Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()))
            .matrix()));
    REQUIRE(hand_eye::parse_initial("0,0,0,0,0,0").matrix().isApprox(
        Eigen::Matrix4d::Identity()));
    require_throws([&] { hand_eye::parse_initial("1,2,3"); }, "a short initial pose");
    require_throws([&] { hand_eye::parse_initial("nan,0,0,0,0,0"); }, "a non-finite pose");
    require_throws([&] { hand_eye::parse_number(""); }, "an empty number");
    REQUIRE(hand_eye::parse_number(" 0.25 ") == 0.25);
}
