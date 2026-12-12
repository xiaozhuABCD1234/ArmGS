#include "armgs/calibration_io.hpp"
#include "support.hpp"
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>

// Exercises the calibrate CLI's I/O layer against both on-disk layouts.
namespace {
namespace fs = std::filesystem;
using namespace armgs;
using namespace armgs::test;
using hand_eye::Calibration;
using hand_eye::CalibrationOptions;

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

std::string matrix_csv(const Calibration &r) {
    std::ostringstream out;
    hand_eye::write_matrix(out, r);
    return out.str();
}

// The published matrix must be CSV with four rows of four values.
std::vector<double> parse_matrix(const std::string &csv) {
    std::vector<double> values;
    std::istringstream rows(csv);
    std::string row;
    while (std::getline(rows, row)) {
        std::istringstream fields(row);
        std::string field;
        std::size_t count = 0;
        while (std::getline(fields, field, ',')) {
            values.push_back(std::stod(field));
            ++count;
        }
        REQUIRE(count == 4);
    }
    REQUIRE(values.size() == 16);
    return values;
}

Eigen::Matrix4d as_matrix(const std::string &csv) {
    const auto values = parse_matrix(csv);
    Eigen::Matrix4d m;
    for (Eigen::Index row = 0; row < 4; ++row)
        for (Eigen::Index column = 0; column < 4; ++column)
            m(row, column) = values[row * 4 + column];
    return m;
}

// The path apps/calibrate.cpp takes: dataset -> calibrate -> write_matrix.
int run(const fs::path &dir, hand_eye::Mount mount) {
    try {
        CalibrationOptions options;
        options.mount = mount;
        matrix_csv(hand_eye::calibrate(hand_eye::dataset(dir), options));
        return 0;
    } catch (const std::exception &) {
        return 1;
    }
}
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
        REQUIRE(as_matrix(matrix_csv(r)).isApprox(identity, 1e-4));
        REQUIRE(r.camera_to_parent.matrix().isApprox(identity, 1e-5));
        REQUIRE(r.rmse_m < 1e-6);
        REQUIRE(r.matches > 0);
        REQUIRE(r.condition >= 1);
        REQUIRE(r.iterations >= 1);
        REQUIRE(run(dir, hand_eye::Mount::wrist) == 0);
    }

    // Fixed mount reads the same frames; the arm poses are inverted.
    auto frames = scratch / "frames";
    CalibrationOptions fixed;
    fixed.mount = hand_eye::Mount::fixed;
    REQUIRE(hand_eye::calibrate(hand_eye::dataset(frames), fixed).camera_to_parent.matrix()
                .allFinite());

    // Empty frames are reported per view instead of producing a matrix.
    auto truncated = scratch / "truncated";
    REQUIRE(fs::create_directories(truncated / "001"));
    for (auto name : {"pose.csv", "camera.csv", "depth.pgm"})
        std::ofstream(truncated / "001" / name);
    require_throws([&] { hand_eye::dataset(truncated); }, "an empty view directory");
    REQUIRE(run(truncated, hand_eye::Mount::wrist) == 1);

    // A pose row without its PCD file is a mismatch, not a silent skip.
    std::ofstream(frames / "RobotPoses.dat") << "0 0 0 0 0 0\n";
    require_throws([&] { hand_eye::dataset(frames); }, "a pose without a matching PCD");
    REQUIRE(run(frames, hand_eye::Mount::wrist) == 1);

    // One view cannot constrain the transform.
    auto single = scratch / "single";
    REQUIRE(fs::create_directories(single));
    fs::copy(frames / "001", single / "001");
    REQUIRE(fs::is_regular_file(single / "001" / "pose.csv"));
    REQUIRE(run(single, hand_eye::Mount::wrist) == 1);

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
