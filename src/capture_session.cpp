#include "armgs/capture_session.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unistd.h>

namespace armgs {
namespace fs = std::filesystem;
namespace {
// Temporary files live on the same filesystem as the final directory.
struct Scratch {
    fs::path dir;
    explicit Scratch(const fs::path &root) {
        auto name = (root / ".capture-XXXXXX").string();
        if (!mkdtemp(name.data()))
            throw std::system_error(errno, std::generic_category(), "mkdtemp");
        dir = name;
    }
    ~Scratch() {
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
};

Eigen::Matrix3d rotation(const Pose &p) {
    using namespace Eigen;
    return (AngleAxisd(p.values[5], Vector3d::UnitZ()) *
            AngleAxisd(p.values[4], Vector3d::UnitY()) * AngleAxisd(p.values[3], Vector3d::UnitX()))
        .matrix();
}
void check_motion(const Pose &a, const Pose &b) {
    for (auto p : {&a, &b})
        for (double v : p->values)
            if (!std::isfinite(v))
                throw std::runtime_error("invalid pose");
    double distance =
        (Eigen::Map<const Eigen::Vector3d>(a.values) - Eigen::Map<const Eigen::Vector3d>(b.values))
            .norm();
    double angle = Eigen::AngleAxisd(rotation(a).transpose() * rotation(b)).angle();
    if (distance > 0.0005 || angle > 0.002)
        throw std::runtime_error("pose changed >0.5 mm or >0.002 rad; hold still and retry");
}
} // namespace
CaptureSession::CaptureSession(fs::path path) : root(std::move(path)) {
    fs::create_directories(root);
    if (fs::exists(root / "RobotPoses.dat"))
        throw std::runtime_error("choose a non-PCD directory");
    for (const auto &entry : fs::directory_iterator(root)) {
        auto name = entry.path().filename().string();
        if (name.find_first_not_of("0123456789") != std::string::npos)
            continue;
        if (entry.is_symlink() || !entry.is_directory() ||
            !frames.emplace(std::stoul(name), entry.path()).second)
            throw std::runtime_error("invalid or duplicate view: " + name);
        for (auto file : {"pose.csv", "color.ppm", "depth.pgm", "camera.csv"}) {
            auto p = entry.path() / file;
            if (!fs::is_regular_file(p) || !fs::file_size(p))
                throw std::runtime_error("incomplete view: " + p.string());
        }
    }
}
fs::path CaptureSession::capture(Camera &camera, const std::function<Pose()> &read) {
    auto last = frames.empty() ? 0UL : frames.rbegin()->first;
    if (last == std::numeric_limits<unsigned long>::max())
        throw std::overflow_error("view index overflow");
    std::ostringstream name;
    name << std::setw(3) << std::setfill('0') << last + 1;
    auto target = root / name.str();
    auto before = read();
    camera.start();
    Frame frame;
    try {
        camera.capture(); // discard startup frame
        frame = camera.capture();
    } catch (...) {
        camera.stop();
        throw;
    }
    camera.stop();
    auto after = read();
    check_motion(before, after);
    if (!(frame.fx > 0 && frame.fy > 0 && frame.mm_per_unit > 0) ||
        !std::isfinite(frame.fx + frame.fy + frame.cx + frame.cy + frame.mm_per_unit))
        throw std::runtime_error("invalid camera intrinsics");
    size_t valid = 0;
    for (size_t i = 1; i < frame.depth_le.size(); i += 2)
        valid += frame.depth_le[i] || frame.depth_le[i - 1];
    if (valid < 6)
        throw std::runtime_error("not enough valid depth pixels");
    Scratch tmp(root);
    auto view = tmp.dir / "view";
    save_frame(frame, view);
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(view / "pose.csv");
    out << "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n" << std::setprecision(17);
    for (double v : after.values)
        out << v << ',';
    out << after.can_us << ',' << after.host_us << '\n';
    out.close();
    if (renameat2(AT_FDCWD, view.c_str(), AT_FDCWD, target.c_str(), RENAME_NOREPLACE))
        throw std::system_error(errno, std::generic_category(), "publish view");
    frames.emplace(last + 1, target);
    return target;
}
fs::path CaptureSession::undo() {
    if (frames.empty())
        throw std::runtime_error("no views");
    auto last = std::prev(frames.end());
    auto name = (root / ".undo-XXXXXX").string();
    if (!mkdtemp(name.data()))
        throw std::system_error(errno, std::generic_category(), "undo");
    auto target = fs::path(name) / last->second.filename();
    fs::rename(last->second, target);
    frames.erase(last);
    return target;
}
hand_eye::Calibration CaptureSession::solve(const hand_eye::CalibrationOptions &options) {
    if (size() < 3)
        throw std::runtime_error("need at least three views");
    auto r = hand_eye::calibrate(hand_eye::dataset(root), options);
    Scratch tmp(root);
    auto path = tmp.dir / "matrix.csv";
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path);
    hand_eye::write_matrix(out, r);
    out.close();
    fs::rename(path, root / "handeye_matrix.csv");
    return r;
}
} // namespace armgs
