#include "armgs/capture_session.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>
#include <unistd.h>

namespace armgs {
namespace fs = std::filesystem;
namespace {
constexpr auto session_prefix = "session_";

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

bool digits(const std::string &s) {
    return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
}

// Zero padded to at least three digits so directory names sort as expected.
std::string indexed(std::string_view prefix, unsigned long id) {
    std::ostringstream name;
    name << prefix << std::setw(3) << std::setfill('0') << id;
    return name.str();
}

bool empty(const fs::path &dir) { return fs::directory_iterator(dir) == fs::directory_iterator(); }

} // namespace
hand_eye::Pose base_from_ee(const Pose &p) {
    for (double v : p.values)
        if (!std::isfinite(v))
            throw std::runtime_error("invalid pose");
    auto t = hand_eye::Pose::Identity();
    t.translation() = Eigen::Map<const Eigen::Vector3d>(p.values);
    using namespace Eigen;
    t.linear() =
        (AngleAxisd(p.values[5], Vector3d::UnitZ()) * AngleAxisd(p.values[4], Vector3d::UnitY()) *
         AngleAxisd(p.values[3], Vector3d::UnitX()))
            .matrix();
    return t;
}
void check_motion(const Pose &a, const Pose &b) {
    auto delta = base_from_ee(a).inverse() * base_from_ee(b);
    if (delta.translation().norm() > 0.0005 || Eigen::AngleAxisd(delta.linear()).angle() > 0.002)
        throw MotionDetected("pose changed >0.5 mm or >0.002 rad; hold still and retry");
}
CaptureSession::CaptureSession(fs::path path) : root(std::move(path)) {
    fs::create_directories(root);
    if (fs::exists(root / "RobotPoses.dat"))
        throw std::runtime_error("choose a non-PCD directory");
    for (const auto &entry : fs::directory_iterator(root)) {
        auto name = entry.path().filename().string();
        if (name.starts_with(session_prefix)) {
            auto suffix = name.substr(std::char_traits<char>::length(session_prefix));
            if (!digits(suffix) || suffix.size() > 9 || entry.is_symlink() ||
                !entry.is_directory() || !batches.emplace(std::stoul(suffix), entry.path()).second)
                throw std::runtime_error("invalid or duplicate session: " + name);
        } else if (digits(name)) {
            throw std::runtime_error("view " + name + " is outside a session; move it into " +
                                     (root / "session_001").string());
        }
    }
    for (const auto &batch : batches) {
        const auto &dir = batch.second;
        // Directory order is arbitrary, so views are numbered after sorting.
        std::map<unsigned long, fs::path> views;
        for (const auto &entry : fs::directory_iterator(dir)) {
            auto name = entry.path().filename().string();
            if (!digits(name))
                continue;
            if (name.size() > 9 || entry.is_symlink() || !entry.is_directory())
                throw std::runtime_error("invalid view: " + name);
            views.emplace(std::stoul(name), entry.path());
        }
        for (const auto &view : views) {
            auto id = view.first;
            auto name = view.second.filename().string();
            // Views are numbered without gaps from 001 so undo and resume stay
            // unambiguous even across sessions.
            if (id != frames.size() + 1)
                throw std::runtime_error("expected view " + indexed("", frames.size() + 1) +
                                         " in " + dir.filename().string() + ", found " + name);
            frames.emplace(id, view.second);
            for (auto file : {"pose.csv", "color.ppm", "depth.pgm", "camera.csv"}) {
                auto p = view.second / file;
                if (!fs::is_regular_file(p) || !fs::file_size(p))
                    throw std::runtime_error("incomplete view: " + p.string());
            }
        }
    }
    if (!batches.empty())
        active = batches.rbegin()->second;
}
fs::path CaptureSession::new_session() {
    // Pressing N again before capturing must not leave empty batches behind.
    if (!active.empty() && empty(active))
        return active;
    if (!batches.empty() && batches.rbegin()->first == std::numeric_limits<unsigned long>::max())
        throw std::overflow_error("session index overflow");
    auto id = batches.empty() ? 1UL : batches.rbegin()->first + 1;
    auto dir = root / indexed(session_prefix, id);
    if (!fs::create_directory(dir))
        throw std::runtime_error("cannot create session " + dir.string());
    batches.emplace(id, dir);
    active = dir;
    return dir;
}
fs::path CaptureSession::ensure_session() { return active.empty() ? new_session() : active; }
fs::path CaptureSession::capture(Camera &camera, const std::function<Pose()> &read, Frame *saved) {
    auto last = frames.empty() ? 0UL : frames.rbegin()->first;
    if (last == std::numeric_limits<unsigned long>::max())
        throw std::overflow_error("view index overflow");
    auto name = indexed("", last + 1);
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
    // Write the whole view first so a batch directory only appears next to a
    // complete record. Creating it earlier would leave junk after a failure.
    auto target = fs::path();
    {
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
        bool first_in_batch = active.empty();
        auto batch = ensure_session();
        target = batch / name;
        if (renameat2(AT_FDCWD, view.c_str(), AT_FDCWD, target.c_str(), RENAME_NOREPLACE)) {
            auto error = errno;
            if (first_in_batch) {
                std::error_code ec;
                fs::remove(batch, ec);
            }
            throw std::system_error(error, std::generic_category(), "publish view");
        }
    }
    frames.emplace(last + 1, target);
    if (saved)
        *saved = std::move(frame);
    return target;
}
void CaptureSession::export_3dgs(const fs::path &destination,
                                 const hand_eye::Calibration &calibration) const {
    if (frames.empty() || calibration.mount != hand_eye::Mount::wrist)
        throw std::runtime_error("3DGS requires captured views and wrist calibration");
    auto target = fs::absolute(destination).lexically_normal();
    if (!target.has_filename())
        target = target.parent_path();
    if (fs::exists(target))
        throw std::runtime_error("dataset already exists: " + target.string());
    fs::create_directories(target.parent_path());
    Scratch tmp(target.parent_path());
    auto dataset = tmp.dir / "dataset";
    fs::create_directories(dataset / "images");
    using nlohmann::json;
    json doc{{"camera_model", "OPENCV"}, {"frames", json::array()}};
    for (const auto &[id, dir] : frames) {
        auto meta = hand_eye::read_metadata(dir);
        auto image = dir / "color.ppm";
        std::ifstream input(image, std::ios::binary);
        auto header = "P6\n" + std::to_string(meta.width) + " " +
                      std::to_string(meta.height) + "\n255\n";
        std::string actual(header.size(), '\0');
        if (!input.read(actual.data(), actual.size()) || actual != header ||
            fs::file_size(image) != header.size() + 3ULL * meta.width * meta.height)
            throw std::runtime_error("invalid RGB image: " + image.string());
        auto path = "images/" + indexed("frame_", id) + ".ppm";
        fs::copy_file(image, dataset / path);
        Eigen::Matrix4d matrix = (meta.base_from_ee * calibration.camera_to_parent).matrix();
        matrix.middleCols<2>(1) *= -1;
        json rows = json::array();
        for (int row = 0; row < 4; ++row)
            rows.push_back({matrix(row, 0), matrix(row, 1), matrix(row, 2), matrix(row, 3)});
        doc["frames"].push_back({{"file_path", path}, {"transform_matrix", rows},
                                 {"w", meta.width}, {"h", meta.height}, {"fl_x", meta.fx},
                                 {"fl_y", meta.fy}, {"cx", meta.cx}, {"cy", meta.cy}});
    }
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(dataset / "transforms.json");
    out << doc.dump(2) << '\n';
    out.close();
    if (renameat2(AT_FDCWD, dataset.c_str(), AT_FDCWD, target.c_str(), RENAME_NOREPLACE))
        throw std::system_error(errno, std::generic_category(), "publish dataset");
}
fs::path CaptureSession::undo() {
    if (frames.empty())
        throw std::runtime_error("no views");
    auto last = std::prev(frames.end());
    auto batch = last->second.parent_path();
    auto name = (batch / ".undo-XXXXXX").string();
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
    hand_eye::Source source;
    source.root = root.string();
    for (const auto &batch : batches)
        source.sessions.push_back(batch.second.filename().string());
    Scratch tmp(root);
    auto path = tmp.dir / "handeye.json";
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path);
    hand_eye::write_calibration(out, r, source);
    out.close();
    fs::rename(path, root / "handeye.json");
    return r;
}
} // namespace armgs
