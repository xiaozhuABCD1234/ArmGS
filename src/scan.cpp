#include "armgs/scan.hpp"
#include <fstream>
#include <nlohmann/json.hpp>

namespace armgs {
namespace fs = std::filesystem;
namespace {
fs::path prepare(const fs::path &root, hand_eye::Mount mount) {
    if (mount != hand_eye::Mount::wrist)
        throw std::invalid_argument("expected wrist calibration");
    if (!fs::create_directories(root))
        throw std::invalid_argument("choose a new output directory");
    return root;
}

bool near(const hand_eye::Pose &a, const hand_eye::Pose &b, double metres, double radians) {
    auto delta = a.inverse() * b;
    return delta.translation().norm() <= metres &&
           Eigen::AngleAxisd(delta.linear()).angle() <= radians;
}
} // namespace

Scan::Scan(fs::path output, const hand_eye::Calibration &calibration)
    : root(prepare(output, calibration.mount)), wrist(calibration.camera_to_parent), session(root) {
}

bool Scan::covered(const Pose &ee) const {
    const auto camera = base_from_ee(ee) * wrist;
    for (const auto &v : views)
        if (near(v.camera, camera, 0.01, 0.035))
            return true;
    return false;
}

bool Scan::poll(Camera &camera, const std::function<Pose()> &read) {
    auto sample = read();
    auto ee = base_from_ee(sample);
    if (!anchor || sample.host_us <= anchor->host_us ||
        !near(base_from_ee(*anchor), ee, 0.0005, 0.002)) {
        anchor = sample;
        return false;
    }
    if (sample.host_us - anchor->host_us < 500000)
        return false;
    auto candidate = ee * wrist;
    for (const auto &v : views)
        if (near(v.camera, candidate, 0.01, 0.035))
            return false;

    anchor.reset();
    Frame frame;
    Pose last{};
    fs::path dir;
    try {
        dir = session.capture(
            camera,
            [&] {
                last = read();
                if (!near(ee, base_from_ee(last), 0.0005, 0.002))
                    throw MotionDetected("moved during capture");
                return last;
            },
            &frame);
    } catch (const MotionDetected &) {
        return false;
    }
    views.push_back({(dir / "color.ppm").lexically_relative(root),
                     base_from_ee(last) * wrist,
                     {frame.width, frame.height},
                     frame.fx,
                     frame.fy,
                     frame.cx,
                     frame.cy});
    publish();
    return true;
}

void Scan::publish() const {
    using nlohmann::json;
    json frames = json::array();
    for (const auto &v : views) {
        // Optical (+Y down, +Z forward) to OpenGL camera axes.
        Eigen::Matrix4d matrix = v.camera.matrix();
        matrix.middleCols<2>(1) *= -1;
        json rows = json::array();
        for (int i = 0; i < 4; ++i)
            rows.push_back({matrix(i, 0), matrix(i, 1), matrix(i, 2), matrix(i, 3)});
        frames.push_back({{"file_path", v.image.generic_string()},
                          {"transform_matrix", rows},
                          {"w", v.resolution.width},
                          {"h", v.resolution.height},
                          {"fl_x", v.fx},
                          {"fl_y", v.fy},
                          {"cx", v.cx},
                          {"cy", v.cy}});
    }
    auto tmp = root / "transforms.json.tmp";
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(tmp);
    out << json{{"camera_model", "OPENCV"}, {"frames", std::move(frames)}}.dump(2) << '\n';
    out.close();
    fs::rename(tmp, root / "transforms.json");
}
} // namespace armgs
