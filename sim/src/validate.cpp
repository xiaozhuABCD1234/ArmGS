#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {
bool read_json(const fs::path &path, json &out) {
    std::ifstream in(path);
    if (!in) return false;
    try {
        out = json::parse(in);
        return true;
    } catch (...) {
        return false;
    }
}

struct Matrix {
    double m[4][4]{};
};

Matrix parse_matrix(const json &rows) {
    Matrix out;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) out.m[r][c] = rows.at(r).at(c).get<double>();
    return out;
}

Eigen::Matrix4d to_eigen(const Matrix &m) {
    Eigen::Matrix4d out;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) out(r, c) = m.m[r][c];
    return out;
}

std::string png_size(const fs::path &path, int &width, int &height) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return "无法打开";
    unsigned char header[24] = {0};
    in.read(reinterpret_cast<char *>(header), 24);
    if (in.gcount() < 24) return "PNG 过短";
    static const unsigned char sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
    if (!std::equal(sig, sig + 8, header)) return "不是 PNG";
    width = (int(header[16]) << 24) | (int(header[17]) << 16) | (int(header[18]) << 8) | int(header[19]);
    height = (int(header[20]) << 24) | (int(header[21]) << 16) | (int(header[22]) << 8) | int(header[23]);
    return {};
}

std::vector<std::string> split_csv(const std::string &line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) out.push_back(item);
    return out;
}
} // namespace

int main(int argc, char **argv) {
    bool output_json = false;
    std::string dir_arg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--json") output_json = true;
        else if (arg == "--help" || arg == "-h") {
            std::cout << "用法: validate_dataset [--json] DATASET_DIR\n";
            return 0;
        } else dir_arg = arg;
    }
    if (dir_arg.empty()) {
        std::cerr << "缺少数据集目录\n";
        return 2;
    }
    const fs::path dir = dir_arg;
    json manifest, transforms;
    if (!read_json(dir / "manifest.json", manifest)) {
        std::cerr << "无法读取 " << (dir / "manifest.json") << "\n";
        return 1;
    }
    if (!read_json(dir / "transforms.json", transforms)) {
        std::cerr << "无法读取 " << (dir / "transforms.json") << "\n";
        return 1;
    }
    std::vector<std::string> problems;
    std::vector<std::string> warnings;
    auto &frames = transforms.at("frames");
    const auto &mf = manifest.at("frames");
    const int width = manifest.at("camera").at("width").get<int>();
    const int height = manifest.at("camera").at("height").get<int>();
    const double fx = manifest.at("camera").at("fx").get<double>();
    const double fy = manifest.at("camera").at("fy").get<double>();
    const double cx = manifest.at("camera").at("cx").get<double>();
    const double cy = manifest.at("camera").at("cy").get<double>();
    const Eigen::Vector3d target(manifest.at("target").at("center_m").at(0).get<double>(),
                                 manifest.at("target").at("center_m").at(1).get<double>(),
                                 manifest.at("target").at("center_m").at(2).get<double>());
    if (frames.size() != mf.size()) problems.push_back("transforms.json 与 manifest.json 帧数不一致");
    if (frames.empty()) problems.push_back("数据集没有帧");

    const Eigen::Matrix4d flip = [] {
        Eigen::Matrix4d f = Eigen::Matrix4d::Identity();
        f(1, 1) = -1;
        f(2, 2) = -1;
        return f;
    }();

    double max_reprojection_px = 0, mean_reprojection_px = 0;
    double max_aim_angle_deg = 0;
    double max_residual_m = 0, max_residual_rad = 0;
    double max_rigid_error = 0;
    std::set<double> elevations, azimuths;
    int checked = 0;
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto &frame = frames[i];
        const auto &meta = mf[i];
        const std::string image = frame.at("file_path").get<std::string>();
        const fs::path image_path = dir / image;
        if (!fs::is_regular_file(image_path)) {
            problems.push_back("缺少图像 " + image);
            continue;
        }
        int iw = 0, ih = 0;
        const std::string image_error = png_size(image_path, iw, ih);
        if (!image_error.empty()) problems.push_back(image + ": " + image_error);
        else if (iw != width || ih != height) problems.push_back(image + ": 尺寸与内参不一致");
        if (frame.value("w", 0) != width || frame.value("h", 0) != height)
            problems.push_back(image + ": transforms.json 的 w/h 不一致");
        const double tfx = frame.value("fl_x", 0.0), tfy = frame.value("fl_y", 0.0);
        if (std::abs(tfx - fx) > 1e-9 || std::abs(tfy - fy) > 1e-9)
            problems.push_back(image + ": transforms.json 的 fl_x/fl_y 与 manifest 不一致");
        const Eigen::Matrix4d gl = to_eigen(parse_matrix(frame.at("transform_matrix")));
        const Eigen::Matrix3d rotation = gl.block<3, 3>(0, 0);
        const double ortho = (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
        max_rigid_error = std::max(max_rigid_error, ortho);
        if (ortho > 1e-5) problems.push_back(image + ": transform_matrix 旋转块不正交");
        if (std::abs(rotation.determinant() - 1.0) > 1e-5) problems.push_back(image + ": 旋转块行列式不为 1");
        if ((gl.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-9)
            problems.push_back(image + ": transform_matrix 末行不是 0,0,0,1");

        const Eigen::Matrix4d optical = gl * flip;
        const Eigen::Vector3d camera = optical.block<3, 1>(0, 3);
        const Eigen::Vector3d manifest_camera(meta.at("camera_optical_xyz_m").at(0).get<double>(),
                                              meta.at("camera_optical_xyz_m").at(1).get<double>(),
                                              meta.at("camera_optical_xyz_m").at(2).get<double>());
        if ((camera - manifest_camera).norm() > 1e-5)
            problems.push_back(image + ": 位姿平移与 manifest 不一致");
        const Eigen::Vector3d in_camera = (optical.inverse() * target.homogeneous()).head<3>();
        if (!(in_camera.z() > 1e-6)) {
            problems.push_back(image + ": 目标位于相机后方");
            continue;
        }
        const double u = fx * in_camera.x() / in_camera.z();
        const double v = fy * in_camera.y() / in_camera.z();
        const double reprojection = std::hypot(u, v); // relative to principal point (cx, cy)
        // camera_optical follows the optical convention: +Z points forward.
        const Eigen::Vector3d forward = optical.block<3, 1>(0, 2);
        const double aim_angle = std::acos(std::clamp(forward.dot((target - camera).normalized()), -1.0, 1.0)) * 180.0 / M_PI;
        max_reprojection_px = std::max(max_reprojection_px, reprojection);
        max_aim_angle_deg = std::max(max_aim_angle_deg, aim_angle);
        mean_reprojection_px += reprojection;
        ++checked;
        const double residual_m = meta.value("residual_m", 0.0);
        const double residual_rad = meta.value("residual_rad", 0.0);
        max_residual_m = std::max(max_residual_m, residual_m);
        max_residual_rad = std::max(max_residual_rad, residual_rad);
        azimuths.insert(meta.value("azimuth_deg", 0.0));
        elevations.insert(meta.value("elevation_deg", 0.0));
    }
    if (checked > 0) mean_reprojection_px /= checked;

    // poses.csv consistency
    int pose_rows = 0;
    {
        std::ifstream in(dir / "poses.csv");
        std::string line;
        if (!in) warnings.push_back("缺少 poses.csv");
        else {
            std::getline(in, line);
            const auto header = split_csv(line);
            std::vector<std::string> row;
            while (std::getline(in, line)) {
                if (line.empty()) continue;
                row = split_csv(line);
                if (row.size() != header.size()) {
                    problems.push_back("poses.csv 第 " + std::to_string(pose_rows + 2) + " 行列数不一致");
                    break;
                }
                ++pose_rows;
            }
            if (pose_rows != static_cast<int>(frames.size()))
                problems.push_back("poses.csv 行数与 transforms.json 不一致");
        }
    }

    // Thresholds are framing/tracking quality gates, not GT pose accuracy: the
    // exported transform_matrix is the exact MuJoCo camera pose.
    if (max_reprojection_px > 12.0)
        problems.push_back("目标中心偏离光轴过大：最大 " + std::to_string(max_reprojection_px) + " px");
    if (max_residual_m > 0.005)
        warnings.push_back("跟踪残差最大 " + std::to_string(max_residual_m * 1000) + " mm > 5 mm");
    if (max_aim_angle_deg > 1.0)
        warnings.push_back("光轴指向误差最大 " + std::to_string(max_aim_angle_deg) + "° > 1°");

    const bool ok = problems.empty();
    if (output_json) {
        json report = {
            {"ok", ok},
            {"dataset", dir.string()},
            {"frames", frames.size()},
            {"checked", checked},
            {"images_ok", checked == static_cast<int>(frames.size())},
            {"camera", {{"width", width}, {"height", height}, {"fx", fx}, {"fy", fy}, {"cx", cx}, {"cy", cy}}},
            {"reprojection_px", {{"max", max_reprojection_px}, {"mean", mean_reprojection_px}}},
            {"aim_angle_deg", {{"max", max_aim_angle_deg}}},
            {"residual_m", {{"max", max_residual_m}}},
            {"residual_rad", {{"max", max_residual_rad}}},
            {"rigid_error", max_rigid_error},
            {"azimuth_range_deg", azimuths.empty() ? std::array<double, 2>{0, 0} : std::array<double, 2>{*azimuths.begin(), *azimuths.rbegin()}},
            {"azimuth_count", azimuths.size()},
            {"elevations_deg", std::vector<double>(elevations.begin(), elevations.end())},
            {"pose_rows", pose_rows},
            {"problems", problems},
            {"warnings", warnings}};
        std::cout << report.dump(2) << "\n";
    } else {
        std::cout << "数据集: " << dir.string() << "\n"
                  << "帧数: " << frames.size() << " (已检查 " << checked << ")\n"
                  << "目标中心重投影偏离光轴: 最大 " << std::fixed << std::setprecision(2) << max_reprojection_px
                  << " px，平均 " << mean_reprojection_px << " px\n"
                  << "光轴指向误差: 最大 " << std::setprecision(3) << max_aim_angle_deg << "°\n"
                  << "跟踪残差: 最大 " << std::setprecision(3) << max_residual_m * 1000 << " mm / "
                  << max_residual_rad << " rad\n"
                  << "位姿刚体误差: " << std::scientific << max_rigid_error << "\n"
                  << "覆盖: 方位 " << (azimuths.empty() ? 0.0 : *azimuths.begin()) << "°–"
                  << (azimuths.empty() ? 0.0 : *azimuths.rbegin()) << "°，" << azimuths.size() << " 个方位，"
                  << elevations.size() << " 层仰角\n";
        for (const auto &w : warnings) std::cout << "警告: " << w << "\n";
        for (const auto &p : problems) std::cout << "问题: " << p << "\n";
        std::cout << (ok ? "结果: 通过\n" : "结果: 失败\n");
    }
    return ok ? 0 : 1;
}
