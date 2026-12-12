#include "armgs/calibration_io.hpp"
#include <algorithm>
#include <bit>
#include <cctype>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <regex>
#include <sstream>
#include <string_view>

// Set by the Bazel target from module_version(); kept for standalone builds.
#ifndef ARMGS_VERSION
#define ARMGS_VERSION "unknown"
#endif

namespace armgs::hand_eye {
namespace {

using namespace Eigen;
namespace fs = std::filesystem;

void check(bool ok, const std::string &msg) {
    if (!ok)
        throw std::runtime_error(msg);
}
std::ifstream open_file(const fs::path &path) {
    std::ifstream f(path, std::ios::binary);
    check(f.good(), "cannot open " + path.string());
    return f;
}
std::string line(std::istream &f) {
    std::string s;
    check(bool(std::getline(f, s)), "unexpected end of file");
    if (s.ends_with('\r'))
        s.pop_back();
    return s;
}
std::vector<double> numbers(std::string s, size_t n) {
    if (s.ends_with(','))
        s.pop_back();
    if (s.find(',') != std::string::npos) {
        check(std::count(s.begin(), s.end(), ',') == static_cast<std::ptrdiff_t>(n - 1),
              "wrong CSV field count");
        std::replace(s.begin(), s.end(), ',', ' ');
    }
    std::istringstream in(s);
    std::vector<double> v(n);
    for (auto &x : v)
        check(bool(in >> x) && std::isfinite(x), "expected finite numbers");
    check((in >> std::ws).eof(), "extra field");
    return v;
}
Pose pose(const std::vector<double> &v, bool legacy = false) {
    Pose t = Pose::Identity();
    auto r = v.data() + (legacy ? 0 : 3);
    t.linear() = (AngleAxisd(r[2], Vector3d::UnitZ()) * AngleAxisd(r[1], Vector3d::UnitY()) *
                  AngleAxisd(r[0], Vector3d::UnitX()))
                     .matrix();
    t.translation() = Map<const Vector3d>(v.data() + (legacy ? 3 : 0)) * (legacy ? 0.001 : 1.);
    return t;
}
} // namespace
ViewMetadata read_metadata(const fs::path &dir) {
    auto p = open_file(dir / "pose.csv");
    check(line(p) == "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us",
          "expected PiPER pose header");
    auto transform = pose(numbers(line(p), 8));
    check((p >> std::ws).eof(), "expected one pose");
    auto f = open_file(dir / "camera.csv");
    check(line(f) == "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us",
          "invalid camera header");
    auto c = numbers(line(f), 9);
    check((f >> std::ws).eof() && c[0] >= 1 && c[1] >= 1 && c[0] <= 16384 && c[1] <= 16384 &&
              std::floor(c[0]) == c[0] && std::floor(c[1]) == c[1] && c[2] > 0 && c[3] > 0 && c[6] > 0,
          "invalid camera metadata");
    return {transform, int(c[0]), int(c[1]), c[2], c[3], c[4], c[5], c[6]};
}
namespace {
Observation frame(const fs::path &dir) {
    auto meta = read_metadata(dir);
    Observation view{meta.base_from_ee, {}};
    auto depth = open_file(dir / "depth.pgm");
    int w, h;
    check(line(depth) == "P5" && (depth >> w >> h) && w == meta.width && h == meta.height && line(depth).empty() &&
              line(depth) == "65535",
          "invalid G305 depth metadata");
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            int hi = depth.get(), lo = depth.get();
            if (lo < 0)
                throw std::runtime_error("truncated depth image");
            double z = (hi * 256 + lo) * meta.mm_per_unit * 0.001;
            if (z > 0)
                view.points.emplace_back((x - meta.cx) * z / meta.fx, (y - meta.cy) * z / meta.fy, z);
        }
    return view;
}

std::map<unsigned long, fs::path> numbered_views(const fs::path &dir) {
    std::map<unsigned long, fs::path> files;
    for (auto &file : fs::directory_iterator(dir)) {
        auto name = file.path().filename().string();
        if (name.find_first_not_of("0123456789") != std::string::npos)
            continue;
        check(files.emplace(std::stoul(name), file.path()).second, "duplicate view index");
    }
    return files;
}

// Session directories in batch order. Capture writes session_NNN/MMM, but the
// reader also accepts the older flat MMM layout when no session exists.
std::vector<fs::path> session_dirs(const fs::path &root) {
    std::map<unsigned long, fs::path> found;
    for (auto &entry : fs::directory_iterator(root)) {
        auto name = entry.path().filename().string();
        if (!name.starts_with("session_"))
            continue;
        auto suffix = name.substr(std::char_traits<char>::length("session_"));
        check(!suffix.empty() && suffix.find_first_not_of("0123456789") == std::string::npos,
              "invalid session directory: " + name);
        check(entry.is_directory() && !entry.is_symlink(), "session is not a directory: " + name);
        check(found.emplace(std::stoul(suffix), entry.path()).second,
              "duplicate session: " + name);
    }
    std::vector<fs::path> dirs;
    for (auto &[id, path] : found)
        dirs.push_back(path);
    return dirs;
}

// Restrict the binary layout to float32 XYZ, optionally with PCL alignment padding.
Cloud pcd(const fs::path &path) {
    auto f = open_file(path);
    std::map<std::string, std::string> fields;
    while (!fields.contains("DATA")) {
        std::istringstream row(line(f));
        std::string key, value, token;
        if (!(row >> key) || key.starts_with('#'))
            continue;
        while (row >> token)
            value += (value.empty() ? "" : " ") + token;
        fields[key] = value;
    }
    bool pad = fields["FIELDS"] == "x y z _";
    check((pad || fields["FIELDS"] == "x y z") && fields["SIZE"] == (pad ? "4 4 4 1" : "4 4 4") &&
              fields["TYPE"] == (pad ? "F F F U" : "F F F") &&
              (!fields.contains("COUNT") || fields["COUNT"] == (pad ? "1 1 1 4" : "1 1 1")),
          "unsupported PCD layout");
    bool binary = fields["DATA"] == "binary";
    check((binary && std::endian::native == std::endian::little) ||
              (!pad && fields["DATA"] == "ascii"),
          "unsupported PCD encoding");
    double count = numbers(fields["POINTS"], 1)[0];
    check(count >= 6 && count <= 50000000 && count == std::floor(count), "invalid PCD size");
    Cloud points;
    for (size_t i = 0; i < count; ++i) {
        float v[4];
        if (binary)
            f.read(reinterpret_cast<char *>(v), pad ? 16 : 12);
        else
            f >> v[0] >> v[1] >> v[2];
        if (!f)
            throw std::runtime_error("invalid PCD payload");
        Vector3d xyz(v[0], v[1], v[2]);
        if (xyz.allFinite())
            points.push_back(xyz);
    }
    check(binary ? f.peek() == EOF : (f >> std::ws).eof(), "extra PCD data");
    return points;
}
} // namespace
std::vector<Observation> dataset(const fs::path &dir) {
    bool legacy = fs::exists(dir / "RobotPoses.dat");
    std::map<unsigned long, fs::path> files;
    if (legacy) {
        std::regex pattern(R"(view([0-9]+)d?\.pcd)");
        for (auto &file : fs::directory_iterator(dir)) {
            auto name = file.path().filename().string();
            std::smatch m;
            if (std::regex_match(name, m, pattern))
                check(files.emplace(std::stoul(m[1]), file.path()).second, "duplicate view index");
        }
    } else {
        auto batches = session_dirs(dir);
        if (batches.empty())
            files = numbered_views(dir);
        else
            for (auto &batch : batches)
                for (auto &[id, path] : numbered_views(batch))
                    check(files.emplace(id, path).second, "duplicate view index");
    }
    std::vector<Observation> views;
    std::ifstream poses;
    if (legacy)
        poses = open_file(dir / "RobotPoses.dat");
    for (auto &[id, path] : files) {
        try {
            if (legacy) {
                check(id == views.size() + 1, "expected consecutive PCD indices from 1");
                views.push_back({pose(numbers(line(poses), 6), true), pcd(path)});
            } else
                views.push_back(frame(path));
        } catch (const std::exception &e) {
            throw std::runtime_error(path.string() + ": " + e.what());
        }
    }
    if (legacy)
        check((poses >> std::ws).eof(), "extra robot poses");
    return views;
}

Pose parse_initial(const std::string &value) { return pose(numbers(value, 6)); }
double parse_number(const std::string &value) { return numbers(value, 1)[0]; }

std::vector<std::string> session_names(const fs::path &root) {
    std::vector<std::string> names;
    for (const auto &dir : session_dirs(root))
        names.push_back(dir.filename().string());
    return names;
}

namespace {
using nlohmann::json;
using nlohmann::ordered_json;

constexpr auto schema = "armgs.handeye/1";
constexpr auto child_frame = "camera";

std::string utc_now() {
    const std::time_t now = std::time(nullptr);
    std::tm parts{};
    check(gmtime_r(&now, &parts) != nullptr, "cannot read the system clock");
    char text[32];
    check(std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%SZ", &parts) > 0,
          "cannot format the system clock");
    return text;
}

bool utc_timestamp(const std::string &text) {
    if (text.size() != 20 || text[4] != '-' || text[7] != '-' || text[10] != 'T' ||
        text[13] != ':' || text[16] != ':' || text[19] != 'Z')
        return false;
    for (std::size_t i : {0, 1, 2, 3, 5, 6, 8, 9, 11, 12, 14, 15, 17, 18})
        if (!std::isdigit(static_cast<unsigned char>(text[i])))
            return false;
    return true;
}

bool session_name(const std::string &name) {
    constexpr std::string_view prefix = "session_";
    return name.size() > prefix.size() && name.starts_with(prefix) &&
           name.find_first_not_of("0123456789", prefix.size()) == std::string::npos;
}

const json &member(const json &doc, const char *key) {
    check(doc.is_object(), "calibration must be a JSON object");
    const auto found = doc.find(key);
    check(found != doc.end(), std::string("missing field: ") + key);
    return *found;
}

std::string text_field(const json &doc, const char *key) {
    const auto &value = member(doc, key);
    check(value.is_string(), std::string("expected a string: ") + key);
    const auto text = value.get<std::string>();
    check(!text.empty(), std::string("expected a non-empty string: ") + key);
    return text;
}

double number_field(const json &doc, const char *key) {
    const auto &value = member(doc, key);
    check(value.is_number(), std::string("expected a number: ") + key);
    const double number = value.get<double>();
    check(std::isfinite(number), std::string("expected a finite number: ") + key);
    return number;
}

std::size_t count_field(const json &doc, const char *key) {
    const auto &value = member(doc, key);
    check(value.is_number_unsigned() || value.is_number_integer(),
          std::string("expected an integer: ") + key);
    if (value.is_number_unsigned())
        return value.get<std::size_t>();
    const auto number = value.get<long long>();
    check(number >= 0, std::string("expected a non-negative integer: ") + key);
    return static_cast<std::size_t>(number);
}

bool flag_field(const json &doc, const char *key) {
    const auto &value = member(doc, key);
    check(value.is_boolean(), std::string("expected true or false: ") + key);
    return value.get<bool>();
}
} // namespace

const char *parent_frame(Mount mount) { return mount == Mount::wrist ? "ee" : "base"; }

void write_calibration(std::ostream &out, const Calibration &r, const Source &source) {
    check(r.views >= 3, "calibration needs at least three views");
    check(r.matches >= 1, "calibration needs at least one match");
    check(std::isfinite(r.rmse_m) && r.rmse_m >= 0, "invalid rmse");
    check(std::isfinite(r.condition) && r.condition >= 1, "invalid condition number");
    check(!source.root.empty(), "calibration source root is empty");
    for (const auto &session : source.sessions)
        check(session_name(session), "invalid session name: " + session);
    ordered_json matrix = ordered_json::array();
    for (Eigen::Index row = 0; row < 4; ++row) {
        ordered_json values = ordered_json::array();
        for (Eigen::Index column = 0; column < 4; ++column)
            values.push_back(r.camera_to_parent.matrix()(row, column));
        matrix.push_back(std::move(values));
    }
    ordered_json doc;
    doc["schema"] = schema;
    doc["created_utc"] = utc_now();
    doc["mount"] = r.mount == Mount::wrist ? "wrist" : "fixed";
    doc["parent_frame"] = parent_frame(r.mount);
    doc["child_frame"] = child_frame;
    doc["units"] = "m";
    doc["row_major"] = true;
    doc["matrix"] = std::move(matrix);
    doc["stats"] = ordered_json{{"views", r.views},
                                {"matches", r.matches},
                                {"iterations", r.iterations},
                                {"rmse_m", r.rmse_m},
                                {"condition", r.condition}};
    doc["input"] = ordered_json{{"root", source.root}, {"sessions", source.sessions}};
    doc["tool"] = ordered_json{{"name", "armgs"}, {"version", ARMGS_VERSION}};
    out << doc.dump(2) << '\n';
}

CalibrationFile read_calibration(std::istream &in) {
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    json doc;
    try {
        doc = json::parse(text);
    } catch (const json::exception &e) {
        throw std::runtime_error(std::string("invalid calibration JSON: ") + e.what());
    }
    if (!doc.is_object())
        throw std::runtime_error("calibration must be a JSON object");
    const auto version = text_field(doc, "schema");
    check(version == schema, "unsupported calibration schema: " + version);
    CalibrationFile file;
    file.created_utc = text_field(doc, "created_utc");
    check(utc_timestamp(file.created_utc), "created_utc must be a UTC timestamp");
    const auto mount = text_field(doc, "mount");
    if (mount == "wrist")
        file.calibration.mount = Mount::wrist;
    else if (mount == "fixed")
        file.calibration.mount = Mount::fixed;
    else
        throw std::runtime_error("mount must be wrist or fixed");
    const auto parent = text_field(doc, "parent_frame");
    check(parent == parent_frame(file.calibration.mount),
          "mount=" + mount + " requires parent_frame=" + parent_frame(file.calibration.mount));
    check(text_field(doc, "child_frame") == child_frame, "child_frame must be camera");
    check(text_field(doc, "units") == "m", "units must be m");
    check(flag_field(doc, "row_major"), "matrix must be row major");

    const auto &matrix = member(doc, "matrix");
    check(matrix.is_array() && matrix.size() == 4, "matrix must have four rows");
    Eigen::Matrix4d transform;
    for (Eigen::Index row = 0; row < 4; ++row) {
        const auto &values = matrix[static_cast<std::size_t>(row)];
        check(values.is_array() && values.size() == 4, "each matrix row must have four values");
        for (Eigen::Index column = 0; column < 4; ++column) {
            const auto &value = values[static_cast<std::size_t>(column)];
            check(value.is_number() && std::isfinite(value.get<double>()),
                  "matrix values must be finite numbers");
            transform(row, column) = value.get<double>();
        }
    }
    check((transform.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() <= 1e-12,
          "matrix bottom row must be 0,0,0,1");
    const Eigen::Matrix3d rotation = transform.topLeftCorner<3, 3>();
    check((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() <=
              1e-6,
          "matrix rotation is not orthonormal");
    check(rotation.determinant() > 0, "matrix rotation is not a proper rotation");
    file.calibration.camera_to_parent.linear() = rotation;
    file.calibration.camera_to_parent.translation() = transform.topRightCorner<3, 1>();

    const auto &stats = member(doc, "stats");
    check(stats.is_object(), "stats must be an object");
    file.calibration.views = count_field(stats, "views");
    file.calibration.matches = count_field(stats, "matches");
    const auto iterations = count_field(stats, "iterations");
    check(iterations <= static_cast<std::size_t>(std::numeric_limits<int>::max()),
          "iterations is out of range");
    file.calibration.iterations = static_cast<int>(iterations);
    file.calibration.rmse_m = number_field(stats, "rmse_m");
    file.calibration.condition = number_field(stats, "condition");
    check(file.calibration.views >= 3, "calibration needs at least three views");
    check(file.calibration.matches >= 1, "calibration needs at least one match");
    check(file.calibration.iterations >= 1, "calibration needs at least one iteration");
    check(file.calibration.rmse_m >= 0, "rmse_m must be non-negative");
    check(file.calibration.condition >= 1, "condition must be at least one");

    const auto &input = member(doc, "input");
    check(input.is_object(), "input must be an object");
    file.source.root = text_field(input, "root");
    const auto &sessions = member(input, "sessions");
    check(sessions.is_array(), "input.sessions must be an array");
    for (const auto &session : sessions) {
        check(session.is_string(), "input.sessions must contain strings");
        const auto name = session.get<std::string>();
        check(session_name(name), "invalid session name: " + name);
        file.source.sessions.push_back(name);
    }

    const auto &tool = member(doc, "tool");
    check(tool.is_object(), "tool must be an object");
    file.tool_name = text_field(tool, "name");
    file.tool_version = text_field(tool, "version");
    return file;
}

CalibrationFile load_calibration(const fs::path &path) {
    std::ifstream file(path, std::ios::binary);
    check(file.good(), "cannot open " + path.string());
    try {
        return read_calibration(file);
    } catch (const std::exception &e) {
        throw std::runtime_error(path.string() + ": " + e.what());
    }
}
} // namespace armgs::hand_eye
