// Command-line contracts for the armgs, calibrate and calibrate_capture binaries.
// Each binary runs as a child process so exit codes and streams are observed
// exactly as a user would see them.
#include "support.hpp"
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace {
namespace fs = std::filesystem;
using namespace armgs::test;

std::string read(const fs::path &path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

struct Result {
    int status;
    std::string out;
    std::string err;
};

// Runs `binary args...`, feeding `input` on stdin.
Result run(const fs::path &binary, const std::vector<std::string> &args, std::string_view input,
           const fs::path &scratch) {
    const auto input_path = scratch / "stdin";
    const auto out_path = scratch / "stdout";
    const auto err_path = scratch / "stderr";
    std::ofstream(input_path, std::ios::binary) << input;

    posix_spawn_file_actions_t actions;
    REQUIRE(posix_spawn_file_actions_init(&actions) == 0);
    auto open = [&](const fs::path &path, int flags, int target) {
        REQUIRE(posix_spawn_file_actions_addopen(&actions, target, path.c_str(), flags, 0644) == 0);
    };
    open(input_path, O_RDONLY, STDIN_FILENO);
    open(out_path, O_WRONLY | O_CREAT | O_TRUNC, STDOUT_FILENO);
    open(err_path, O_WRONLY | O_CREAT | O_TRUNC, STDERR_FILENO);

    std::vector<std::string> storage{binary.string()};
    storage.insert(storage.end(), args.begin(), args.end());
    std::vector<char *> argv;
    for (auto &item : storage)
        argv.push_back(item.data());
    argv.push_back(nullptr);

    pid_t pid = -1;
    const int spawned = posix_spawn(&pid, binary.c_str(), &actions, nullptr, argv.data(), environ);
    posix_spawn_file_actions_destroy(&actions);
    REQUIRE(spawned == 0);

    int raw = 0;
    REQUIRE(waitpid(pid, &raw, 0) == pid);
    return {WIFEXITED(raw) ? WEXITSTATUS(raw) : -1, read(out_path), read(err_path)};
}

std::size_t lines(const std::string &text) {
    std::size_t count = 0;
    for (char c : text)
        count += c == '\n';
    return count;
}
} // namespace

int main() {
    const char *plan_bin = std::getenv("ARMGS_BIN");
    const char *calibrate_bin = std::getenv("CALIBRATE_BIN");
    const char *capture_bin = std::getenv("CALIBRATE_CAPTURE_BIN");
    REQUIRE(plan_bin && calibrate_bin && capture_bin);
    TempDir scratch("armgs-commands");
    const auto io = scratch / "io";
    REQUIRE(fs::create_directories(io));

    // armgs --preview prints a header plus one row per planned view.
    const auto preview = run(plan_bin, {"--preview"}, "", io);
    REQUIRE(preview.status == 0);
    REQUIRE(preview.out.starts_with("azimuth_deg,elevation_deg\n"));
    REQUIRE(lines(preview.out) == 145); // header plus 144 views
    REQUIRE(preview.err.find("144 views") != std::string::npos);

    // Unknown flags are a usage error, not a silent success.
    REQUIRE(run(plan_bin, {"--invalid"}, "", io).status == 2);
    REQUIRE(run(plan_bin, {"--help"}, "", io).status == 0);
    REQUIRE(run(plan_bin, {}, "", io).status == 0);

    // calibrate validates its argv before touching the filesystem.
    REQUIRE(run(calibrate_bin, {}, "", io).status == 2);
    const auto calibrate_help = run(calibrate_bin, {"--help"}, "", io);
    REQUIRE(calibrate_help.status == 0);
    REQUIRE(calibrate_help.err.find("--verify") != std::string::npos);
    REQUIRE(run(calibrate_bin, {"--help", "extra"}, "", io).status == 0);
    const auto bad_mount = run(calibrate_bin, {io.string(), "sideways"}, "", io);
    REQUIRE(bad_mount.status == 1);
    REQUIRE(bad_mount.err.find("expected wrist or fixed") != std::string::npos);
    const auto missing = run(calibrate_bin, {(scratch / "absent").string(), "wrist"}, "", io);
    REQUIRE(missing.status == 1);
    REQUIRE(missing.err.find("cannot open") != std::string::npos);

    // --verify accepts a semantic calibration file and rejects a broken one.
    const auto calibration = io / "handeye.json";
    std::ofstream(calibration) << R"({
  "schema": "armgs.handeye/1",
  "created_utc": "2026-12-12T15:40:48Z",
  "mount": "wrist",
  "parent_frame": "ee",
  "child_frame": "camera",
  "units": "m",
  "row_major": true,
  "matrix": [[1.0, 0.0, 0.0, 0.05], [0.0, 1.0, 0.0, 0.0],
             [0.0, 0.0, 1.0, 0.03], [0.0, 0.0, 0.0, 1.0]],
  "stats": {"views": 9, "matches": 1234, "iterations": 12, "rmse_m": 0.0012, "condition": 42.5},
  "input": {"root": "captures/calib", "sessions": ["session_001"]},
  "tool": {"name": "armgs", "version": "0.0.1"}
})";
    const auto verified = run(calibrate_bin, {"--verify", calibration.string()}, "", io);
    REQUIRE(verified.status == 0);
    REQUIRE(verified.out.find("mount=wrist") != std::string::npos);
    REQUIRE(verified.out.find("views=9") != std::string::npos);
    std::ofstream(io / "corrupt.json") << "{}";
    const auto corrupt = run(calibrate_bin, {"--verify", (io / "corrupt.json").string()}, "", io);
    REQUIRE(corrupt.status == 1);
    REQUIRE(corrupt.err.find("missing field: schema") != std::string::npos);
    REQUIRE(run(calibrate_bin, {"--verify"}, "", io).status == 2);
    const auto verify_extra =
        run(calibrate_bin, {"--verify", calibration.string(), "extra"}, "", io);
    REQUIRE(verify_extra.status == 2);
    REQUIRE(verify_extra.err.find("--verify FILE") != std::string::npos);

    // calibrate_capture advertises its bindings and rejects a bad initial pose.
    const auto help = run(capture_bin, {"--help"}, "", io);
    REQUIRE(help.status == 0);
    REQUIRE(help.out.find("Space: capture") != std::string::npos);
    REQUIRE(help.out.find("N: new session") != std::string::npos);

    // A new batch is announced once; pressing N again must not add another.
    const auto fresh = scratch / "fresh";
    const auto batch = run(capture_bin, {"--output", fresh.string()}, "NNq", io);
    REQUIRE(batch.status == 0);
    REQUIRE(batch.out.find("New session session_001") != std::string::npos);
    REQUIRE(batch.out.find("Already capturing into empty session_001") != std::string::npos);
    REQUIRE(fs::is_directory(fresh / "session_001"));
    const auto view = fresh / "session_001" / "001";
    fs::create_directory(view);
    std::ofstream(view / "pose.csv") << "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n"
                                       "0,0,0,0,0,0,1,2\n";
    std::ofstream(view / "camera.csv") << "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\n"
                                         "1,1,10,10,0,0,1,3,4\n";
    std::ofstream(view / "depth.pgm") << "P5\n1 1\n65535\nAB";
    const auto scene = scratch / "scene";
    const std::vector<std::string> args{"--output", fresh.string(), "--3dgs", scene.string(),
                                        "--handeye", calibration.string(), "--export-only"};
    std::ofstream(view / "color.ppm") << "P6\n1 1\n255\nAB";
    REQUIRE(run(capture_bin, args, "", io).status != 0);
    REQUIRE(!fs::exists(scene));
    std::ofstream(view / "color.ppm") << "P6\n1 1\n255\nABC";
    REQUIRE(run(capture_bin, args, "", io).status == 0);
    REQUIRE(read(scene / "images/frame_001.ppm") == read(view / "color.ppm"));
    REQUIRE(read(scene / "transforms.json").find("0.05") != std::string::npos);

    const auto output = scratch / "calib";
    const auto invalid =
        run(capture_bin, {"--initial", "0,0", "--output", output.string()}, "", io);
    REQUIRE(invalid.status == 1);
    REQUIRE(!fs::exists(output));

    // Quitting after C archives the existing view, leaving the batch empty.
    fs::create_directories(output / "session_001" / "001");
    for (auto name : {"color.ppm", "depth.pgm", "camera.csv", "pose.csv"})
        std::ofstream(output / "session_001" / "001" / name) << "placeholder\n";
    const auto quit = run(capture_bin, {"--output", output.string()}, "cDq", io);
    REQUIRE(quit.err.find("need at least three views") != std::string::npos);
    // The view counter is progress output and stays on stdout.
    REQUIRE(quit.out.find("0 views") != std::string::npos);
    REQUIRE(quit.out.find("1 session") != std::string::npos);
    REQUIRE(quit.out.find("Archived") != std::string::npos);
    REQUIRE(!fs::exists(output / "session_001" / "001"));
    REQUIRE(!fs::exists(output / "handeye.json"));
    bool archived = false;
    for (const auto &entry : fs::recursive_directory_iterator(output))
        archived |= entry.path().filename().string().starts_with(".undo-");
    REQUIRE(archived);
}
