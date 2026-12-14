#include "armgs/scan.hpp"
#include "support.hpp"
#include <fstream>
#include <nlohmann/json.hpp>

using namespace armgs;
struct FakeCamera : Camera {
    bool running = false;
    void start(CameraConfig) override { running = true; }
    void stop() override { running = false; }
    Frame capture() override {
        REQUIRE(running);
        return {
            3, 2, 100, 101, 1, 1, 1, 10, 10, std::vector<uint8_t>(18), std::vector<uint8_t>(12, 1)};
    }
};

int main() {
    test::TempDir tmp("scan");
    auto root = tmp / "scene";
    hand_eye::Calibration c{};
    c.camera_to_parent = hand_eye::Pose::Identity();
    c.camera_to_parent.translation().x() = 0.1;
    c.mount = hand_eye::Mount::fixed;
    test::require_throws([&] { Scan rejected(root, c); }, "fixed camera");
    c.mount = hand_eye::Mount::wrist;
    Scan scan(root, c);
    FakeCamera camera;
    Pose p{};
    p.values[5] = std::acos(-1.) / 2;
    auto read = [&] {
        p.host_us += 100000;
        return p;
    };
    for (int i = 0; i < 5; ++i)
        REQUIRE(!scan.poll(camera, read));
    REQUIRE(scan.poll(camera, read));
    for (int i = 0; i < 7; ++i)
        REQUIRE(!scan.poll(camera, read));
    p.values[0] = 0.2;
    for (int i = 0; i < 5; ++i)
        REQUIRE(!scan.poll(camera, read));
    int calls = 0;
    REQUIRE(!scan.poll(camera, [&] {
        if (++calls == 3)
            p.values[0] += 0.01;
        return read();
    }));
    REQUIRE(!camera.running && scan.size() == 1);
    for (int i = 0; i < 5; ++i)
        REQUIRE(!scan.poll(camera, read));
    REQUIRE(scan.poll(camera, read));
    auto frames = nlohmann::json::parse(std::ifstream(root / "transforms.json")).at("frames");
    REQUIRE(frames.size() == 2);
    auto m = frames[1]["transform_matrix"];
    REQUIRE(std::abs(m[1][3].get<double>() - 0.1) < 1e-9);
    REQUIRE(m[2][2] == -1 && m[0][1] == 1);
    REQUIRE(frames[1]["fl_y"] == 101);
    REQUIRE(std::filesystem::exists(root / frames[1]["file_path"].get<std::string>()));
    test::require_throws([&] { Scan rejected(root, c); }, "overwrite");
}
