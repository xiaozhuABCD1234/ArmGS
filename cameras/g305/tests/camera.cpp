#include "armgs/camera/g305.hpp"
#include <fstream>
#include <stdexcept>
#include <chrono>

namespace fs = std::filesystem;

std::string read(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>{in}, {}};
}

int main() {
    armgs::G305 device;
    armgs::Camera& camera = device;
    camera.stop();
    try { camera.capture(); return 1; } catch (const std::logic_error&) {}
    try { camera.start({0, 1, 1}); return 2; } catch (const std::invalid_argument&) {}
    auto dir = fs::temp_directory_path() /
        ("armgs-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    armgs::Frame frame{1, 1, 1, 2, 3, 4, 0.5f, 6, 7, {1, 2, 3}, {0x34, 0x12}};
    armgs::save_frame(frame, dir);
    try { armgs::save_frame(frame, dir); return 3; } catch (const std::runtime_error&) {}
    bool ok = read(dir / "depth.pgm") == "P5\n1 1\n65535\n\x12\x34" &&
              read(dir / "color.ppm") == "P6\n1 1\n255\n\x01\x02\x03" &&
              read(dir / "camera.csv").ends_with("1,1,1,2,3,4,0.5,6,7\n");
    fs::remove_all(dir);
    return ok ? 0 : 4;
}
