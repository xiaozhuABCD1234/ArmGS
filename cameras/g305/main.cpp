#include "armgs/camera/g305.hpp"
#include <charconv>
#include <iostream>
#include <stdexcept>
#include <string_view>

uint32_t positive(std::string_view s) {
    uint32_t n{};
    auto end = s.data() + s.size();
    auto [p, ec] = std::from_chars(s.data(), end, n);
    if (ec != std::errc{} || p != end || !n) throw std::invalid_argument("Expected positive integer");
    return n;
}

int main(int argc, char** argv) try {
    std::string_view cmd = argc > 1 ? argv[1] : "";
    if (argc == 2 && cmd == "--list") {
        auto serials = armgs::G305::serials();
        if (serials.empty()) throw std::runtime_error("Gemini 305 not found. Check USB and udev permissions.");
        for (const auto& sn : serials) std::cout << "Gemini 305 SN " << sn << '\n';
        return 0;
    }
    if (cmd != "--capture" || argc < 3) {
        std::cout << "Usage: g305 --list | --capture NEW_DIRECTORY [--count N] [--profile WIDTH HEIGHT FPS]\n";
        return cmd == "--help" ? 0 : 2;
    }
    armgs::CameraConfig config;
    uint32_t count = 1;
    for (int i = 3; i < argc; ++i) {
        std::string_view opt = argv[i];
        if (opt == "--count" && i + 1 < argc) count = positive(argv[++i]);
        else if (opt == "--profile" && i + 3 < argc) {
            config = {positive(argv[i+1]), positive(argv[i+2]), positive(argv[i+3])};
            i += 3;
        } else throw std::invalid_argument("Invalid capture options");
    }
    std::filesystem::path dir(argv[2]);
    if (std::filesystem::exists(dir)) throw std::runtime_error("Choose a new output directory");
    armgs::G305 camera;
    camera.start(config);
    for (uint32_t i = 0; i < count; ++i)
        armgs::save_frame(camera.capture(), count == 1 ? dir : dir / std::to_string(i));
    camera.stop();
    return 0;
} catch (const std::exception& e) {
    std::cerr << "g305: " << e.what() << '\n';
    return 1;
}
