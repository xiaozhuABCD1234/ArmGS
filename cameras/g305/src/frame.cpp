#include "armgs/camera/camera.hpp"
#include <fstream>
#include <span>
#include <stdexcept>

namespace armgs {
namespace {
namespace fs = std::filesystem;
using Bytes = std::span<const uint8_t>;

void encode(std::ostream& out, unsigned w, unsigned h, Bytes data, bool depth) {
    if (!w || !h || data.size() != size_t(w) * h * (depth ? 2 : 3))
        throw std::runtime_error("Unexpected frame size or stride");
    out << (depth ? "P5\n" : "P6\n") << w << ' ' << h
        << (depth ? "\n65535\n" : "\n255\n");
    if (depth) {
        // Y16 is little-endian on both targets. PGM stores high byte first.
        std::vector<uint8_t> pixels(data.begin(), data.end());
        for (size_t i = 0; i < pixels.size(); i += 2)
            std::swap(pixels[i], pixels[i + 1]);
        out.write(reinterpret_cast<const char*>(pixels.data()), pixels.size());
    } else {
        out.write(reinterpret_cast<const char*>(data.data()), data.size());
    }
}

void image(const fs::path& path, unsigned w, unsigned h, Bytes data, bool depth) {
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path, std::ios::binary);
    encode(out, w, h, data, depth);
    out.close();
}

}

void save_frame(const Frame& f, const fs::path& dir) {
    if (!fs::create_directories(dir)) throw std::runtime_error("Output already exists");
    image(dir / "color.ppm", f.width, f.height, f.rgb, false);
    image(dir / "depth.pgm", f.width, f.height, f.depth_le, true);
    std::ofstream meta;
    meta.exceptions(std::ios::badbit | std::ios::failbit);
    meta.open(dir / "camera.csv");
    meta.precision(10);
    meta << "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\n"
         << f.width << ',' << f.height << ',' << f.fx << ',' << f.fy << ',' << f.cx << ','
         << f.cy << ',' << f.mm_per_unit << ',' << f.color_us << ',' << f.depth_us << '\n';
    meta.close();
}
}
