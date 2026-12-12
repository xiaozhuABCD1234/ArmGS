#include <libobsensor/ObSensor.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <vector>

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

void capture(std::shared_ptr<ob::Device> device, const fs::path& dir) {
    if (fs::exists(dir)) throw std::runtime_error("Choose a new output directory");
    ob::Pipeline pipe(device);
    auto cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR, 848, 530, 30, OB_FORMAT_RGB);
    cfg->enableVideoStream(OB_STREAM_DEPTH, 848, 530, 30, OB_FORMAT_Y16);
    pipe.enableFrameSync();
    pipe.start(cfg);
    ob::Align align(OB_STREAM_COLOR);
    for (int i = 0; i < 20; ++i) {
        auto raw = pipe.waitForFrameset(1000);
        if (!raw || !raw->getColorFrame() || !raw->getDepthFrame()) continue;
        auto aligned = align.process(raw);
        if (!aligned) continue;
        auto frames = aligned->as<ob::FrameSet>();
        auto rgb = frames->getColorFrame();
        auto depth = frames->getDepthFrame();
        if (!rgb || !depth) continue;
        auto w = rgb->getWidth(), h = rgb->getHeight();
        if (rgb->getFormat() != OB_FORMAT_RGB || depth->getFormat() != OB_FORMAT_Y16 ||
            depth->getWidth() != w || depth->getHeight() != h)
            throw std::runtime_error("Unexpected aligned RGB-D profile");
        auto k = rgb->getStreamProfile()->as<ob::VideoStreamProfile>()->getIntrinsic();
        if (!fs::create_directories(dir)) throw std::runtime_error("Output already exists");
        image(dir / "color.ppm", w, h, {rgb->getData(), rgb->getDataSize()}, false);
        image(dir / "depth.pgm", w, h, {depth->getData(), depth->getDataSize()}, true);
        std::ofstream meta;
        meta.exceptions(std::ios::badbit | std::ios::failbit);
        meta.open(dir / "camera.csv");
        meta.precision(10);
        meta << "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\n"
             << w << ',' << h << ',' << k.fx << ',' << k.fy << ',' << k.cx << ','
             << k.cy << ',' << depth->getValueScale() << ',' << rgb->getTimeStampUs()
             << ',' << depth->getTimeStampUs() << '\n';
        meta.close();
        pipe.stop();
        return;
    }
    throw std::runtime_error("Timed out waiting for aligned RGB-D frames");
}

int main(int argc, char** argv) try {
    std::string_view cmd = argc > 1 ? argv[1] : "";
    if (argc == 2 && cmd == "--self-test") {
        uint8_t sample[] = {0x34, 0x12};
        std::ostringstream out;
        encode(out, 1, 1, sample, true);
        return out.str() == "P5\n1 1\n65535\n\x12\x34" ? 0 : 1;
    }
    bool list = argc == 2 && cmd == "--list";
    if (!list && !(argc == 3 && cmd == "--capture")) {
        std::cout << "Usage: g305 --list | --capture NEW_DIRECTORY\n";
        return cmd == "--help" ? 0 : 2;
    }
    ob::Context ctx;
    auto devices = ctx.queryDeviceList();
    int selected = -1;
    for (uint32_t i = 0; i < devices->getCount(); ++i) {
        int pid = devices->getPid(i);
        if (pid != 0x0840 && pid != 0x0841) continue;
        std::cout << devices->getName(i) << " SN " << devices->getSerialNumber(i) << '\n';
        if (!list && selected >= 0) throw std::runtime_error("Connect only one Gemini 305");
        selected = i;
    }
    if (selected < 0) throw std::runtime_error("Gemini 305 not found. Check USB and udev permissions.");
    if (!list) capture(devices->getDevice(selected), argv[2]);
    return 0;
} catch (const std::exception& e) {
    std::cerr << "g305: " << e.what() << '\n';
    return 1;
}
