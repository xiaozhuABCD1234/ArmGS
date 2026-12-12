#include "armgs/camera/g305.hpp"
#include <libobsensor/ObSensor.hpp>
#include <stdexcept>

namespace armgs {
namespace {
bool matches(int pid) { return pid == 0x0840 || pid == 0x0841; }
}

struct G305::Session {
    ob::Context context;
    std::unique_ptr<ob::Pipeline> pipe;
    ob::Align align{OB_STREAM_COLOR};
};

G305::G305() = default;
G305::~G305() {
    try { stop(); } catch (...) { /* explicit stop() reports SDK errors */ }
}

std::vector<std::string> G305::serials() {
    ob::Context context;
    auto devices = context.queryDeviceList();
    std::vector<std::string> result;
    for (uint32_t i = 0; i < devices->getCount(); ++i)
        if (matches(devices->getPid(i))) result.emplace_back(devices->getSerialNumber(i));
    return result;
}

void G305::start(CameraConfig c) {
    if (session_) throw std::logic_error("Already streaming");
    if (!c.width || !c.height || !c.fps) throw std::invalid_argument("Invalid camera profile");
    auto session = std::make_unique<Session>();
    auto devices = session->context.queryDeviceList();
    int selected = -1;
    for (uint32_t i = 0; i < devices->getCount(); ++i) {
        if (!matches(devices->getPid(i))) continue;
        if (selected >= 0) throw std::runtime_error("Connect only one Gemini 305");
        selected = i;
    }
    if (selected < 0) throw std::runtime_error("Gemini 305 not found. Check USB and udev permissions.");
    session->pipe = std::make_unique<ob::Pipeline>(devices->getDevice(selected));
    auto cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR, c.width, c.height, c.fps, OB_FORMAT_RGB);
    cfg->enableVideoStream(OB_STREAM_DEPTH, c.width, c.height, c.fps, OB_FORMAT_Y16);
    session->pipe->enableFrameSync();
    session->pipe->start(cfg);
    session_ = std::move(session);
}

void G305::stop() {
    auto current = std::move(session_);
    if (current) current->pipe->stop();
}

Frame G305::capture() {
    if (!session_) throw std::logic_error("Start camera before capture");
    for (int i = 0; i < 20; ++i) {
        auto raw = session_->pipe->waitForFrameset(1000);
        if (!raw || !raw->getColorFrame() || !raw->getDepthFrame()) continue;
        auto aligned = session_->align.process(raw);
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
        return {w, h, k.fx, k.fy, k.cx, k.cy, depth->getValueScale(),
                rgb->getTimeStampUs(), depth->getTimeStampUs(),
                {rgb->getData(), rgb->getData() + rgb->getDataSize()},
                {depth->getData(), depth->getData() + depth->getDataSize()}};
    }
    throw std::runtime_error("Timed out waiting for aligned RGB-D frames");
}
}
