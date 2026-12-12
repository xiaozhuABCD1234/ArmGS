#pragma once
#include <cstdint>
#include <filesystem>
#include <vector>

namespace armgs {
struct CameraConfig {
    uint32_t width = 848, height = 530, fps = 30;
};

struct Frame {
    uint32_t width{}, height{};
    float fx{}, fy{}, cx{}, cy{}, mm_per_unit{};
    uint64_t color_us{}, depth_us{};
    std::vector<uint8_t> rgb, depth_le;
};

class Camera {
public:
    virtual ~Camera() = default;
    virtual void start(CameraConfig config = {}) = 0;
    virtual Frame capture() = 0;
    virtual void stop() = 0;
};

void save_frame(const Frame& frame, const std::filesystem::path& directory);
}
