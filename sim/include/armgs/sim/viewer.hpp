#pragma once

#include <mujoco/mujoco.h>
#include <EGL/egl.h>
#include <cstdint>
#include <vector>

namespace armgs::sim {

// Headless MuJoCo renderer backed by an EGL device context (works without a
// display; falls back to Mesa llvmpipe when no GPU EGL device is usable).
class Viewer {
  public:
    Viewer(int width, int height);
    ~Viewer();
    Viewer(const Viewer &) = delete;
    Viewer &operator=(const Viewer &) = delete;

    void render(mjModel *m, mjData *d, const char *camera_name,
                std::vector<unsigned char> &rgb, std::vector<float> &depth_m);

    int width() const { return width_; }
    int height() const { return height_; }

  private:
    int width_, height_;
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLContext context_ = EGL_NO_CONTEXT;
    bool initialized_ = false;
    mjvScene scene_{};
    mjvOption option_{};
    mjvCamera camera_{};
    mjrContext context_mjr_{};
    bool scene_ready_ = false;
    mjModel *bound_model_ = nullptr;
};

// Encoding helpers shared by the dataset writer and the HTTP/WS layer.
std::vector<unsigned char> encode_png(const unsigned char *rgb, int width, int height);
std::vector<unsigned char> encode_jpeg(const unsigned char *rgb, int width, int height, int quality = 88);
// 16-bit big-endian PGM in millimetres, zero for invalid pixels.
std::vector<unsigned char> encode_depth_pgm(const float *depth_m, int width, int height);

} // namespace armgs::sim
