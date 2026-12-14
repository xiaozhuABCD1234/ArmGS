#include "armgs/sim/viewer.hpp"

#include <EGL/eglext.h>
#include <GL/gl.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

namespace armgs::sim {
namespace {

void write_callback(void *context, void *data, int size) {
    auto *out = static_cast<std::vector<unsigned char> *>(context);
    const auto *bytes = static_cast<const unsigned char *>(data);
    out->insert(out->end(), bytes, bytes + size);
}

std::string egl_error() {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "0x%x", eglGetError());
    return buf;
}

} // namespace

Viewer::Viewer(int width, int height) : width_(width), height_(height) {
    auto query_devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
    auto get_platform_display =
        reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
    if (!query_devices || !get_platform_display)
        throw std::runtime_error("EGL device platform extension is unavailable");
    EGLDeviceEXT devices[16];
    EGLint device_count = 0;
    if (!query_devices(16, devices, &device_count) || device_count <= 0)
        throw std::runtime_error("no EGL devices found");
    for (int i = 0; i < device_count && display_ == EGL_NO_DISPLAY; ++i) {
        EGLDisplay candidate = get_platform_display(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
        EGLint major = 0, minor = 0;
        if (candidate != EGL_NO_DISPLAY && eglInitialize(candidate, &major, &minor)) {
            display_ = candidate;
            break;
        }
    }
    if (display_ == EGL_NO_DISPLAY)
        throw std::runtime_error("failed to initialize an EGL device display: " + egl_error());

    const EGLint config_attributes[] = {
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
        EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8, EGL_COLOR_BUFFER_TYPE, EGL_RGB_BUFFER,
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
    EGLConfig config = nullptr;
    EGLint config_count = 0;
    if (!eglChooseConfig(display_, config_attributes, &config, 1, &config_count) || config_count < 1)
        throw std::runtime_error("no EGL framebuffer configuration");
    eglBindAPI(EGL_OPENGL_API);
    context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
    if (context_ == EGL_NO_CONTEXT)
        throw std::runtime_error("failed to create EGL OpenGL context: " + egl_error());
    // Keep the context unbound here: EGL contexts are current per thread, and
    // the constructing thread may not be the one that renders (server mode).
    initialized_ = true;
}

Viewer::~Viewer() {
    bool bound = eglGetCurrentContext() == context_;
    if (!bound && initialized_)
        bound = eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_) == EGL_TRUE;
    if (bound && scene_ready_) {
        mjr_freeContext(&context_mjr_);
        mjv_freeScene(&scene_);
    }
    if (initialized_) {
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        eglDestroyContext(display_, context_);
        eglTerminate(display_);
    }
}

void Viewer::render(mjModel *m, mjData *d, const char *camera_name,
                    std::vector<unsigned char> &rgb, std::vector<float> &depth_m) {
    // EGL contexts are current per thread; the engine thread and the constructor
    // thread may differ, so bind the context on whichever thread renders.
    if (eglGetCurrentContext() != context_) {
        if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_))
            throw std::runtime_error("failed to make EGL context current on render thread");
    }
    if (!scene_ready_ || bound_model_ != m) {
        if (scene_ready_) {
            mjr_freeContext(&context_mjr_);
            mjv_freeScene(&scene_);
            scene_ready_ = false;
        }
        m->vis.global.offwidth = width_;
        m->vis.global.offheight = height_;
        mjv_defaultScene(&scene_);
        mjv_makeScene(m, &scene_, 8192);
        mjv_defaultOption(&option_);
        option_.flags[mjRND_SHADOW] = 1;
        mjv_defaultFreeCamera(m, &camera_);
        mjr_defaultContext(&context_mjr_);
        mjr_makeContext(m, &context_mjr_, mjFONTSCALE_150);
        mjr_setBuffer(mjFB_OFFSCREEN, &context_mjr_);
        bound_model_ = m;
        scene_ready_ = true;
    }
    const int camera_id = mj_name2id(m, mjOBJ_CAMERA, camera_name);
    if (camera_id < 0) throw std::runtime_error(std::string("camera not found: ") + camera_name);
    camera_.type = mjCAMERA_FIXED;
    camera_.fixedcamid = camera_id;
    mjv_updateScene(m, d, &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
    mjrRect viewport{0, 0, width_, height_};
    mjr_render(viewport, &scene_, &context_mjr_);
    rgb.resize(static_cast<size_t>(width_) * height_ * 3);
    depth_m.resize(static_cast<size_t>(width_) * height_);
    std::vector<float> raw_depth(depth_m.size());
    mjr_readPixels(rgb.data(), raw_depth.data(), viewport, &context_mjr_);

    // mjr_readPixels returns OpenGL depth in [0,1] (0 near, 1 far).
    const double near_plane = m->vis.map.znear * m->stat.extent;
    const double far_plane = m->vis.map.zfar * m->stat.extent;
    const double denom = far_plane - near_plane;
    const int row_bytes = width_ * 3;
    for (int y = 0; y < height_; ++y) {
        const int src = height_ - 1 - y;
        for (int x = 0; x < width_; ++x) {
            const size_t src_pixel = static_cast<size_t>(src) * width_ + x;
            const size_t dst_pixel = static_cast<size_t>(y) * width_ + x;
            const double depth = raw_depth[src_pixel];
            double z = depth >= 0.999999 ? far_plane
                                          : near_plane * far_plane / (far_plane - depth * denom);
            if (!(z > 0) || z > far_plane) z = 0;
            depth_m[dst_pixel] = static_cast<float>(z);
        }
    }
    for (int y = 0; y < height_ / 2; ++y) {
        std::swap_ranges(rgb.begin() + y * row_bytes, rgb.begin() + (y + 1) * row_bytes,
                         rgb.begin() + (height_ - 1 - y) * row_bytes);
    }
}

std::vector<unsigned char> encode_png(const unsigned char *rgb, int width, int height) {
    std::vector<unsigned char> out;
    stbi_write_png_to_func(write_callback, &out, width, height, 3, rgb, width * 3);
    return out;
}

std::vector<unsigned char> encode_jpeg(const unsigned char *rgb, int width, int height, int quality) {
    std::vector<unsigned char> out;
    stbi_write_jpg_to_func(write_callback, &out, width, height, 3, rgb, quality);
    return out;
}

std::vector<unsigned char> encode_depth_pgm(const float *depth_m, int width, int height) {
    std::vector<unsigned char> out;
    const std::string header = "P5\n" + std::to_string(width) + " " + std::to_string(height) + "\n65535\n";
    out.insert(out.end(), header.begin(), header.end());
    out.resize(out.size() + static_cast<size_t>(width) * height * 2);
    unsigned char *p = out.data() + out.size() - static_cast<size_t>(width) * height * 2;
    for (size_t i = 0; i < static_cast<size_t>(width) * height; ++i) {
        const float z = depth_m[i];
        unsigned int mm = 0;
        if (z > 0 && std::isfinite(z)) mm = static_cast<unsigned int>(std::min(65535.0, std::round(z * 1000.0)));
        *p++ = static_cast<unsigned char>(mm >> 8);
        *p++ = static_cast<unsigned char>(mm & 0xff);
    }
    return out;
}

} // namespace armgs::sim
