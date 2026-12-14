#pragma once
#include "armgs/capture_session.hpp"
#include <functional>
#include <optional>
#include <vector>

namespace armgs {
class Scan {
  public:
    Scan(std::filesystem::path output, const hand_eye::Calibration &calibration);
    bool poll(Camera &camera, const std::function<Pose()> &read);
    // True when an EE pose is already represented by a saved camera view.
    bool covered(const Pose &ee) const;
    size_t size() const { return views.size(); }

  private:
    struct View {
        std::filesystem::path image;
        hand_eye::Pose camera;
        CameraConfig resolution;
        float fx, fy, cx, cy;
    };
    void publish() const;
    std::filesystem::path root;
    hand_eye::Pose wrist;
    CaptureSession session;
    std::optional<Pose> anchor;
    std::vector<View> views;
};
} // namespace armgs
