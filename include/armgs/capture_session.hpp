#pragma once
#include "armgs/camera/camera.hpp"
#include "calibration_io.hpp"
#include "robots/piper/piper.hpp"
#include <functional>
#include <map>

namespace armgs {
class CaptureSession {
  public:
    explicit CaptureSession(std::filesystem::path root);
    std::size_t size() const { return frames.size(); }
    std::filesystem::path capture(Camera &camera, const std::function<Pose()> &read);
    std::filesystem::path undo();
    hand_eye::Calibration solve(const hand_eye::CalibrationOptions &options);

  private:
    std::filesystem::path root;
    std::map<unsigned long, std::filesystem::path> frames;
};
} // namespace armgs
