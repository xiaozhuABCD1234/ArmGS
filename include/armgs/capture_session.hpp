#pragma once
#include "armgs/camera/camera.hpp"
#include "calibration_io.hpp"
#include "robots/piper/piper.hpp"
#include <functional>
#include <map>

namespace armgs {
struct MotionDetected : std::runtime_error {
    using std::runtime_error::runtime_error;
};
hand_eye::Pose base_from_ee(const Pose &p);
void check_motion(const Pose &before, const Pose &after);

// Views live in <root>/session_NNN/MMM and keep a single running index across
// sessions, so the numbering records acquisition order.
class CaptureSession {
  public:
    explicit CaptureSession(std::filesystem::path root);
    std::size_t size() const { return frames.size(); }
    std::size_t sessions() const { return batches.size(); }
    const std::filesystem::path &current() const { return active; }
    std::filesystem::path new_session();
    std::filesystem::path capture(Camera &camera, const std::function<Pose()> &read,
                                  Frame *saved = nullptr);
    std::filesystem::path undo();
    void export_3dgs(const std::filesystem::path &destination,
                     const hand_eye::Calibration &calibration) const;
    hand_eye::Calibration solve(const hand_eye::CalibrationOptions &options);

  private:
    std::filesystem::path ensure_session();
    std::filesystem::path root;
    std::map<unsigned long, std::filesystem::path> batches; // session index -> directory
    std::map<unsigned long, std::filesystem::path> frames;  // view index -> directory
    std::filesystem::path active;
};
} // namespace armgs
