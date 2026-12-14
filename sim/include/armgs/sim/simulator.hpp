#pragma once

#include "armgs/sim/planner.hpp"
#include <nlohmann/json.hpp>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace armgs::sim {

struct SimOptions {
    std::string model_path = "sim/model/scene.xml";
    std::string handeye_path = "sim/config/handeye.json";
    std::string scene_path = "sim/config/scene.json";
    std::string datasets_dir = "datasets";
    int width = 848;
    int height = 530;
    double fovy_deg = 65.82;
    double live_fps = 6.0;
    bool auto_plan = true;
};

// Latest rendered wrist view, consumed by the HTTP image endpoint and the
// Foxglove WebSocket bridge. Immutable snapshots are shared across threads.
struct LiveFrame {
    uint64_t seq = 0;
    double timestamp_s = 0;
    std::vector<unsigned char> rgb;   // top-down, 8-bit RGB
    std::vector<unsigned char> jpeg;  // top-down, JPEG
    std::vector<float> depth_m;       // top-down, metres
    Eigen::Matrix4d camera_optical = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d camera_gl = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d ee = Eigen::Matrix4d::Identity();
    Joints joints = Joints::Zero();
};

class Simulator {
  public:
    explicit Simulator(const SimOptions &options);
    ~Simulator();
    Simulator(const Simulator &) = delete;
    Simulator &operator=(const Simulator &) = delete;

    // Advances the simulation. Called repeatedly by the engine thread; safe to
    // call from tests in a loop. Uses steady_clock for real-time pacing.
    void tick();

    nlohmann::json state_json() const;
    nlohmann::json plan_points_json() const;  // foxglove.PointCloud JSON body
    uint64_t plan_version() const;
    std::shared_ptr<const LiveFrame> live() const;
    nlohmann::json intrinsics_json() const;
    std::string transforms_json() const;  // empty when unavailable
    bool view_jpeg(unsigned index, std::vector<unsigned char> &out) const;
    const std::string &dataset_dir() const;
    const SimOptions &options() const;

    // Commands return an empty string on success and a Chinese error otherwise.
    std::string set_plan(const OrbitParams &params);
    std::string start();
    void pause();
    void resume();
    void stop();
    std::string home();
    std::string jog(const Joints &joints);
    void reset();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace armgs::sim
