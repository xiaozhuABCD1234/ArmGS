#pragma once
#include <cstdint>

namespace armgs {
struct Pose {
    double values[6]; // x, y, z in metres and rx, ry, rz in radians
    std::uint64_t can_us, host_us;
};

// 0 success, 1 invalid argument, 2 connection error, 3 invalid feedback, 4 Rust panic.
extern "C" int armgs_read_pose(const char* interface_name, Pose* out);
}

namespace armgs {
struct Feedback;
extern "C" Feedback *armgs_feedback_open(const char *interface_name);
extern "C" int armgs_feedback_pose(const Feedback *handle, Pose *out);
extern "C" void armgs_feedback_close(Feedback *handle);

struct Motion;
extern "C" Motion *armgs_motion_open(const char *interface_name);
extern "C" void armgs_motion_close(Motion *motion);
// Returns 0 when arrived, 1 while moving, negative on fault.
extern "C" int armgs_motion_state(Motion *motion, Pose *out);
extern "C" int armgs_motion_joints(Motion *motion, double *out);
extern "C" int armgs_move_linear(Motion *motion, const Pose *target);
}
