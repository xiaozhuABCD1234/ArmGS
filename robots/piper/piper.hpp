#pragma once
#include <cstdint>

namespace armgs {
struct Pose {
    double values[6]; // x, y, z in metres and rx, ry, rz in radians
    std::uint64_t can_us, host_us;
};

// 不叫 Joints：kinematics.hpp 里 armgs::Joints 已是 6 维关节向量别名。
struct JointFeedback {
    double values[6]; // J1..J6 in radians
    std::uint64_t can_us, host_us;
};

// 0 success, 1 invalid argument, 2 connection error, 3 invalid feedback, 4 Rust panic.
extern "C" int armgs_read_pose(const char* interface_name, Pose* out);
}

namespace armgs {
struct Feedback;
extern "C" Feedback *armgs_feedback_open(const char *interface_name);
extern "C" int armgs_feedback_pose(const Feedback *handle, Pose *out);
extern "C" int armgs_feedback_joints(const Feedback *handle, JointFeedback *out);
extern "C" void armgs_feedback_close(Feedback *handle);

struct Motion;
extern "C" Motion *armgs_motion_open(const char *interface_name);
extern "C" void armgs_motion_close(Motion *motion);
// Returns 0 when arrived, 1 while moving, negative on fault.
extern "C" int armgs_motion_state(Motion *motion, Pose *out);
extern "C" int armgs_motion_joints(Motion *motion, double *out);
// Nine raw control flags for diagnosis; see lib.rs for the order.
extern "C" int armgs_motion_flags(Motion *motion, int *out);
// Ask for CAN control in MoveL mode at speed_percent (0-100).
extern "C" int armgs_set_mode(Motion *motion, int speed_percent);
// Joint target in radians; controller must be in MoveJ mode.
extern "C" int armgs_move_joint(Motion *motion, const double *joints);
extern "C" int armgs_set_move_mode(Motion *motion, int mode);
extern "C" int armgs_resume(Motion *motion);
extern "C" int armgs_move_linear(Motion *motion, const Pose *target);
}
