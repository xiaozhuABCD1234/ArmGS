#include "robots/piper/piper.hpp"

int main() {
    armgs::Pose pose{};
    if (armgs::armgs_read_pose(nullptr, &pose) != 1) return 1;
    if (armgs::armgs_read_pose("", &pose) != 1) return 2;
    if (armgs::armgs_read_pose("can0", nullptr) != 1) return 3;
    if (armgs::armgs_motion_open(nullptr)) return 4;
    if (armgs::armgs_motion_state(nullptr, &pose) >= 0) return 5;
    if (armgs::armgs_move_linear(nullptr, &pose) == 0) return 6;
    if (armgs::armgs_motion_joints(nullptr, pose.values) == 0) return 7;
    armgs::armgs_motion_close(nullptr);
    if (armgs::armgs_feedback_open(nullptr) || armgs::armgs_feedback_open("")) return 8;
    if (armgs::armgs_feedback_pose(nullptr, &pose) != 1) return 9;
    armgs::JointFeedback joints{};
    if (armgs::armgs_feedback_joints(nullptr, &joints) != 1) return 10;
    armgs::armgs_feedback_close(nullptr);
    return 0;
}
