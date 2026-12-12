#include "robots/piper/piper.hpp"

int main() {
    armgs::Pose pose{};
    if (armgs::armgs_read_pose(nullptr, &pose) != 1) return 1;
    if (armgs::armgs_read_pose("", &pose) != 1) return 2;
    if (armgs::armgs_read_pose("can0", nullptr) != 1) return 3;
    return 0;
}
