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
