#include "robots/piper/piper.hpp"
#include <iomanip>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    if (argc != 3 || std::string_view(argv[1]) != "--pose") {
        std::cout << "Usage: piper --pose CAN_INTERFACE\n";
        return argc == 2 && std::string_view(argv[1]) == "--help" ? 0 : 1;
    }
    armgs::Pose pose{};
    int status = armgs::armgs_read_pose(argv[2], &pose);
    if (status) {
        std::cerr << "PiPER: " << (status == 1 ? "invalid interface" :
            status == 2 ? "connection failed" : status == 3 ? "missing or stale pose" :
            "driver error") << '\n';
        return status;
    }
    std::cout << "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n" << std::setprecision(16);
    for (double value : pose.values) std::cout << value << ',';
    std::cout << pose.can_us << ',' << pose.host_us << '\n';
}
