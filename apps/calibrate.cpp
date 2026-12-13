#include "armgs/calibration_io.hpp"
#include <iostream>
#include <string>
using namespace armgs::hand_eye;
namespace {
constexpr auto usage =
    "Usage: calibrate DIR wrist|fixed [x,y,z,rx,ry,rz [trim [max_distance_m]]]\n"
    "       calibrate --verify FILE\n";
} // namespace
int main(int argc, char **argv) try {
    if (argc >= 2 && std::string(argv[1]) == "--help") {
        std::cerr << usage;
        return 0;
    }
    if (argc >= 2 && std::string(argv[1]) == "--verify") {
        if (argc != 3) {
            std::cerr << usage;
            return 2;
        }
        const auto file = load_calibration(argv[2]);
        const auto &r = file.calibration;
        std::cout << argv[2] << ": mount=" << (r.mount == Mount::wrist ? "wrist" : "fixed")
                  << " parent=" << parent_frame(r.mount) << " views=" << r.views
                  << " rmse_m=" << r.rmse_m << " matches=" << r.matches
                  << " iterations=" << r.iterations << '\n';
        return std::cout ? 0 : 1;
    }
    if (argc < 3 || argc > 6) {
        std::cerr << usage;
        return 2;
    }
    CalibrationOptions o;
    std::string mode = argv[2];
    if (mode != "wrist" && mode != "fixed")
        throw std::invalid_argument("expected wrist or fixed");
    if (mode == "fixed")
        o.mount = Mount::fixed;
    if (argc >= 4)
        o.initial = parse_initial(argv[3]);
    if (argc >= 5)
        o.trim = parse_number(argv[4]);
    if (argc >= 6)
        o.max_distance_m = parse_number(argv[5]);
    Source source;
    auto r = calibrate(dataset(argv[1], &source), o);
    std::cerr << (mode == "wrist" ? "ee_from_camera" : "base_from_camera") << " rmse_m=" << r.rmse_m
              << " matches=" << r.matches << " condition=" << r.condition
              << " iterations=" << r.iterations << '\n';
    write_calibration(std::cout, r, source);
    return std::cout ? 0 : 1;
} catch (const std::exception &e) {
    std::cerr << "calibrate: " << e.what() << '\n';
    return 1;
}
