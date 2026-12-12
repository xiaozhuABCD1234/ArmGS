#include "armgs/plan.hpp"
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--preview") {
        const auto views = armgs::example_plan();
        std::cerr << "ArmGS: " << views.size() << " views (simulation only)\n";
        std::cout << "azimuth_deg,elevation_deg\n";
        for (const auto& view : views) {
            std::cout << view.azimuth_deg << ',' << view.elevation_deg << '\n';
        }
        return 0;
    }
    std::cout << "Usage: armgs --preview   Print example camera angles as CSV\n";
    return argc == 1 || (argc == 2 && std::string_view(argv[1]) == "--help") ? 0 : 2;
}
