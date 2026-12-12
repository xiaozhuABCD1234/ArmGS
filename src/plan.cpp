#include "armgs/plan.hpp"

namespace armgs {
std::vector<View> example_plan() {
    std::vector<View> views;
    for (int elevation : {15, 35, 55, 75}) {
        for (int azimuth = 0; azimuth < 360; azimuth += 10) {
            views.push_back({azimuth, elevation});
        }
    }
    return views;
}
}
