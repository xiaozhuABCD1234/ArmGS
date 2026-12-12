#pragma once

#include <vector>

namespace armgs {
struct View {
    int azimuth_deg;
    int elevation_deg;
};

[[nodiscard]] std::vector<View> example_plan();
}
