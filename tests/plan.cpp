#include "armgs/plan.hpp"

int main() {
    const auto views = armgs::example_plan();
    if (views.size() != 144) return 1;
    int index = 0;
    for (const auto& view : views) {
        if (view.azimuth_deg != index % 36 * 10 ||
            view.elevation_deg != 15 + index / 36 * 20) return 1;
        ++index;
    }
}
