#include "armgs/plan.hpp"
#include "support.hpp"
#include <algorithm>
#include <tuple>

int main() {
    using namespace armgs::test;

    const auto views = armgs::example_plan();
    REQUIRE(views.size() == 144);

    // Fixed grid: 36 azimuths per elevation, 20 degrees apart, starting at 15.
    std::size_t index = 0;
    for (const auto &view : views) {
        REQUIRE(view.azimuth_deg == static_cast<int>(index % 36) * 10);
        REQUIRE(view.elevation_deg == 15 + static_cast<int>(index / 36) * 20);
        ++index;
    }

    // Angles stay inside their documented ranges and no pose repeats.
    std::vector<std::tuple<int, int>> seen;
    for (const auto &view : views) {
        REQUIRE(view.azimuth_deg >= 0 && view.azimuth_deg < 360);
        REQUIRE(view.elevation_deg >= 15 && view.elevation_deg <= 75);
        seen.emplace_back(view.azimuth_deg, view.elevation_deg);
    }
    std::sort(seen.begin(), seen.end());
    REQUIRE(std::unique(seen.begin(), seen.end()) == seen.end());
}
