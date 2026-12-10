#pragma once

namespace mech {

// RGBA colour, components 0..1.
struct Color {
    double r = 0, g = 0, b = 0, a = 1.0;
    constexpr Color withAlpha(double alpha) const { return Color{r, g, b, alpha}; }
};

}  // namespace mech
