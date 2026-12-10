#pragma once
#include "mech_math.h"
#include <algorithm>

namespace mech {

// The main canvas camera: looks at (x, y) and shows halfH world units above and below it. The
// horizontal extent follows the aspect ratio of the area it is drawn into.
struct EditorCamera {
    double x = 0.0, y = 1.0;
    double halfH = 7.0;

    void reset() {
        x = 0.0;
        y = 1.2;
        halfH = 7.0;
    }
    // Multiplies the visible height by `factor`, kept within [minHalfH, maxHalfH].
    void zoom(double factor, double minHalfH, double maxHalfH) {
        halfH = std::clamp(halfH * factor, minHalfH, maxHalfH);
    }

    double halfW(double aspect) const { return halfH * aspect; }
    double left(double aspect) const { return x - halfW(aspect); }
    double right(double aspect) const { return x + halfW(aspect); }
    double bottom() const { return y - halfH; }
    double top() const { return y + halfH; }
    // World units per pixel of a view `viewHeightPx` tall.
    double worldPerPixel(double viewHeightPx) const { return (halfH * 2.0) / std::max(1.0, viewHeightPx); }
};

}  // namespace mech
