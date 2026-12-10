#pragma once
// Colours shared by the Skills & Sessions window's layout and drawing code.
#include "render/color.h"

namespace mech {
namespace skilltrainer {

inline constexpr Color kGood{0.55, 0.88, 0.55};
inline constexpr Color kBusy{0.95, 0.82, 0.45};
inline constexpr Color kBad{0.95, 0.55, 0.45};
inline constexpr Color kWarnBg{0.30, 0.20, 0.12};
inline constexpr Color kListBg{0.12, 0.125, 0.155};
inline constexpr Color kSelBg{0.22, 0.30, 0.42};
inline constexpr Color kHoverBg{0.19, 0.20, 0.25};

}  // namespace skilltrainer
}  // namespace mech
