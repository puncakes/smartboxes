#include "roulette_wheel.h"
#include "mech_math.h"

namespace mech {
namespace RouletteWheel {

int singleThrow(const RouletteWheelLayout& rwl) {
    if (rwl.probabilities.empty()) return 0;
    if (rwl.total <= 0.0) return singleThrowEven((int)rwl.probabilities.size());
    double r = rng.nextDouble() * rwl.total;
    double acc = 0.0;
    for (size_t i = 0; i < rwl.probabilities.size(); i++) {
        acc += rwl.probabilities[i];
        if (r <= acc) return (int)i;
    }
    return (int)(rwl.probabilities.size() - 1);
}

int singleThrowEven(int count) {
    if (count <= 0) return 0;
    return rng.nextInt(0, count);
}

} // namespace RouletteWheel
} // namespace mech
