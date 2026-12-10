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

int singleThrowExcluding(const RouletteWheelLayout& rwl, int excludeIdx) {
    const int n = static_cast<int>(rwl.probabilities.size());
    if (n <= 1) return -1;
    double excl = (excludeIdx >= 0 && excludeIdx < n) ? rwl.probabilities[excludeIdx] : 0.0;
    const double total = rwl.total - excl;
    if (total <= 0.0) return singleThrowEven(n) == excludeIdx ? (excludeIdx + 1) % n : singleThrowEven(n);
    double r = rng.nextDouble() * total;
    double acc = 0.0;
    for (int i = 0; i < n; ++i) {
        if (i == excludeIdx) continue;
        acc += rwl.probabilities[i];
        if (r <= acc) return i;
    }
    for (int i = n - 1; i >= 0; --i)
        if (i != excludeIdx) return i;
    return -1;
}

}  // namespace RouletteWheel
}  // namespace mech
