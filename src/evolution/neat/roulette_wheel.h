#pragma once

#include "evolution/neat/neat_genome.h"
#include <vector>
#include <cmath>

namespace mech {

// Roulette wheel selection
class RouletteWheelLayout {
public:
    std::vector<double> probabilities;
    double total = 0.0;

    RouletteWheelLayout() = default;

    explicit RouletteWheelLayout(const std::vector<double>& probs) {
        probabilities.reserve(probs.size());
        probabilities = probs;
        for (double p : probs) total += p;
    }

    double getTotal() const { return total; }
};

namespace RouletteWheel {
int singleThrow(const RouletteWheelLayout& rwl);
int singleThrowEven(int count);  // uniform [0, count)
// Like singleThrow but forces excludeIdx to 0 probability; returns -1 if no alternative.
int singleThrowExcluding(const RouletteWheelLayout& rwl, int excludeIdx);
}  // namespace RouletteWheel

}  // namespace mech
