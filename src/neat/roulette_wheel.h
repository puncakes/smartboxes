#pragma once

#include "neat/neat_genome.h"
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
        probabilities = probs;
        for (double p : probs) total += p;
    }

    double getTotal() const { return total; }
};

namespace RouletteWheel {
    int singleThrow(const RouletteWheelLayout& rwl);
    int singleThrowEven(int count); // uniform [0, count)
}

} // namespace mech
