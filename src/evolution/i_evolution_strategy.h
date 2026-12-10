#pragma once
#include "evolution/i_network.h"
#include "evolution/evolution_config.h"
#include <vector>
#include <string>

namespace mech {

class IEvolutionStrategy {
public:
    virtual ~IEvolutionStrategy() = default;

    virtual void initialize(int inputCount, int outputCount, const EvolutionConfig& cfg) = 0;

    // Provide fitnesses after evaluation (one per individual)
    virtual void setFitnesses(const std::vector<double>& fitnesses) = 0;

    // Generate next generation (updates internal population)
    virtual void nextGeneration() = 0;

    virtual size_t populationSize() const = 0;
    virtual INetwork& networkAt(size_t i) = 0;
    virtual const INetwork& networkAt(size_t i) const = 0;

    virtual const INetwork* bestNetwork() const = 0;
    virtual double bestFitness() const = 0;

    virtual std::string name() const = 0;

    // For strategies that can report stagnation / extra stats
    virtual int generationsSinceImprovement() const { return 0; }
    virtual double bestFitnessEver() const { return bestFitness(); }

    // Re-seed the population around a previously saved network (call right after
    // initialize()). Returns false if the network type/shape doesn't fit.
    virtual bool seedFrom(const INetwork& /*net*/) { return false; }

    // Optional: expose strategy type
    virtual EvoStrategyType type() const = 0;
};

}  // namespace mech
