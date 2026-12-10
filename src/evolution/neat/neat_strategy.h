#pragma once
#include "evolution/i_evolution_strategy.h"
#include "evolution/neat/neat_network_adapter.h"
#include "evolution/neat/genetic_algorithm.h"

namespace mech {

class NeatStrategy : public IEvolutionStrategy {
public:
    void initialize(int inputCount, int outputCount, const EvolutionConfig& cfg) override;
    void setFitnesses(const std::vector<double>& fitnesses) override;
    void nextGeneration() override;
    bool seedFrom(const INetwork& net) override;

    size_t populationSize() const override;
    INetwork& networkAt(size_t i) override;
    const INetwork& networkAt(size_t i) const override;
    const INetwork* bestNetwork() const override;
    double bestFitness() const override;
    std::string name() const override { return "NEAT"; }
    EvoStrategyType type() const override { return EvoStrategyType::NEAT; }
    int generationsSinceImprovement() const override { return _ga._generationsSinceImprovement; }
    double bestFitnessEver() const override { return _ga._bestFitnessEver; }

    GeneticAlgorithm& ga() { return _ga; }
    const GeneticAlgorithm& ga() const { return _ga; }

private:
    void syncAdaptersFromGA();
    GeneticAlgorithmParams gaParams() const;
    GeneticAlgorithm _ga;
    std::vector<std::unique_ptr<NeatNetworkAdapter>> _adapters;
    EvolutionConfig _cfg;
    int _in = 0, _out = 0;
};

}  // namespace mech
