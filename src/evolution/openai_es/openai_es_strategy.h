#pragma once
#include "evolution/i_evolution_strategy.h"
#include "evolution/openai_es/mlp_network.h"
#include <vector>
#include <random>

namespace mech {

class OpenAI_ES_Strategy : public IEvolutionStrategy {
public:
    void initialize(int inputCount, int outputCount, const EvolutionConfig& cfg) override;
    void setFitnesses(const std::vector<double>& fitnesses) override;
    void nextGeneration() override;
    bool seedFrom(const INetwork& net) override;

    size_t populationSize() const override { return _population.size(); }
    INetwork& networkAt(size_t i) override { return *_population.at(i); }
    const INetwork& networkAt(size_t i) const override { return *_population.at(i); }
    const INetwork* bestNetwork() const override;
    double bestFitness() const override { return _bestFitnessEver; }
    std::string name() const override { return "OpenAI-ES"; }
    EvoStrategyType type() const override { return EvoStrategyType::OpenAI_ES; }
    double bestFitnessEver() const override { return _bestFitnessEver; }

    // Accessors for debugging
    const std::vector<double>& theta() const { return _theta; }

private:
    void resamplePopulation();
    std::vector<double> computeGradients(const std::vector<double>& normFitness) const;
    std::vector<double> normalizeFitness(const std::vector<double>& fits) const;

    EvolutionConfig _cfg;
    int _in = 0, _out = 0, _hidden = 0, _hidden2 = 0, _paramDim = 0;

    // Observation normalisation (es.obsNormalization): running totals of every raw input the population saw.
    // A generation runs on the statistics frozen at its start; its robots' collectors are merged in index
    // order afterwards, so results do not depend on threads or batching.
    void mergeCollectors();
    void applyObsStats(MlpNetwork& net) const;
    double _obsCount = 0.0;
    std::vector<double> _obsSum, _obsSumSq;
    bool _obsFrozen = false;  // seeded with statistics while the setting is off: kept as they are

    std::vector<double> _theta;  // mean
    std::vector<double> _m, _v;  // Adam moments
    int _adamStep = 0;

    std::vector<std::unique_ptr<MlpNetwork>> _population;
    std::vector<std::vector<double>> _noise;  // eps per individual
    std::vector<double> _fitnesses;

    double _bestFitnessEver = -1e100;
    std::vector<double> _bestTheta;

    // for deterministic Gaussian noise we use Rng
    // Box-Muller via rng.nextDouble
    double sampleGaussian();
};

}  // namespace mech
