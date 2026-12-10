#include "evolution/neat/neat_strategy.h"

namespace mech {

void NeatStrategy::initialize(int inputCount, int outputCount, const EvolutionConfig& cfg) {
    _cfg = cfg;
    _in = inputCount;
    _out = outputCount;
    NEATGenome seed(inputCount, outputCount);
    _ga.initialize(seed, gaParams());
    syncAdaptersFromGA();
}

GeneticAlgorithmParams NeatStrategy::gaParams() const {
    GeneticAlgorithmParams p;
    p.populationSize = _cfg.population;
    p.mutationChance = _cfg.neat.mutationChance;
    p.percentBreeding = _cfg.neat.percentBreeding;
    p.breedingPoolPercentage = _cfg.neat.breedingPoolPercentage;
    p.elitism = _cfg.neat.elitism;
    return p;
}

bool NeatStrategy::seedFrom(const INetwork& net) {
    const auto* adapter = dynamic_cast<const NeatNetworkAdapter*>(&net);
    if (!adapter || net.inputCount() != _in || net.outputCount() != _out) return false;
    NEATGenome seed(adapter->genome());
    seed.claimFreshInnovations();
    seed.setFitness(0.0);
    _ga.initialize(seed, gaParams(), /*randomizeSeed=*/false);
    syncAdaptersFromGA();
    return true;
}

void NeatStrategy::syncAdaptersFromGA() {
    auto genomes = _ga.genomes();
    _adapters.clear();
    _adapters.reserve(genomes.size());
    for (auto& g : genomes) {
        _adapters.push_back(std::make_unique<NeatNetworkAdapter>(g.get()));
    }
}

void NeatStrategy::setFitnesses(const std::vector<double>& fitnesses) {
    auto genomes = _ga.genomes();
    for (size_t i = 0; i < fitnesses.size() && i < genomes.size(); ++i) {
        genomes[i].get().setFitness(fitnesses[i]);
        if (i < _adapters.size()) _adapters[i]->setFitness(fitnesses[i]);
    }
}

void NeatStrategy::nextGeneration() {
    _ga.nextGeneration();
    syncAdaptersFromGA();
}

size_t NeatStrategy::populationSize() const {
    return _adapters.size();
}

INetwork& NeatStrategy::networkAt(size_t i) {
    return *_adapters.at(i);
}
const INetwork& NeatStrategy::networkAt(size_t i) const {
    return *_adapters.at(i);
}

const INetwork* NeatStrategy::bestNetwork() const {
    if (!_ga.bestGenome()) return nullptr;
    for (auto& a : _adapters)
        if (&a->genome() == _ga.bestGenome()) return a.get();
    // fallback: find adapter with max fitness
    const INetwork* best = nullptr;
    double bf = -1e100;
    for (auto& a : _adapters)
        if (a->fitness() > bf) {
            bf = a->fitness();
            best = a.get();
        }
    return best;
}

double NeatStrategy::bestFitness() const {
    if (_ga.bestGenome()) return _ga.bestGenome()->fitness;
    return -1e100;
}

}  // namespace mech
