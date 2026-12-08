#pragma once

#include "evolution/neat/neat_genome.h"
#include "evolution/neat/kmeans_speciation.h"
#include "evolution/neat/roulette_wheel.h"
#include <vector>
#include <algorithm>
#include <functional> // for std::reference_wrapper

namespace mech {

struct GeneticAlgorithmParams {
    int populationSize = 150;
    double mutationChance = 1.0;          // chance a crossover child is also mutated
    double percentBreeding = 0.7;         // share of offspring made by crossover (rest: mutated copies)
    double breedingPoolPercentage = 0.5;  // best share of each species that may become a parent
    bool elitism = true;
};

class GeneticAlgorithm {
public:
    GeneticAlgorithm() = default;

    // seedNetwork: genome to clone & randomize for initial population
    // randomizeSeed = false: keep the seed's weights (genome 0 is an exact copy,
    // the rest are mutated copies) — used to continue from a saved network.
    void initialize(const NEATGenome& seedNetwork, const GeneticAlgorithmParams& params,
                    bool randomizeSeed = true);

    void nextGeneration();

    // Flattened view into the species (the canonical genome store).
    // Elements are references into specieList[i].genomeList. The references are
    // valid only until the next call that mutates specieList (e.g. nextGeneration()).
    std::vector<std::reference_wrapper<NEATGenome>> genomes();
    std::vector<std::reference_wrapper<const NEATGenome>> genomes() const;

    const NEATGenome* bestGenome() const { return _currentBestGenome; }

    int populationSize() const { return _populationSize; }

    // Stagnation tracking: counts generations without a new best fitness.
    int _generationsSinceImprovement = 0;
    double _bestFitnessEver = -1.0;

private:
    int _populationSize = 20;
    double _mutationChance = 1.0;
    double _percentToMate = 0.7;
    double _matingPopulationPercent = 0.5;
    bool _elitism = false;

    // Canonical genome store: each Specie owns its genomes (topology, weights,
    // fitness). There is no separate genomeList; genomes() is a derived view.
    std::vector<Specie> specieList;
    KMeansClusteringStrategy _speciationStrategy;

    NEATGenome* _currentBestGenome = nullptr;
    int _bestSpecieIdx = -1;

    double stagnationFactor() const {
        // returns 0.0 normally, grows slowly as stagnation persists (capped at 1.0)
        return std::min(1.0, (double)_generationsSinceImprovement / 25.0);
    }

    // helpers
    double eaElitismProportion() const { return 0.1; }
    double eaOffspringAsexualProportion() const { return std::clamp(1.0 - _percentToMate, 0.0, 1.0); }
    double eaSelectionProportion() const { return std::clamp(_matingPopulationPercent, 0.01, 1.0); }

    std::vector<SpecieStats> calcSpecieStats(int& offspringCount);
    std::vector<NEATGenome> createOffspring(const std::vector<SpecieStats>& stats, int offspringCount);
    void updateBestGenome();
    void sortSpecieGenomes();
    void probabilisticAdjustment(std::vector<SpecieStats>& stats, int totalTargetSizeInt);
};

} // namespace mech
