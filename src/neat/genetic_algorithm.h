#pragma once

#include "neat/neat_genome.h"
#include "neat/kmeans_speciation.h"
#include "neat/roulette_wheel.h"
#include <vector>

namespace mech {

struct GeneticAlgorithmParams {
    int populationSize = 20;
    double mutationChance = 0.05;
    double percentBreeding = 0.2;
    double breedingPoolPercentage = 0.4;
    bool elitism = false;
};

class GeneticAlgorithm {
public:
    GeneticAlgorithm() = default;

    // seedNetwork: genome to clone & randomize for initial population
    void initialize(const NEATGenome& seedNetwork, const GeneticAlgorithmParams& params);

    void nextGeneration();

    const std::vector<NEATGenome>& genomes() const { return genomeList; }
    std::vector<NEATGenome>& genomes() { return genomeList; }

    const NEATGenome* bestGenome() const { return _currentBestGenome; }

    int populationSize() const { return _populationSize; }

    // Sync fitness from genomeList into species (genomeList order must match flattened species order).
    void syncFitnessToSpecies();

private:
    int _populationSize = 20;
    double _mutationChance = 0.05;
    double _percentToMate = 0.2;
    double _matingPopulationPercent = 0.4;
    bool _elitism = false;

    std::vector<NEATGenome> genomeList;
    std::vector<Specie> specieList;
    KMeansClusteringStrategy _speciationStrategy;

    NEATGenome* _currentBestGenome = nullptr;
    int _bestSpecieIdx = -1;

    // helpers
    double eaElitismProportion() const { return 0.1; }
    double eaOffspringAsexualProportion() const { return 0.3; }
    double eaSelectionProportion() const { return 0.5; }

    std::vector<SpecieStats> calcSpecieStats(int& offspringCount);
    std::vector<NEATGenome> createOffspring(const std::vector<SpecieStats>& stats, int offspringCount);
    bool trimSpeciesBackToElite(const std::vector<SpecieStats>& stats);
    void rebuildGenomeList();
    void clearAllSpecies();
    void updateBestGenome();
    void sortSpecieGenomes();
    void probabilisticAdjustment(std::vector<SpecieStats>& stats, int totalTargetSizeInt);
};

} // namespace mech
