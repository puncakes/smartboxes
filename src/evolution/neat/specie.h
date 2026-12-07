#pragma once

#include "evolution/neat/neat_genome.h"
#include <vector>
#include <cstdint>
#include <cmath>

namespace mech {

struct Specie {
    uint32_t id;
    int idx;
    std::vector<NEATGenome> genomeList;

    Specie(uint32_t id_ = 0, int idx_ = 0) : id(id_), idx(idx_) {}
};

struct SpecieStats {
    double meanFitness = 0.0;
    double targetSizeReal = 0.0;
    int targetSizeInt = 0;
    int eliteSizeInt = 0;
    int offspringCount = 0;
    int offspringAsexualCount = 0;
    int offspringSexualCount = 0;
    int selectionSizeInt = 0;
};

// Distance between two genomes based on their positions
double measureDistance(const std::vector<NEATGenome::PositionEntry>& a,
                       const std::vector<NEATGenome::PositionEntry>& b);
// Same, reading a genome's connection list directly (no getPosition() copy).
double measureDistance(const std::vector<ConnectionGene>& a,
                       const std::vector<NEATGenome::PositionEntry>& b);

// Centroid of a list of positions
std::vector<NEATGenome::PositionEntry> calculateCentroid(
    const std::vector<std::vector<NEATGenome::PositionEntry>>& positions);
// Centroid of a specie's genomes, read straight from their connection lists.
std::vector<NEATGenome::PositionEntry> calculateCentroid(const std::vector<NEATGenome>& genomes);


} // namespace mech
