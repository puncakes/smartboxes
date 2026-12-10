#pragma once

#include "evolution/neat/specie.h"
#include <vector>

namespace mech {

// k-means speciation (k = the number of species, fixed): genomes are grouped
// by the distance between their connection weights (measureDistance).
class KMeansClusteringStrategy {
public:
    static const int MAX_KMEANS_LOOPS = 5;

    // Distributes genomeList over specieList (replacing what the species held)
    // and sets each genome's specieIdx.
    void speciateGenomes(std::vector<NEATGenome>& genomeList, std::vector<Specie>& specieList);

private:
    // member[i]: specie position of genomeList[i]; refined in place.
    void speciateUntilConvergence(const std::vector<NEATGenome>& genomeList, std::vector<int>& member,
                                  int specieCount);
};

} // namespace mech
