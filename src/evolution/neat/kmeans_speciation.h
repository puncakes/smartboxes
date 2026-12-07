#pragma once

#include "evolution/neat/specie.h"
#include <vector>

namespace mech {

class KMeansClusteringStrategy {
public:
    static const int MAX_KMEANS_LOOPS = 5;

    void speciateGenomes(std::vector<NEATGenome>& genomeList, std::vector<Specie>& specieList);
    void speciateOffspring(std::vector<NEATGenome>& offspringList, std::vector<Specie>& specieList);

private:
    void speciateUntilConvergence(std::vector<NEATGenome>& genomeList, std::vector<Specie>& specieList);
    std::vector<NEATGenome::PositionEntry> calculateSpecieCentroid(const Specie& specie);
    Specie* findClosestSpecie(NEATGenome& genome, std::vector<Specie>& specieList,
                                const std::vector<std::vector<NEATGenome::PositionEntry>>& centroids);
    Specie* findClosestSpecie(NEATGenome& genome, std::vector<Specie>& specieList);
};

} // namespace mech
