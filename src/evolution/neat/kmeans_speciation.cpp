#include "kmeans_speciation.h"
#include "specie.h"
#include "evolution/neat/neat_genome.h"
#include "mech_math.h"
#include <algorithm>
#include <unordered_set>

namespace mech {

void KMeansClusteringStrategy::speciateGenomes(std::vector<NEATGenome>& genomeList,
                                                std::vector<Specie>& specieList) {
    int specieCount = (int)specieList.size();
    int genomeCount = (int)genomeList.size();

    // assign first k genomes each to their own specie
    for (int i = 0; i < specieCount && i < genomeCount; i++) {
        Specie& specie = specieList[i];
        genomeList[i].specieIdx = specie.idx;
        specie.genomeList.push_back(genomeList[i]);
    }

    // allocate remaining genomes based on distance from centroids
    for (int i = specieCount; i < genomeCount; i++) {
        Specie* closest = findClosestSpecie(genomeList[i], specieList);
        genomeList[i].specieIdx = closest->idx;
        closest->genomeList.push_back(genomeList[i]);
    }

    speciateUntilConvergence(genomeList, specieList);
}

void KMeansClusteringStrategy::speciateOffspring(std::vector<NEATGenome>& offspringList,
                                                  std::vector<Specie>& specieList) {
    std::vector<std::vector<NEATGenome::PositionEntry>> centroids;
    centroids.reserve(specieList.size());
    for (auto& s : specieList) centroids.push_back(calculateSpecieCentroid(s));

    for (auto& genome : offspringList) {
        Specie* closest = findClosestSpecie(genome, specieList, centroids);
        closest->genomeList.push_back(genome);
        genome.specieIdx = closest->idx;
    }

    // flatten genome list
    std::vector<NEATGenome> genomeList;
    for (auto& s : specieList) {
        for (auto& g : s.genomeList)
            genomeList.push_back(g);
    }

    speciateUntilConvergence(genomeList, specieList);
}

void KMeansClusteringStrategy::speciateUntilConvergence(std::vector<NEATGenome>& genomeList,
                                                         std::vector<Specie>& specieList) {
    int specieCount = (int)specieList.size();
    std::vector<bool> specieModArr(specieCount, false);

    for (int loops = 0; loops < MAX_KMEANS_LOOPS; ++loops) {
        // Cache centroids once per iteration instead of recomputing per genome.
        std::vector<std::vector<NEATGenome::PositionEntry>> centroids;
        centroids.reserve(specieList.size());
        for (auto& s : specieList) centroids.push_back(calculateSpecieCentroid(s));

        int reallocations = 0;
        for (auto& genome : genomeList) {
            Specie* closest = findClosestSpecie(genome, specieList, centroids);
            if (genome.specieIdx != closest->idx) {
                specieModArr[genome.specieIdx] = true;
                specieModArr[closest->idx] = true;
                closest->genomeList.push_back(genome);
                genome.specieIdx = closest->idx;
                ++reallocations;
            }
        }

        // complete reallocations: remove genomes that moved to other species
        for (int i = 0; i < specieCount; i++) {
            if (!specieModArr[i]) continue;
            specieModArr[i] = false;
            Specie& specie = specieList[i];
            auto it = std::remove_if(specie.genomeList.begin(), specie.genomeList.end(),
                [&](const NEATGenome& g) { return g.specieIdx != specie.idx; });
            specie.genomeList.erase(it, specie.genomeList.end());
        }

        if (reallocations == 0) break;
    }
}

std::vector<NEATGenome::PositionEntry> KMeansClusteringStrategy::calculateSpecieCentroid(const Specie& specie) {
    if (specie.genomeList.size() == 1)
        return specie.genomeList[0].getPosition();

    std::vector<std::vector<NEATGenome::PositionEntry>> positions;
    for (const auto& g : specie.genomeList)
        positions.push_back(g.getPosition());
    return calculateCentroid(positions);
}

Specie* KMeansClusteringStrategy::findClosestSpecie(
    NEATGenome& genome, std::vector<Specie>& specieList,
    const std::vector<std::vector<NEATGenome::PositionEntry>>& centroids) {
    auto pos = genome.getPosition();
    Specie* closest = &specieList[0];
    double best = measureDistance(pos, centroids[0]);
    for (size_t i = 1; i < specieList.size(); ++i) {
        const double d = measureDistance(pos, centroids[i]);
        if (d < best) { best = d; closest = &specieList[i]; }
    }
    return closest;
}

// Legacy overload — computes centroids on the fly (used only from speciateGenomes initial pass).
Specie* KMeansClusteringStrategy::findClosestSpecie(NEATGenome& genome, std::vector<Specie>& specieList) {
    std::vector<std::vector<NEATGenome::PositionEntry>> centroids;
    centroids.reserve(specieList.size());
    for (auto& s : specieList) centroids.push_back(calculateSpecieCentroid(s));
    return findClosestSpecie(genome, specieList, centroids);
}

} // namespace mech
