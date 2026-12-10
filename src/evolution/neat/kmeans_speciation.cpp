#include "kmeans_speciation.h"
#include "specie.h"
#include "evolution/neat/neat_genome.h"
#include "mech_math.h"
#include <algorithm>
#include <unordered_set>

namespace mech {

namespace {

// A specie's centroid kept up to date as genomes join: per-innovation weight
// sums (sorted by id) and the member count. Sums grow in genome order, one
// addition per member, exactly like calculateCentroid(), so the centroid is
// bit-identical to recomputing it from every member (which made the initial
// assignment O(n^2) in the population size).
struct RunningCentroid {
    std::vector<NEATGenome::PositionEntry> sum;
    std::vector<NEATGenome::PositionEntry> centroid;
    int count = 0;

    void add(const NEATGenome& g) {
        const auto& c = g.connectionList;  // sorted by innovation id
        std::vector<NEATGenome::PositionEntry> merged;
        merged.reserve(sum.size() + c.size());
        size_t a = 0, b = 0;
        while (a < sum.size() || b < c.size()) {
            if (b >= c.size() || (a < sum.size() && sum[a].innovationId < c[b].innovationIndex)) {
                merged.push_back(sum[a++]);
            } else if (a >= sum.size() || c[b].innovationIndex < sum[a].innovationId) {
                merged.push_back({c[b].innovationIndex, 0.0 + c[b].weight});
                ++b;
            } else {
                merged.push_back({sum[a].innovationId, sum[a].weight + c[b].weight});
                ++a;
                ++b;
            }
        }
        sum.swap(merged);
        ++count;
        const double n = static_cast<double>(count);
        centroid.resize(sum.size());
        for (size_t i = 0; i < sum.size(); ++i) centroid[i] = {sum[i].innovationId, sum[i].weight / n};
    }
};

}  // namespace

// Species are a pure function of `genomeList`: their previous contents are
// replaced. Every genome gets a specie; no specie is left empty while there
// are at least as many genomes as species.
void KMeansClusteringStrategy::speciateGenomes(std::vector<NEATGenome>& genomeList, std::vector<Specie>& specieList) {
    const int specieCount = (int)specieList.size();
    const int genomeCount = (int)genomeList.size();
    if (specieCount == 0) return;

    // Working membership: specie position of each genome. Species' genome
    // lists are only filled at the end (they hold copies, so moving a genome
    // between them mid-way would need to find and erase the old copy).
    std::vector<int> member(genomeCount, 0);

    // Online first pass: the first k genomes seed one specie each, every other
    // genome joins the specie with the nearest centroid so far.
    std::vector<RunningCentroid> acc(specieCount);
    for (int i = 0; i < genomeCount; i++) {
        int closest = i;
        if (i >= specieCount) {
            const auto& pos = genomeList[i].connectionList;
            closest = 0;
            double best = measureDistance(pos, acc[0].centroid);
            for (int s = 1; s < specieCount; ++s) {
                const double d = measureDistance(pos, acc[s].centroid);
                if (d < best) {
                    best = d;
                    closest = s;
                }
            }
        }
        member[i] = closest;
        acc[closest].add(genomeList[i]);
    }

    speciateUntilConvergence(genomeList, member, specieCount);

    // Publish: species' lists in genome order, specieIdx set on every copy.
    for (auto& s : specieList) s.genomeList.clear();
    for (int i = 0; i < genomeCount; i++) {
        Specie& s = specieList[member[i]];
        genomeList[i].specieIdx = s.idx;
        s.genomeList.push_back(genomeList[i]);
    }
}

// Centroids of the current membership (genome order within each specie).
static std::vector<RunningCentroid> centroidsOf(const std::vector<NEATGenome>& genomeList,
                                                const std::vector<int>& member, int specieCount) {
    std::vector<RunningCentroid> c(specieCount);
    for (size_t i = 0; i < genomeList.size(); ++i) c[member[i]].add(genomeList[i]);
    return c;
}

// Lloyd iterations: move every genome to the specie with the nearest centroid,
// recompute the centroids, repeat until nothing moves (or MAX_KMEANS_LOOPS).
void KMeansClusteringStrategy::speciateUntilConvergence(const std::vector<NEATGenome>& genomeList,
                                                        std::vector<int>& member, int specieCount) {
    const int genomeCount = (int)genomeList.size();
    for (int loops = 0; loops < MAX_KMEANS_LOOPS; ++loops) {
        const std::vector<RunningCentroid> c = centroidsOf(genomeList, member, specieCount);
        int reallocations = 0;
        for (int i = 0; i < genomeCount; i++) {
            const auto& pos = genomeList[i].connectionList;
            int closest = member[i];
            double best = measureDistance(pos, c[closest].centroid);
            for (int s = 0; s < specieCount; ++s) {
                if (s == member[i] || c[s].count == 0) continue;  // empty species are refilled below
                const double d = measureDistance(pos, c[s].centroid);
                if (d < best) {
                    best = d;
                    closest = s;
                }
            }
            if (closest != member[i]) {
                member[i] = closest;
                ++reallocations;
            }
        }
        if (reallocations == 0) break;
    }

    // Breeding needs every specie to have members: give each empty specie the
    // genome farthest from its own centroid (taken from a specie that keeps at
    // least one member).
    for (;;) {
        std::vector<int> size(specieCount, 0);
        for (int m : member) ++size[m];
        const int empty = (int)(std::find(size.begin(), size.end(), 0) - size.begin());
        if (empty >= specieCount) break;
        const std::vector<RunningCentroid> c = centroidsOf(genomeList, member, specieCount);
        int far = -1;
        double farD = -1.0;
        for (int i = 0; i < genomeCount; i++) {
            if (size[member[i]] < 2) continue;
            const double d = measureDistance(genomeList[i].connectionList, c[member[i]].centroid);
            if (d > farD) {
                farD = d;
                far = i;
            }
        }
        if (far < 0) break;  // fewer genomes than species
        member[far] = empty;
    }
}

}  // namespace mech
