#include "specie.h"
#include <algorithm>
#include <unordered_map>

namespace mech {

static inline int idOf(const NEATGenome::PositionEntry& e) {
    return e.innovationId;
}
static inline double weightOf(const NEATGenome::PositionEntry& e) {
    return e.weight;
}
static inline int idOf(const ConnectionGene& c) {
    return c.innovationIndex;
}
static inline double weightOf(const ConnectionGene& c) {
    return c.weight;
}

// Both lists are sorted by innovation id (connectionList is kept sorted, and a
// position mirrors it). Merge in O(n+m) without hashing.
template <class EA, class EB>
static double mergeDistance(const std::vector<EA>& a, const std::vector<EB>& b) {
    size_t ia = 0, ib = 0;
    double sumSq = 0.0;
    int count = 0;

    while (ia < a.size() || ib < b.size()) {
        if (ib >= b.size() || (ia < a.size() && idOf(a[ia]) < idOf(b[ib]))) {
            sumSq += weightOf(a[ia]) * weightOf(a[ia]);
            ++ia;
            ++count;
        } else if (ia >= a.size() || idOf(b[ib]) < idOf(a[ia])) {
            sumSq += weightOf(b[ib]) * weightOf(b[ib]);
            ++ib;
            ++count;
        } else {
            const double d = weightOf(a[ia]) - weightOf(b[ib]);
            sumSq += d * d;
            ++ia;
            ++ib;
            ++count;
        }
    }
    return count > 0 ? std::sqrt(sumSq) / static_cast<double>(count) : 0.0;
}

double measureDistance(const std::vector<NEATGenome::PositionEntry>& a,
                       const std::vector<NEATGenome::PositionEntry>& b) {
    return mergeDistance(a, b);
}

double measureDistance(const std::vector<ConnectionGene>& a, const std::vector<NEATGenome::PositionEntry>& b) {
    return mergeDistance(a, b);
}

std::vector<NEATGenome::PositionEntry> calculateCentroid(const std::vector<NEATGenome>& genomes) {
    if (genomes.empty()) return {};
    if (genomes.size() == 1) return genomes[0].getPosition();

    // Gather every (id, weight) in genome order, then stable-sort by id: each
    // id's weights stay in genome order, so they are summed in exactly the same
    // order as the hash-map accumulation in the overload below.
    size_t total = 0;
    for (const auto& g : genomes) total += g.connectionList.size();
    std::vector<NEATGenome::PositionEntry> all;
    all.reserve(total);
    for (const auto& g : genomes)
        for (const auto& c : g.connectionList) all.push_back({c.innovationIndex, c.weight});
    std::stable_sort(all.begin(), all.end(),
                     [](const auto& l, const auto& r) { return l.innovationId < r.innovationId; });

    const double n = static_cast<double>(genomes.size());
    std::vector<NEATGenome::PositionEntry> centroid;
    for (size_t i = 0; i < all.size();) {
        const int id = all[i].innovationId;
        double sum = 0.0;
        for (; i < all.size() && all[i].innovationId == id; ++i) sum += all[i].weight;
        centroid.push_back({id, sum / n});
    }
    return centroid;
}

std::vector<NEATGenome::PositionEntry>
calculateCentroid(const std::vector<std::vector<NEATGenome::PositionEntry>>& positions) {
    if (positions.empty()) return {};
    if (positions.size() == 1) return positions[0];

    std::unordered_map<int, double> sum;
    sum.reserve(positions.size() * 8);
    for (const auto& p : positions)
        for (const auto& e : p) sum[e.innovationId] += e.weight;

    std::vector<NEATGenome::PositionEntry> centroid;
    centroid.reserve(sum.size());
    for (auto& kv : sum) centroid.push_back({kv.first, kv.second / static_cast<double>(positions.size())});
    std::sort(centroid.begin(), centroid.end(),
              [](const auto& l, const auto& r) { return l.innovationId < r.innovationId; });
    return centroid;
}

}  // namespace mech
