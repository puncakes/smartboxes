#include "specie.h"
#include <algorithm>
#include <unordered_map>

namespace mech {

double measureDistance(const std::vector<NEATGenome::PositionEntry>& a,
                       const std::vector<NEATGenome::PositionEntry>& b) {
    // Both position vectors are sorted by innovationId (insertion order from
    // connectionList which is itself sorted). Merge in O(n+m) without hashing.
    size_t ia = 0, ib = 0;
    double sumSq = 0.0;
    int count = 0;

    while (ia < a.size() || ib < b.size()) {
        if (ib >= b.size() || (ia < a.size() && a[ia].innovationId < b[ib].innovationId)) {
            sumSq += a[ia].weight * a[ia].weight;
            ++ia; ++count;
        } else if (ia >= a.size() || b[ib].innovationId < a[ia].innovationId) {
            sumSq += b[ib].weight * b[ib].weight;
            ++ib; ++count;
        } else {
            const double d = a[ia].weight - b[ib].weight;
            sumSq += d * d;
            ++ia; ++ib; ++count;
        }
    }
    return count > 0 ? std::sqrt(sumSq) / static_cast<double>(count) : 0.0;
}

std::vector<NEATGenome::PositionEntry> calculateCentroid(
    const std::vector<std::vector<NEATGenome::PositionEntry>>& positions) {
    if (positions.empty()) return {};
    if (positions.size() == 1) return positions[0];

    std::unordered_map<int, double> sum;
    sum.reserve(positions.size() * 8);
    for (const auto& p : positions)
        for (const auto& e : p)
            sum[e.innovationId] += e.weight;

    std::vector<NEATGenome::PositionEntry> centroid;
    centroid.reserve(sum.size());
    for (auto& kv : sum)
        centroid.push_back({kv.first, kv.second / static_cast<double>(positions.size())});
    std::sort(centroid.begin(), centroid.end(),
              [](const auto& l, const auto& r){ return l.innovationId < r.innovationId; });
    return centroid;
}

} // namespace mech
