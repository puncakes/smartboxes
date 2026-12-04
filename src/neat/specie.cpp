#include "specie.h"
#include <algorithm>
#include <unordered_map>

namespace mech {

double measureDistance(const std::vector<NEATGenome::PositionEntry>& a,
                       const std::vector<NEATGenome::PositionEntry>& b) {
    // distance based on innovation id space
    std::unordered_map<int, double> wa, wb;
    for (const auto& e : a) wa[e.innovationId] = e.weight;
    for (const auto& e : b) wb[e.innovationId] = e.weight;

    double sumSq = 0.0;
    int count = 0;
    for (const auto& kv : wa) {
        auto it = wb.find(kv.first);
        double wbv = (it != wb.end()) ? it->second : 0.0;
        double d = kv.second - wbv;
        sumSq += d * d;
        count++;
    }
    for (const auto& kv : wb) {
        if (wa.find(kv.first) == wa.end()) {
            sumSq += kv.second * kv.second;
            count++;
        }
    }
    return count > 0 ? sqrt(sumSq) / (double)count : 0.0;
}

std::vector<NEATGenome::PositionEntry> calculateCentroid(
    const std::vector<std::vector<NEATGenome::PositionEntry>>& positions) {
    if (positions.empty()) return {};
    if (positions.size() == 1) return positions[0];

    std::unordered_map<int, double> sum;
    for (const auto& p : positions)
        for (const auto& e : p)
            sum[e.innovationId] += e.weight;

    std::vector<NEATGenome::PositionEntry> centroid;
    for (auto& kv : sum)
        centroid.push_back({kv.first, kv.second / (double)positions.size()});
    return centroid;
}

} // namespace mech
