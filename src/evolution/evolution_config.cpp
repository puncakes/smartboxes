// Training parameters as JSON (embedded in saved robot designs).
#include "evolution/evolution_config.h"
#include "util/mini_json.h"
#include <algorithm>
#include <sstream>

namespace mech {

std::string trainingParamsToJson(const EvolutionConfig& c, bool withGravity) {
    std::ostringstream o;
    o << "{\n"
      << "  \"strategy\": \"" << strategyName(c.strategy) << "\",\n";
    if (withGravity) o << "  \"gravityY\": " << c.gravity.y << ",\n";
    o << "  \"population\": " << c.population << ",\n"
      << "  \"duration\": " << c.duration << ",\n"
      << "  \"timeStep\": " << c.timeStep << ",\n"
      << "  \"generations\": " << c.generations << ",\n"
      << "  \"terrainRandomize\": " << (c.env.procedural ? 1 : 0) << ",\n"
      << "  \"neatMutation\": " << c.neat.mutationChance << ", \"neatCrossover\": " << c.neat.percentBreeding
      << ", \"neatParentPool\": " << c.neat.breedingPoolPercentage << ", \"neatElitism\": " << (c.neat.elitism ? 1 : 0)
      << ",\n"
      << "  \"esLearningRate\": " << c.es.learningRate << ", \"esSigma\": " << c.es.sigma
      << ", \"esWeightDecay\": " << c.es.weightDecay << ", \"esMirrored\": " << (c.es.mirroredSampling ? 1 : 0)
      << ", \"esAdam\": " << (c.es.useAdam ? 1 : 0) << ", \"esRankNorm\": " << (c.es.rankNormalization ? 1 : 0)
      << ", \"esHidden\": " << c.es.hiddenSize << ",\n"
      << "  \"esRankTies\": " << (c.es.tieAwareRanks ? 1 : 0) << ", \"esObsNorm\": " << (c.es.obsNormalization ? 1 : 0)
      << ", \"esHidden2\": " << c.es.hiddenSize2 << "\n"
      << "}\n";
    return o.str();
}

bool trainingParamsFromJson(const std::string& text, EvolutionConfig& c) {
    if (text.find('{') == std::string::npos) return false;
    using json::extractValue;
    using json::toDouble;
    using json::toInt;
    auto num = [&](const char* k, double def) { return toDouble(extractValue(text, k), def); };
    auto flag = [&](const char* k, bool def) { return toInt(extractValue(text, k), def ? 1 : 0) != 0; };
    const std::string s = extractValue(text, "strategy");
    if (!s.empty()) c.strategy = strategyFromString(s);
    c.gravity.y = num("gravityY", c.gravity.y);
    c.population = std::max(2, toInt(extractValue(text, "population"), c.population));
    c.duration = std::max(0.5, num("duration", c.duration));
    c.timeStep = std::clamp(num("timeStep", c.timeStep), 1.0 / 1000.0, 0.1);
    c.generations = std::max(0, toInt(extractValue(text, "generations"), c.generations));
    c.env.procedural = flag("terrainRandomize", c.env.procedural);
    c.neat.mutationChance = std::clamp(num("neatMutation", c.neat.mutationChance), 0.0, 1.0);
    c.neat.percentBreeding = std::clamp(num("neatCrossover", c.neat.percentBreeding), 0.0, 1.0);
    c.neat.breedingPoolPercentage = std::clamp(num("neatParentPool", c.neat.breedingPoolPercentage), 0.01, 1.0);
    c.neat.elitism = flag("neatElitism", c.neat.elitism);
    c.es.learningRate = num("esLearningRate", c.es.learningRate);
    c.es.sigma = num("esSigma", c.es.sigma);
    c.es.weightDecay = num("esWeightDecay", c.es.weightDecay);
    c.es.mirroredSampling = flag("esMirrored", c.es.mirroredSampling);
    c.es.useAdam = flag("esAdam", c.es.useAdam);
    c.es.rankNormalization = flag("esRankNorm", c.es.rankNormalization);
    c.es.hiddenSize = std::max(1, toInt(extractValue(text, "esHidden"), c.es.hiddenSize));
    c.es.tieAwareRanks = flag("esRankTies", c.es.tieAwareRanks);
    c.es.obsNormalization = flag("esObsNorm", c.es.obsNormalization);
    c.es.hiddenSize2 = std::clamp(toInt(extractValue(text, "esHidden2"), c.es.hiddenSize2), 0, 256);
    return true;
}

void copyTrainingParams(const EvolutionConfig& from, EvolutionConfig& to) {
    to.strategy = from.strategy;
    to.population = from.population;
    to.duration = from.duration;
    to.timeStep = from.timeStep;
    to.generations = from.generations;
    to.neat = from.neat;
    to.es = from.es;
}

}  // namespace mech
