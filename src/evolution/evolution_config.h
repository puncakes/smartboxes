#pragma once
#include "mech_math.h"
#include "evolution/evolution_strategy_type.h"
#include "evolution/fitness_config.h"
#include "terrain/terrain.h"
#include <cmath>
#include <cstdint>
#include <string>

namespace mech {

// Training environment. With `procedural` on, the terrain is regenerated from
// `gen` at every generation (the whole population shares one terrain per
// generation so it is compared fairly); the champion is then chosen on a fixed
// validation set because raw fitness is not comparable across terrains.
struct EnvironmentConfig {
    bool procedural = false;
    GeneratorParams gen;  // type/length/difficulty; gen.seed is unused (see seed)
    uint64_t seed = 1;  // terrain seed for generation g = mix(seed, g)
    struct Curriculum {
        bool enabled = false;
        double start = 0.0, end = 1.0;  // difficulty ramps linearly start -> end
        int generations = 100;  // ... over this many generations, then holds
    } curriculum;
    int validateEvery = 5;  // generations between validation runs
    int validationTerrains = 3;  // fixed seeds, at the final difficulty

    double difficultyAt(int generation) const {
        if (!curriculum.enabled) return gen.difficulty;
        const double t = curriculum.generations > 0 ? std::min(1.0, (double)generation / curriculum.generations) : 1.0;
        return curriculum.start + (curriculum.end - curriculum.start) * t;
    }
    double finalDifficulty() const { return curriculum.enabled ? curriculum.end : gen.difficulty; }
};

struct EvolutionConfig {
    EvoStrategyType strategy = EvoStrategyType::OpenAI_ES;  // default training algorithm

    int population = 50;
    double duration = 7.0;
    double timeStep = 1.0 / 60.0;
    Vec2 gravity = Vec2(0, -9.81);
    int generations = 0;  // 0 = run forever

    FitnessConfig fitness;  // weighted-sum fitness (default: legacy max height x10)
    EnvironmentConfig env;  // terrain randomization / curriculum

    // NEAT-specific
    struct NeatParams {
        double mutationChance = 1.0;  // chance a crossover child is also mutated
        double percentBreeding = 0.7;  // share of offspring made by crossover
        double breedingPoolPercentage = 0.5;  // best share of each species eligible as parents
        bool elitism = true;
    } neat;

    // OpenAI-ES specific
    struct OpenAIESParams {
        double learningRate = 0.02;
        double sigma = 0.1;  // 0.02 was too small to leave flat fitness plateaus (all samples scored alike)
        double weightDecay = 0.005;
        bool mirroredSampling = true;
        bool useAdam = true;
        bool rankNormalization = true;
        int hiddenSize = 32;  // MLP hidden neurons
        // Optional, all off by default (a run without them is bit-identical to older builds):
        bool tieAwareRanks = false;  // equal fitnesses share the mean of their ranks (no noise step on a plateau)
        bool obsNormalization = false;  // inputs scaled by their running mean / std, saved with the network
        int hiddenSize2 = 0;  // second hidden layer's neurons (0 = one hidden layer)
    } es;
};

// Training parameters (strategy, population, timing, NEAT/ES settings,
// env.procedural) as a JSON object; saved inside robot designs. Fitness and
// terrain are stored separately, and so is gravity unless `withGravity` (a
// network slot's own settings). FromJson keeps fields missing from `json`.
// Copies the training parameters (strategy, population, timing, generations, NEAT / ES settings)
// and nothing else: gravity, fitness and env are left alone.
void copyTrainingParams(const EvolutionConfig& from, EvolutionConfig& to);
// True when the strategy needs an even population (ES with mirrored sampling) and it is odd.
inline bool needsEvenPopulation(const EvolutionConfig& c) {
    return c.strategy == EvoStrategyType::OpenAI_ES && c.es.mirroredSampling && c.population % 2 == 1;
}
std::string trainingParamsToJson(const EvolutionConfig& c, bool withGravity = false);
bool trainingParamsFromJson(const std::string& json, EvolutionConfig& c);

}  // namespace mech
