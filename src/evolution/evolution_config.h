#pragma once
#include "mech_math.h"
#include "evolution/evolution_strategy_type.h"
#include "evolution/fitness_config.h"

namespace mech {

struct EvolutionConfig {
    EvoStrategyType strategy = EvoStrategyType::NEAT;

    int population = 50;
    double duration = 7.0;
    double timeStep = 1.0 / 60.0;
    Vec2 gravity = Vec2(0, -9.81);
    int generations = 0;        // 0 = run forever
    bool useSineBlend = false;  // for editor single-robot demo

    FitnessConfig fitness;      // weighted-sum fitness (default: legacy max height x10)

    // NEAT-specific
    struct NeatParams {
        double mutationChance = 0.15;
        double percentBreeding = 0.3;
        double breedingPoolPercentage = 0.5;
        bool elitism = true;
    } neat;

    // OpenAI-ES specific
    struct OpenAIESParams {
        double learningRate = 0.02;
        double sigma = 0.02;
        double weightDecay = 0.005;
        bool mirroredSampling = true;
        bool useAdam = true;
        bool rankNormalization = true;
        int hiddenSize = 32; // MLP hidden neurons
    } es;

    // legacy flat fields for backwards compat (mirrors NeatParams)
    // kept as accessors so old code compiles
    double mutationChance() const { return neat.mutationChance; }
    double percentBreeding() const { return neat.percentBreeding; }
    double breedingPoolPercentage() const { return neat.breedingPoolPercentage; }
    bool elitism() const { return neat.elitism; }

    // For compat setters
    double& mutationChanceRef() { return neat.mutationChance; }
    double& percentBreedingRef() { return neat.percentBreeding; }
    double& breedingPoolPercentageRef() { return neat.breedingPoolPercentage; }
    bool& elitismRef() { return neat.elitism; }
};

} // namespace mech
