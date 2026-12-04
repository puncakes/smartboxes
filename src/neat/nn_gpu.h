#pragma once

#include "neat/neat_genome.h"
#include <vector>
#include <cstdint>

namespace mech {

// Must match the std430 layout in shaders/nn_eval.comp
struct GenomeMeta {
    int32_t weightOffset;
    int32_t weightCount;
    int32_t inputOffset;
    int32_t inputCount;
    int32_t outputOffset;
    int32_t outputCount;
    int32_t layerCount;
    int32_t pad;
};

// GPU-accelerated NEAT network evaluator using OpenGL compute shaders.
// Packs multiple genomes into buffers and evaluates their forward passes in parallel.
// On platforms without compute shader support (e.g. macOS OpenGL 4.1), falls back to CPU.
class GpuNeuralEvaluator {
public:
    GpuNeuralEvaluator() = default;
    ~GpuNeuralEvaluator();

    bool init(int maxGenomes, int maxInputs, int maxOutputs, int maxWeights);

    void evaluate(const std::vector<const NEATGenome*>& genomes,
                  const std::vector<std::vector<double>>& inputs,
                  std::vector<std::vector<double>>& outputs);

    void shutdown();

    bool ready() const { return _ready; }

private:
#if !defined(__APPLE__)
    GLuint _program = 0;
    GLuint _weightBuffer = 0;
    GLuint _inputBuffer = 0;
    GLuint _outputBuffer = 0;
    GLuint _offsetBuffer = 0;
#endif

    int _maxGenomes = 0;
    int _maxInputs = 0;
    int _maxOutputs = 0;
    int _maxWeights = 0;

    bool _ready = false;
};

} // namespace mech
