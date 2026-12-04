#include "neat/nn_gpu.h"
#include <iostream>
#include <cstring>

namespace mech {

GpuNeuralEvaluator::~GpuNeuralEvaluator() {
    shutdown();
}

bool GpuNeuralEvaluator::init(int /*maxGenomes*/, int /*maxInputs*/, int /*maxOutputs*/, int /*maxWeights*/) {
#if defined(__APPLE__)
    // macOS OpenGL (4.1) lacks compute shader support; GPU evaluator disabled.
    _ready = false;
    return false;
#else
    _maxGenomes = maxGenomes;
    _maxInputs = maxInputs;
    _maxOutputs = maxOutputs;
    _maxWeights = maxWeights;

    std::ifstream f("shaders/nn_eval.comp");
    std::stringstream ss;
    ss << f.rdbuf();
    std::string src = ss.str();
    GLuint cs = glCreateShader(GL_COMPUTE_SHADER);
    const char* cstr = src.c_str();
    glShaderSource(cs, 1, &cstr, nullptr);
    glCompileShader(cs);
    int ok = 0;
    glGetShaderiv(cs, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(cs, 1024, nullptr, log);
        std::cerr << "Compute shader error: " << log << "\n";
        return false;
    }
    _program = glCreateProgram();
    glAttachShader(_program, cs);
    glLinkProgram(_program);
    glGetProgramiv(_program, GL_LINK_STATUS, &ok);
    glDeleteShader(cs);
    if (!ok) return false;

    glGenBuffers(1, &_weightBuffer);
    glGenBuffers(1, &_inputBuffer);
    glGenBuffers(1, &_outputBuffer);
    glGenBuffers(1, &_offsetBuffer);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _weightBuffer);
    glBufferData(GL_SHADER_STORAGE_BUFFER, maxGenomes * maxWeights * sizeof(double), nullptr, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _inputBuffer);
    glBufferData(GL_SHADER_STORAGE_BUFFER, maxGenomes * maxInputs * sizeof(double), nullptr, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _outputBuffer);
    glBufferData(GL_SHADER_STORAGE_BUFFER, maxGenomes * maxOutputs * sizeof(double), nullptr, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _offsetBuffer);
    glBufferData(GL_SHADER_STORAGE_BUFFER, maxGenomes * sizeof(GenomeMeta), nullptr, GL_DYNAMIC_DRAW);

    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, _weightBuffer);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, _inputBuffer);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, _outputBuffer);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, _offsetBuffer);

    _ready = true;
    return true;
#endif
}

void GpuNeuralEvaluator::evaluate(const std::vector<const NEATGenome*>& genomes,
                                   const std::vector<std::vector<double>>& inputs,
                                   std::vector<std::vector<double>>& outputs) {
#if defined(__APPLE__)
    // CPU fallback on macOS: evaluate each genome directly.
    outputs.resize(genomes.size());
    for (size_t i = 0; i < genomes.size(); i++) {
        outputs[i] = genomes[i]->compute(inputs[i]);
    }
    return;
#else
    if (!_ready) return;

    int count = (int)genomes.size();
    outputs.resize(count);

    std::vector<double> weightData(count * _maxWeights, 0.0);
    std::vector<double> inputData(count * _maxInputs, 0.0);
    std::vector<GenomeMeta> metaData(count);

    for (int i = 0; i < count; i++) {
        const NEATGenome* g = genomes[i];
        auto& meta = metaData[i];
        meta.weightOffset = i * _maxWeights;
        meta.weightCount = (int)g->connectionList.size();
        meta.inputOffset = i * _maxInputs;
        meta.inputCount = _maxInputs;
        meta.outputOffset = i * _maxOutputs;
        meta.outputCount = _maxOutputs;
        meta.layerCount = (int)g->networkLayers.size();
        meta.pad = 0;

        for (int j = 0; j < _maxInputs && j < (int)inputs[i].size(); j++)
            inputData[i * _maxInputs + j] = inputs[i][j];

        int wIdx = i * _maxWeights;
        for (const auto& cg : g->connectionList) {
            weightData[wIdx++] = cg.weight;
        }
    }

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _weightBuffer);
    glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, weightData.size() * sizeof(double), weightData.data());
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _inputBuffer);
    glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, inputData.size() * sizeof(double), inputData.data());
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _offsetBuffer);
    glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, metaData.size() * sizeof(GenomeMeta), metaData.data());

    glUseProgram(_program);
    int groups = (count + 63) / 64;
    glDispatchCompute(groups, 1, 1);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    std::vector<double> readBack(count * _maxOutputs);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, _outputBuffer);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, readBack.size() * sizeof(double), readBack.data());

    for (int i = 0; i < count; i++) {
        outputs[i].resize(_maxOutputs);
        for (int j = 0; j < _maxOutputs; j++)
            outputs[i][j] = readBack[i * _maxOutputs + j];
    }
#endif
}

void GpuNeuralEvaluator::shutdown() {
#if !defined(__APPLE__)
    if (_weightBuffer) glDeleteBuffers(1, &_weightBuffer);
    if (_inputBuffer) glDeleteBuffers(1, &_inputBuffer);
    if (_outputBuffer) glDeleteBuffers(1, &_outputBuffer);
    if (_offsetBuffer) glDeleteBuffers(1, &_offsetBuffer);
    if (_program) glDeleteProgram(_program);
#endif
    _ready = false;
}

} // namespace mech
