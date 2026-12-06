#pragma once
#include "evolution/i_network.h"
#include "mech_math.h"
#include <vector>

namespace mech {

// Simple MLP: Input -> Hidden (tanh) -> Output (tanh)
// Flat parameter layout: W1 [hidden * in] , b1 [hidden], W2 [out * hidden], b2 [out]
class MlpNetwork : public INetwork {
public:
    MlpNetwork() = default;
    MlpNetwork(int in, int out, int hidden);
    // Construct from flat params
    MlpNetwork(int in, int out, int hidden, const std::vector<double>& flatParams, double fitnessVal = 0.0);

    std::vector<double> compute(const std::vector<double>& input) override;
    void setFitness(double f) override { _fitness = f; }
    double fitness() const override { return _fitness; }
    std::unique_ptr<INetwork> clone() const override;

    bool hasFlatParams() const override { return true; }
    std::vector<double> getFlatParams() const override { return _params; }
    void setFlatParams(const std::vector<double>& p) override;

    int inputCount() const override { return _in; }
    int outputCount() const override { return _out; }
    int hiddenSize() const { return _hidden; }
    int paramCount() const { return (int)_params.size(); }

    static int paramCountFor(int in, int out, int hidden) {
        return hidden * in + hidden + out * hidden + out;
    }

private:
    int _in = 0, _out = 0, _hidden = 0;
    std::vector<double> _params;
    double _fitness = 0.0;

    // scratch for forward pass
    mutable std::vector<double> _hiddenBuf;
};

} // namespace mech
