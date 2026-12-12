#pragma once
#include "evolution/i_network.h"
#include "mech_math.h"
#include <memory>
#include <vector>

namespace mech {

// What one training robot's network saw during a generation: the raw inputs of every compute() call.
// The ES strategy merges these into its running input statistics (observation normalisation).
struct ObsAccumulator {
    double count = 0.0;
    std::vector<double> sum, sumSq;  // per input
};

// Simple MLP: Input -> Hidden (tanh) [-> Hidden2 (tanh)] -> Output (tanh)
// Flat parameter layout: W1 [hidden * in], b1 [hidden], then with a second hidden layer W2 [hidden2 * hidden],
// b2 [hidden2], then Wout [out * last], bout [out] (last = the last hidden layer's size).
//
// Optional input statistics (mean / std per input): when set, every input is normalised and clipped before the
// first layer. They are part of the network (cloned, saved), so a trained network behaves the same everywhere.
class MlpNetwork : public INetwork {
public:
    static constexpr double kObsClip = 5.0;  // normalised inputs are clipped to +-this
    static constexpr double kObsMinStd = 0.01;  // floor of an input's std (constant inputs)

    MlpNetwork() = default;
    MlpNetwork(int in, int out, int hidden, int hidden2 = 0);
    // Construct from flat params
    MlpNetwork(int in, int out, int hidden, const std::vector<double>& flatParams, double fitnessVal = 0.0,
               int hidden2 = 0);

    std::vector<double> compute(const std::vector<double>& input) override;
    void setFitness(double f) override { _fitness = f; }
    double fitness() const override { return _fitness; }
    // A frozen copy: same weights and input statistics, never collects.
    std::unique_ptr<INetwork> clone() const override;
    // The copy a training robot runs: also feeds this network's collector (see setCollector).
    std::unique_ptr<INetwork> cloneForTraining() const override;

    bool hasFlatParams() const override { return true; }
    std::vector<double> getFlatParams() const override { return _params; }
    void setFlatParams(const std::vector<double>& p) override;

    int inputCount() const override { return _in; }
    int outputCount() const override { return _out; }
    int hiddenSize() const { return _hidden; }
    int hidden2Size() const { return _hidden2; }  // 0 = one hidden layer
    int paramCount() const { return (int)_params.size(); }

    static int paramCountFor(int in, int out, int hidden, int hidden2 = 0) {
        if (hidden2 <= 0) return hidden * in + hidden + out * hidden + out;
        return hidden * in + hidden + hidden2 * hidden + hidden2 + out * hidden2 + out;
    }

    // Input statistics. `count` = how many samples they stand for (kept so that training can go on from a saved
    // network). Vectors of another size than the input count clear them.
    bool hasObsStats() const { return !_obsMean.empty(); }
    double obsCount() const { return _obsCount; }
    const std::vector<double>& obsMean() const { return _obsMean; }
    const std::vector<double>& obsStd() const { return _obsStd; }
    void setObsStats(double count, const std::vector<double>& mean, const std::vector<double>& stdDev);

    // Training only: where compute() adds the raw inputs it is given. Touched by one robot (one thread) at a time.
    void setCollector(std::shared_ptr<ObsAccumulator> c) { _collector = std::move(c); }
    const std::shared_ptr<ObsAccumulator>& collector() const { return _collector; }

private:
    int _in = 0, _out = 0, _hidden = 0, _hidden2 = 0;
    std::vector<double> _params;
    double _fitness = 0.0;

    double _obsCount = 0.0;
    std::vector<double> _obsMean, _obsStd;  // empty = inputs used as they are
    std::shared_ptr<ObsAccumulator> _collector;

    // scratch for forward pass
    mutable std::vector<double> _hiddenBuf, _hidden2Buf, _inBuf;
};

}  // namespace mech
