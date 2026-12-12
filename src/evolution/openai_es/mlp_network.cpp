#include "evolution/openai_es/mlp_network.h"
#include <algorithm>
#include <cmath>

namespace mech {

MlpNetwork::MlpNetwork(int in, int out, int hidden, int hidden2)
    : _in(in), _out(out), _hidden(hidden), _hidden2(std::max(0, hidden2)) {
    int n = paramCountFor(in, out, hidden, _hidden2);
    _params.assign(n, 0.0);
    _hiddenBuf.assign(hidden, 0.0);
    _hidden2Buf.assign(_hidden2, 0.0);
}

MlpNetwork::MlpNetwork(int in, int out, int hidden, const std::vector<double>& flatParams, double fitnessVal,
                       int hidden2)
    : _in(in), _out(out), _hidden(hidden), _hidden2(std::max(0, hidden2)), _params(flatParams), _fitness(fitnessVal) {
    _hiddenBuf.assign(hidden, 0.0);
    _hidden2Buf.assign(_hidden2, 0.0);
}

void MlpNetwork::setFlatParams(const std::vector<double>& p) {
    _params = p;
}

void MlpNetwork::setObsStats(double count, const std::vector<double>& mean, const std::vector<double>& stdDev) {
    if ((int)mean.size() != _in || (int)stdDev.size() != _in || _in <= 0) {
        _obsCount = 0.0;
        _obsMean.clear();
        _obsStd.clear();
        return;
    }
    _obsCount = count;
    _obsMean = mean;
    _obsStd = stdDev;
    for (double& s : _obsStd) s = std::max(s, kObsMinStd);
}

std::vector<double> MlpNetwork::compute(const std::vector<double>& input) {
    const double* x = input.data();
    const int given = std::min((int)input.size(), _in);

    // Training: remember the raw inputs for the strategy's running statistics.
    if (_collector) {
        ObsAccumulator& acc = *_collector;
        if ((int)acc.sum.size() != _in) {
            acc.sum.assign(_in, 0.0);
            acc.sumSq.assign(_in, 0.0);
        }
        acc.count += 1.0;
        for (int i = 0; i < given; ++i) {
            acc.sum[i] += x[i];
            acc.sumSq[i] += x[i] * x[i];
        }
    }
    if (!_obsMean.empty()) {
        _inBuf.resize(_in);
        for (int i = 0; i < given; ++i)
            _inBuf[i] = std::clamp((x[i] - _obsMean[i]) / _obsStd[i], -kObsClip, kObsClip);
        x = _inBuf.data();
    }

    // layout helpers
    int w1Size = _hidden * _in;

    // hidden = tanh(W1*in + b1)
    for (int h = 0; h < _hidden; ++h) {
        double sum = 0.0;
        int rowOff = h * _in;
        for (int i = 0; i < _in; ++i) {
            double inVal = (i < given) ? x[i] : 0.0;
            sum += _params[rowOff + i] * inVal;
        }
        sum += _params[w1Size + h];  // b1
        _hiddenBuf[h] = tanh_fast(sum);
    }

    // The last hidden layer and where the output layer's parameters start.
    const std::vector<double>* last = &_hiddenBuf;
    int lastSize = _hidden;
    int off = w1Size + _hidden;
    if (_hidden2 > 0) {
        // hidden2 = tanh(W2*hidden + b2)
        const int bOff = off + _hidden2 * _hidden;
        for (int k = 0; k < _hidden2; ++k) {
            double sum = 0.0;
            int rowOff = off + k * _hidden;
            for (int h = 0; h < _hidden; ++h) sum += _params[rowOff + h] * _hiddenBuf[h];
            sum += _params[bOff + k];
            _hidden2Buf[k] = tanh_fast(sum);
        }
        last = &_hidden2Buf;
        lastSize = _hidden2;
        off = bOff + _hidden2;
    }

    std::vector<double> out(_out, 0.0);
    const int bOff = off + _out * lastSize;
    for (int o = 0; o < _out; ++o) {
        double sum = 0.0;
        int rowOff = off + o * lastSize;
        for (int h = 0; h < lastSize; ++h) sum += _params[rowOff + h] * (*last)[h];
        sum += _params[bOff + o];
        out[o] = tanh_fast(sum);
    }
    return out;
}

std::unique_ptr<INetwork> MlpNetwork::clone() const {
    auto copy = std::make_unique<MlpNetwork>(*this);
    copy->_collector.reset();
    return copy;
}

std::unique_ptr<INetwork> MlpNetwork::cloneForTraining() const {
    return std::make_unique<MlpNetwork>(*this);
}

}  // namespace mech
