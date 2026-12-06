#include "evolution/openai_es/mlp_network.h"
#include <algorithm>
#include <cmath>

namespace mech {

MlpNetwork::MlpNetwork(int in, int out, int hidden)
    : _in(in), _out(out), _hidden(hidden) {
    int n = paramCountFor(in, out, hidden);
    _params.assign(n, 0.0);
    _hiddenBuf.assign(hidden, 0.0);
}

MlpNetwork::MlpNetwork(int in, int out, int hidden, const std::vector<double>& flatParams, double fitnessVal)
    : _in(in), _out(out), _hidden(hidden), _params(flatParams), _fitness(fitnessVal) {
    _hiddenBuf.assign(hidden, 0.0);
}

void MlpNetwork::setFlatParams(const std::vector<double>& p) {
    _params = p;
}

std::vector<double> MlpNetwork::compute(const std::vector<double>& input) {
    // layout helpers
    int w1Size = _hidden * _in;
    int b1Size = _hidden;
    int w2Size = _out * _hidden;
    // b2 size = _out, starts after w2

    // hidden = tanh(W1*in + b1)
    for (int h = 0; h < _hidden; ++h) {
        double sum = 0.0;
        int rowOff = h * _in;
        for (int i = 0; i < _in; ++i) {
            double inVal = (i < (int)input.size()) ? input[i] : 0.0;
            sum += _params[rowOff + i] * inVal;
        }
        sum += _params[w1Size + h]; // b1
        _hiddenBuf[h] = tanh_fast(sum);
    }

    std::vector<double> out(_out, 0.0);
    int w2Off = w1Size + b1Size;
    int b2Off = w2Off + w2Size;
    for (int o = 0; o < _out; ++o) {
        double sum = 0.0;
        int rowOff = w2Off + o * _hidden;
        for (int h = 0; h < _hidden; ++h) sum += _params[rowOff + h] * _hiddenBuf[h];
        sum += _params[b2Off + o];
        out[o] = tanh_fast(sum);
    }
    return out;
}

std::unique_ptr<INetwork> MlpNetwork::clone() const {
    return std::make_unique<MlpNetwork>(_in, _out, _hidden, _params, _fitness);
}

} // namespace mech
