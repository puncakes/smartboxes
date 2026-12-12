#include "evolution/openai_es/openai_es_strategy.h"
#include "mech_math.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <iostream>

namespace mech {

double OpenAI_ES_Strategy::sampleGaussian() {
    // Box-Muller
    double u1 = rng.nextDouble(1e-9, 1.0);
    double u2 = rng.nextDouble(0.0, 1.0);
    double mag = std::sqrt(-2.0 * std::log(u1));
    return mag * std::cos(2.0 * M_PI * u2);
}

void OpenAI_ES_Strategy::initialize(int inputCount, int outputCount, const EvolutionConfig& cfg) {
    _cfg = cfg;
    _in = inputCount;
    _out = outputCount;
    _hidden = cfg.es.hiddenSize;
    if (_hidden < 1) _hidden = 1;
    if (_hidden > 256) _hidden = 256;
    _hidden2 = std::clamp(cfg.es.hiddenSize2, 0, 256);
    _paramDim = MlpNetwork::paramCountFor(_in, _out, _hidden, _hidden2);

    _theta.assign(_paramDim, 0.0);
    // Xavier-ish init
    double scale = std::sqrt(1.0 / std::max(1, _in));
    if (_hidden2 == 0) {
        for (int i = 0; i < _paramDim; ++i) _theta[i] = sampleGaussian() * scale * 0.5;
    } else {
        // Deeper network: each layer by its own fan-in, or the signal fades on the way through.
        const int layer1 = _hidden * _in + _hidden;
        const int layer2 = _hidden2 * _hidden + _hidden2;
        const double scale2 = std::sqrt(1.0 / _hidden), scaleOut = std::sqrt(1.0 / _hidden2);
        for (int i = 0; i < _paramDim; ++i) {
            const double s = i < layer1 ? scale : i < layer1 + layer2 ? scale2 : scaleOut;
            _theta[i] = sampleGaussian() * s * 0.5;
        }
    }

    _obsCount = 0.0;
    _obsSum.assign(_in, 0.0);
    _obsSumSq.assign(_in, 0.0);
    _obsFrozen = false;

    _m.assign(_paramDim, 0.0);
    _v.assign(_paramDim, 0.0);
    _adamStep = 0;
    _bestFitnessEver = -1e100;
    _bestTheta = _theta;

    // adjust population for mirrored sampling if needed
    int pop = cfg.population;
    if (_cfg.es.mirroredSampling && pop % 2 == 1) pop++;
    _cfg.population = pop;

    resamplePopulation();
}

bool OpenAI_ES_Strategy::seedFrom(const INetwork& net) {
    const auto* mlp = dynamic_cast<const MlpNetwork*>(&net);
    if (!mlp || mlp->inputCount() != _in || mlp->outputCount() != _out || mlp->hiddenSize() != _hidden ||
        mlp->hidden2Size() != _hidden2 || mlp->paramCount() != _paramDim)
        return false;
    // The seed's input statistics are part of what it learned: go on from them (or, with the setting off, keep
    // them as they are). A seed without any starts collecting only if the setting is on.
    _obsCount = 0.0;
    _obsSum.assign(_in, 0.0);
    _obsSumSq.assign(_in, 0.0);
    _obsFrozen = false;
    if (mlp->hasObsStats()) {
        _obsCount = std::max(1.0, mlp->obsCount());
        for (int i = 0; i < _in; ++i) {
            const double m = mlp->obsMean()[i], s = mlp->obsStd()[i];
            _obsSum[i] = m * _obsCount;
            _obsSumSq[i] = (s * s + m * m) * _obsCount;
        }
        _obsFrozen = !_cfg.es.obsNormalization;
    }
    _theta = mlp->getFlatParams();
    _bestTheta = _theta;
    _bestFitnessEver = -1e100;
    _m.assign(_paramDim, 0.0);
    _v.assign(_paramDim, 0.0);
    _adamStep = 0;
    resamplePopulation();
    return true;
}

void OpenAI_ES_Strategy::resamplePopulation() {
    int pop = _cfg.population;
    double sigma = _cfg.es.sigma;
    _population.clear();
    _population.reserve(pop);
    _noise.clear();
    _noise.reserve(pop);

    int mirroredPairs = _cfg.es.mirroredSampling ? pop / 2 : 0;

    for (int i = 0; i < pop; ++i) {
        std::vector<double> eps(_paramDim);
        if (_cfg.es.mirroredSampling) {
            if (i < mirroredPairs) {
                for (int d = 0; d < _paramDim; ++d) eps[d] = sampleGaussian();
            } else {
                // mirror of pair
                int mirrorIdx = i - mirroredPairs;
                for (int d = 0; d < _paramDim; ++d) eps[d] = -_noise[mirrorIdx][d];
            }
        } else {
            for (int d = 0; d < _paramDim; ++d) eps[d] = sampleGaussian();
        }
        _noise.push_back(eps);

        std::vector<double> params(_paramDim);
        for (int d = 0; d < _paramDim; ++d) params[d] = _theta[d] + sigma * eps[d];

        auto net = std::make_unique<MlpNetwork>(_in, _out, _hidden, params, 0.0, _hidden2);
        applyObsStats(*net);
        _population.push_back(std::move(net));
    }
}

// The statistics as they stand, frozen into `net` for the generation it is about to run, plus a fresh collector
// for what its robot sees meanwhile.
void OpenAI_ES_Strategy::applyObsStats(MlpNetwork& net) const {
    const bool collecting = _cfg.es.obsNormalization && !_obsFrozen;
    if (_obsCount > 0.0 && (collecting || _obsFrozen)) {
        std::vector<double> mean(_in), stdDev(_in);
        for (int i = 0; i < _in; ++i) {
            mean[i] = _obsSum[i] / _obsCount;
            const double var = _obsSumSq[i] / _obsCount - mean[i] * mean[i];
            stdDev[i] = std::sqrt(std::max(var, 0.0));  // floored by setObsStats
        }
        net.setObsStats(_obsCount, mean, stdDev);
    }
    if (collecting) net.setCollector(std::make_shared<ObsAccumulator>());
}

void OpenAI_ES_Strategy::mergeCollectors() {
    for (auto& p : _population) {
        const auto& acc = p->collector();
        if (!acc || acc->count <= 0.0 || (int)acc->sum.size() != _in) continue;
        _obsCount += acc->count;
        for (int i = 0; i < _in; ++i) {
            _obsSum[i] += acc->sum[i];
            _obsSumSq[i] += acc->sumSq[i];
        }
    }
}

void OpenAI_ES_Strategy::setFitnesses(const std::vector<double>& fitnesses) {
    _fitnesses = fitnesses;
    // pad if needed
    if ((int)_fitnesses.size() < _cfg.population) _fitnesses.resize(_cfg.population, 0.0);
    // track best
    for (size_t i = 0; i < _fitnesses.size() && i < _population.size(); ++i) {
        _population[i]->setFitness(_fitnesses[i]);
        if (_fitnesses[i] > _bestFitnessEver) {
            _bestFitnessEver = _fitnesses[i];
            _bestTheta = _population[i]->getFlatParams();
        }
    }
}

std::vector<double> OpenAI_ES_Strategy::normalizeFitness(const std::vector<double>& fits) const {
    if (!_cfg.es.rankNormalization) return fits;
    // Centered rank transformation: rank in [-0.5,0.5]
    size_t n = fits.size();
    if (n == 0) return {};
    std::vector<size_t> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return fits[a] < fits[b]; });
    std::vector<double> ranked(n);
    for (size_t rank = 0; rank < n; ++rank) {
        double r = (double)rank / (double)(n - 1);  // 0..1
        ranked[idx[rank]] = r - 0.5;  // -0.5..0.5
    }
    if (_cfg.es.tieAwareRanks) {
        // Equal fitnesses share the mean of their ranks: the sort's arbitrary order among them would otherwise
        // be a gradient made of noise (a whole population scoring alike now gives none at all).
        for (size_t a = 0; a < n;) {
            size_t b = a + 1;
            while (b < n && fits[idx[b]] == fits[idx[a]]) ++b;
            if (b - a > 1) {
                const double shared = 0.5 * (ranked[idx[a]] + ranked[idx[b - 1]]);
                for (size_t k = a; k < b; ++k) ranked[idx[k]] = shared;
            }
            a = b;
        }
    }
    // Optional: also scale by std if needed but centered is enough
    return ranked;
}

std::vector<double> OpenAI_ES_Strategy::computeGradients(const std::vector<double>& normFitness) const {
    int pop = _cfg.population;
    double sigma = _cfg.es.sigma;
    std::vector<double> grad(_paramDim, 0.0);
    if (pop == 0 || sigma < 1e-9) return grad;
    for (int i = 0; i < pop; ++i) {
        double f = (i < (int)normFitness.size()) ? normFitness[i] : 0.0;
        for (int d = 0; d < _paramDim; ++d) grad[d] += f * _noise[i][d];
    }
    double scale = 1.0 / (pop * sigma);
    for (int d = 0; d < _paramDim; ++d) grad[d] *= scale;
    // weight decay (L2) : gradient of 0.5*wd*||theta||^2 is wd*theta, subtract since we maximize
    double wd = _cfg.es.weightDecay;
    if (wd > 0)
        for (int d = 0; d < _paramDim; ++d) grad[d] -= wd * _theta[d];
    return grad;
}

void OpenAI_ES_Strategy::nextGeneration() {
    mergeCollectors();  // what this generation's robots saw scales the next one's inputs
    // compute normalized fitness
    auto norm = normalizeFitness(_fitnesses);
    auto grad = computeGradients(norm);

    double lr = _cfg.es.learningRate;
    if (_cfg.es.useAdam) {
        const double beta1 = 0.9, beta2 = 0.999, eps = 1e-8;
        _adamStep++;
        for (int d = 0; d < _paramDim; ++d) {
            _m[d] = beta1 * _m[d] + (1 - beta1) * grad[d];
            _v[d] = beta2 * _v[d] + (1 - beta2) * grad[d] * grad[d];
            double mHat = _m[d] / (1 - std::pow(beta1, _adamStep));
            double vHat = _v[d] / (1 - std::pow(beta2, _adamStep));
            _theta[d] += lr * mHat / (std::sqrt(vHat) + eps);
        }
    } else {
        for (int d = 0; d < _paramDim; ++d) _theta[d] += lr * grad[d];
    }

    std::cout << "[OpenAI-ES] gradNorm=";
    double gn = 0;
    for (auto g : grad) gn += g * g;
    gn = std::sqrt(gn);
    std::cout << gn << " best=" << _bestFitnessEver << " lr=" << lr << " sigma=" << _cfg.es.sigma << "\n";

    // resample for next generation
    resamplePopulation();
}

const INetwork* OpenAI_ES_Strategy::bestNetwork() const {
    if (_population.empty()) return nullptr;
    // return individual with best fitness in current pop, or best ever theta as fallback if no eval yet
    const INetwork* best = nullptr;
    double bf = -1e100;
    for (auto& p : _population)
        if (p->fitness() > bf) {
            bf = p->fitness();
            best = p.get();
        }
    // If we have a bestTheta with higher fitness, we could construct a temp network, but for display use current best.
    // For simplicity, if current best is far worse than ever, we still report ever's fitness via bestFitnessEver().
    return best;
}

}  // namespace mech
