#pragma once
#include "evolution/i_network.h"
#include "evolution/neat/neat_genome.h"

namespace mech {

class NeatNetworkAdapter : public INetwork {
public:
    explicit NeatNetworkAdapter(int in, int out) : _genome(in, out) {}
    explicit NeatNetworkAdapter(NEATGenome&& g) : _genome(std::move(g)) {}
    explicit NeatNetworkAdapter(const NEATGenome& g) : _genome(g) {}

    std::vector<double> compute(const std::vector<double>& input) override {
        return _genome.compute(input);
    }

    void setFitness(double f) override { _genome.setFitness(f); }
    double fitness() const override { return _genome.fitness; }

    std::unique_ptr<INetwork> clone() const override {
        return std::make_unique<NeatNetworkAdapter>(_genome);
    }

    int inputCount() const override { return _genome.inputCount; }
    int outputCount() const override { return _genome.outputCount; }

    // Access underlying genome for GA operations
    NEATGenome& genome() { return _genome; }
    const NEATGenome& genome() const { return _genome; }

private:
    NEATGenome _genome;
};

} // namespace mech
