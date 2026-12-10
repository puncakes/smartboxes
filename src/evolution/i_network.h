#pragma once
#include <vector>
#include <memory>

namespace mech {

class INetwork {
public:
    virtual ~INetwork() = default;

    // Forward pass
    virtual std::vector<double> compute(const std::vector<double>& input) = 0;
    // Some networks are logically const but we keep non-const for buffer reuse
    virtual std::vector<double> compute(const std::vector<double>& input) const {
        return const_cast<INetwork*>(this)->compute(input);
    }

    virtual void setFitness(double f) = 0;
    virtual double fitness() const = 0;

    virtual std::unique_ptr<INetwork> clone() const = 0;

    // For weight-based strategies (ES): access to flat parameter vector if applicable
    virtual bool hasFlatParams() const { return false; }
    virtual std::vector<double> getFlatParams() const { return {}; }
    virtual void setFlatParams(const std::vector<double>&) {}

    virtual int inputCount() const = 0;
    virtual int outputCount() const = 0;
};

}  // namespace mech
