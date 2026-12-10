#pragma once
#include "evolution/i_evolution_strategy.h"
#include <memory>

namespace mech {

std::unique_ptr<IEvolutionStrategy> makeStrategy(EvoStrategyType type);

}  // namespace mech
