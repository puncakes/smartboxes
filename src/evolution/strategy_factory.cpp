#include "evolution/strategy_factory.h"
#include "evolution/neat/neat_strategy.h"
#include "evolution/openai_es/openai_es_strategy.h"

namespace mech {

std::unique_ptr<IEvolutionStrategy> makeStrategy(EvoStrategyType type) {
    switch (type) {
        case EvoStrategyType::NEAT:
            return std::make_unique<NeatStrategy>();
        case EvoStrategyType::OpenAI_ES:
            return std::make_unique<OpenAI_ES_Strategy>();
        default:
            return std::make_unique<NeatStrategy>();
    }
}

} // namespace mech
