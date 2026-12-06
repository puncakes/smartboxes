#pragma once
#include <string>

namespace mech {

enum class EvoStrategyType {
    NEAT = 0,
    OpenAI_ES = 1
};

inline const char* strategyName(EvoStrategyType t) {
    switch (t) {
        case EvoStrategyType::NEAT: return "NEAT";
        case EvoStrategyType::OpenAI_ES: return "OpenAI-ES";
        default: return "Unknown";
    }
}

inline EvoStrategyType strategyFromString(const std::string& s) {
    if (s == "OpenAI-ES" || s == "openai_es" || s == "ES" || s == "es") return EvoStrategyType::OpenAI_ES;
    return EvoStrategyType::NEAT;
}

} // namespace mech
