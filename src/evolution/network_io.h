#pragma once
#include "evolution/i_network.h"
#include "evolution/evolution_strategy_type.h"
#include <memory>
#include <string>
#include <cstdint>

namespace mech {

// Metadata stored alongside a saved network ("neuralmech-network" JSON file).
struct NetworkFileInfo {
    EvoStrategyType strategy = EvoStrategyType::NEAT;
    int inputs = 0;
    int outputs = 0;
    int hidden = 0;  // OpenAI-ES MLP hidden size (0 for NEAT)
    int hidden2 = 0;  // its second hidden layer (0 = none)
    bool obsNorm = false;  // the MLP carries input statistics (observation normalisation)
    double fitness = 0.0;
    int generation = -1;
    int inputLayout = 0;  // robot input layout version (robot/input_layout.h); files without it are v1
    std::string design;  // informational: design file the network was trained on
    // Controller metadata (optional; see robot/controller_layout.h).
    std::string role;  // "single", "master" or "skill" ("" = unknown / classic)
    std::string subsystem;  // subsystem name
    std::string skill;  // skill name (role "skill")
    uint32_t layoutHash = 0;  // ControllerLayout::hash() of the layout it was trained on (0 = unknown)
    std::string path;  // set by loadNetwork: file it was read from
};

// Writes a NEAT genome (NeatNetworkAdapter) or MLP (MlpNetwork) to JSON.
// meta.strategy/inputs/outputs/hidden are taken from the network itself.
// Adding a strategy: add its network type here as well.
bool saveNetwork(const std::string& path, const INetwork& net, const NetworkFileInfo& meta, std::string* err = nullptr);

// Reads a file written by saveNetwork. Returns nullptr (and sets err) on failure.
std::unique_ptr<INetwork> loadNetwork(const std::string& path, NetworkFileInfo* meta, std::string* err = nullptr);

}  // namespace mech
