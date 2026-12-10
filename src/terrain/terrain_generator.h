#pragma once

#include "terrain/terrain.h"
#include <string>

namespace mech {

// Deterministic: the same params always give the same terrain.
// Layout: flat start pad around x=0 (spawn), `length` metres of features,
// then a flat run-out; finishX is set at the end of the features.
TerrainDesign generateTerrain(const GeneratorParams& params);

// Parses "hills,seed=3,difficulty=0.4,length=60" (type first, then key=value
// pairs in any order; keys: seed, difficulty|d, length|len).
bool parseGeneratorSpec(const std::string& spec, GeneratorParams& out, std::string* err = nullptr);
// Inverse of parseGeneratorSpec: "type,seed=N,difficulty=D,length=L".
std::string formatGeneratorSpec(const GeneratorParams& params);

}  // namespace mech
