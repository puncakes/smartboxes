#pragma once

#include "terrain/level_data.h"
#include <cstdint>
#include <string>

namespace mech {

struct TerrainDesign;

// Scripted events of a level (LevelEvent / LevelAction / LevelSpawner, terrain/level_data.h).
//
// The rule that keeps a population in one world exact: nothing is created while a level runs.
// expandEvents turns every spawner into its `max` ordinary enemies / items at seeded places, all
// hidden, and marks the authored elements some Show action names as hidden. After that a level is
// a fixed list again; LevelProgress only decides when each hidden one appears.

// Call once on a robot's own copy of the level, before LevelProgress::begin (it does nothing the
// second time, and nothing on a level without events). `terrain` gives the ground for spawners
// that put their things on it (nullptr = places are used as drawn).
void expandEvents(LevelData& level, const TerrainDesign* terrain);

// [0, 1): whether firing number `fire` of event `eventId` happens under `seed` (LevelEvent::chance).
double eventRoll(uint64_t seed, int eventId, int fire);

// The "lvEvents" / "lvSpawners" members of a terrain object (each starting with ",\n"; "" when
// there are none), and back.
std::string levelEventsToJson(const LevelData& level);
void levelEventsFromJson(const std::string& terrainJson, LevelData& level);

}  // namespace mech
