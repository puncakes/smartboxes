#pragma once
// How a --design file shapes a command-line run: the training parameters, fitness, terrain and
// network saved with it (DesignLinks, and the --train-target slot's own SlotSetup) are the
// defaults; explicit flags always win.
#include "app/cli_options.h"
#include "terrain/terrain.h"

namespace mech {

// Before the flags are parsed: the design's (or the --train-target slot's own) saved training
// parameters become the defaults in o.config / o.generations / o.terrainRandom.
void applyDesignTrainingDefaults(int argc, char** argv, CliOptions& o);

// After the flags are parsed: the design's fitness function and its linked network / terrain
// (the --train-target slot's own course first) fill in whatever no flag set.
void applyDesignLinks(CliOptions& o);

// The terrain to run on (file, generator or flat default; flipped for a flipped slot course) and
// the procedural-terrain setup in o.config.env. False: an error was printed.
bool buildTerrain(CliOptions& o, TerrainDesign& terrain);

}  // namespace mech
