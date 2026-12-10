#pragma once
// The program's modes; main() picks one from the command line. Each returns the process exit code.
#include "app/cli_options.h"
#include "robot/controller_layout.h"
#include "terrain/terrain.h"
#include <string>

namespace mech {

class RobotDesign;

// --check-design F: a design's network channels and controllers (stderr) and its re-saved JSON (stdout).
int checkDesign(const std::string& path);

// --headless: train without a window, then save the champion (or run the --bench-sessions benchmark).
int runHeadless(CliOptions& o, const TerrainDesign& terrain);

// --bench-sessions N: how fast N concurrent training sessions (the editor's Skills & Sessions,
// Fast) simulate, against one runner with their total population.
int benchSessions(const RobotDesign& design, const TrainTarget& target, EvolutionConfig cfg,
                  const TerrainDesign& terrain, int sessions, double seconds);

// Default: the robot editor (also drives the --screenshot* flags).
int runEditor(const CliOptions& o, const TerrainDesign& terrain);

}  // namespace mech
