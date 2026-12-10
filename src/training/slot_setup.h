#pragma once
// Controller slots of a design: one network each (a controller's single network, its master, or one
// of its skills), named by a TrainTarget. Lookups into the design, the course a slot trains on and
// where its network file lives by default. Shared by the editor and the command-line modes.
#include "robot/controller_layout.h"
#include <filesystem>
#include <string>

namespace mech {

class RobotDesign;
struct DesignSkill;
struct SlotSetup;
struct TerrainDesign;
struct FitnessConfig;

// The design field holding a slot's network path (null if the slot is gone) / its value ("" if unset or gone).
std::string* slotPathRef(RobotDesign& d, const TrainTarget& t);
std::string slotPath(const RobotDesign& d, const TrainTarget& t);

// The skill a slot names (null for single / master slots and missing skills).
DesignSkill* skillOf(RobotDesign& d, const TrainTarget& t);
const DesignSkill* skillOf(const RobotDesign& d, const TrainTarget& t);

// A slot's own course / training settings: a skill's, or its subsystem's for the single / master
// network (null if the slot is gone).
SlotSetup* slotSetupRef(RobotDesign& d, const TrainTarget& t);
const SlotSetup* slotSetupRef(const RobotDesign& d, const TrainTarget& t);

// The same course run the other way: a generated terrain is generated again mirrored (dir=left
// toggled), any other one is mirrored about its spawn.
void flipTerrainInPlace(TerrainDesign& t);
// "runs left", "runs right" or "open ground" (no finish).
std::string courseDirection(const TerrainDesign& t);
// Direction a fitness function rewards: +1 right, -1 left, 0 neither / both.
int fitnessDirection(const FitnessConfig& f);

// File for a slot that has none yet: "<design>_networks/<sub>[_master|_<skill>].json" next to the
// design ("networks/..." while the design is untitled).
std::string defaultSlotPath(const RobotDesign& d, const std::string& designFile, const TrainTarget& t);
// Folder defaultSlotPath() uses for a design file ("" = untitled), absolute.
std::filesystem::path defaultSlotDir(const std::string& designFile);
// Absolute, lexically normalised path (for comparing paths that may be spelled differently).
std::filesystem::path absNormal(const std::filesystem::path& p);

}  // namespace mech
