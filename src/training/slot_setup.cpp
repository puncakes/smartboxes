#include "training/slot_setup.h"
#include "robot/robot_design.h"
#include "terrain/terrain.h"
#include "evolution/fitness_config.h"
#include <cctype>
#include <system_error>

namespace mech {

// ---------------------------------------------------------------------------
// Looking a slot up in the design
// ---------------------------------------------------------------------------

// The design field holding a slot's network path (null if the slot is gone).
std::string* slotPathRef(RobotDesign& d, const TrainTarget& t) {
    DesignSubsystem* s = d.findSubsystem(t.subsystem);
    if (!s) return nullptr;
    if (t.role == TrainTarget::Role::Single) return &s->network;
    if (t.role == TrainTarget::Role::Master) return &s->master;
    return (t.skill >= 0 && t.skill < (int)s->skills.size()) ? &s->skills[t.skill].network : nullptr;
}

DesignSkill* skillOf(RobotDesign& d, const TrainTarget& t) {
    if (t.role != TrainTarget::Role::Skill) return nullptr;
    DesignSubsystem* s = d.findSubsystem(t.subsystem);
    return (s && t.skill >= 0 && t.skill < (int)s->skills.size()) ? &s->skills[t.skill] : nullptr;
}
const DesignSkill* skillOf(const RobotDesign& d, const TrainTarget& t) {
    return skillOf(const_cast<RobotDesign&>(d), t);
}

std::string slotPath(const RobotDesign& d, const TrainTarget& t) {
    const std::string* path = slotPathRef(const_cast<RobotDesign&>(d), t);
    return path ? *path : std::string();
}

// A slot's own course / training settings: a skill's, or its subsystem's for
// the single / master network (null if the slot is gone).
SlotSetup* slotSetupRef(RobotDesign& d, const TrainTarget& t) {
    if (t.role == TrainTarget::Role::Skill) {
        DesignSkill* sk = skillOf(d, t);
        return sk ? &sk->setup : nullptr;
    }
    DesignSubsystem* s = d.findSubsystem(t.subsystem);
    return s ? &s->ctrlSetup : nullptr;
}
const SlotSetup* slotSetupRef(const RobotDesign& d, const TrainTarget& t) {
    return slotSetupRef(const_cast<RobotDesign&>(d), t);
}

// The same course run the other way: a generated terrain is generated again
// mirrored (dir=left toggled), any other one is mirrored about its spawn.
void flipTerrainInPlace(TerrainDesign& t) {
    if (t.generator.enabled) {
        t.generator.mirror = !t.generator.mirror;
        const std::string keepName = t.name;
        t.regenerate();
        t.name = keepName;
    } else {
        t.mirrorX(t.spawnX);
    }
}

std::string courseDirection(const TerrainDesign& t) {
    if (!t.hasFinish()) return "open ground";
    return t.finishX < t.spawnX ? "runs left" : "runs right";
}

// Direction a fitness function rewards: +1 right, -1 left, 0 neither / both.
int fitnessDirection(const FitnessConfig& f) {
    bool right = false, left = false;
    for (auto& t : f.terms) {
        if (!t.enabled || t.weight <= 0) continue;
        if (t.type == FitnessTermType::MoveRight) right = true;
        if (t.type == FitnessTermType::MoveLeft) left = true;
    }
    return right == left ? 0 : (right ? 1 : -1);
}

// ---------------------------------------------------------------------------
// Default network files
// ---------------------------------------------------------------------------

// Path for a slot that has none yet: next to the design, in "<design>_networks/".
std::string defaultSlotPath(const RobotDesign& d, const std::string& designFile, const TrainTarget& t) {
    namespace fs = std::filesystem;
    const DesignSubsystem* s = d.findSubsystem(t.subsystem);
    std::string leaf = s ? s->name : "sub" + std::to_string(t.subsystem);
    if (t.role == TrainTarget::Role::Master)
        leaf += "_master";
    else if (t.role == TrainTarget::Role::Skill && s && t.skill < (int)s->skills.size())
        leaf += "_" + s->skills[t.skill].name;
    for (char& ch : leaf)
        if (!std::isalnum((unsigned char)ch) && ch != '_' && ch != '-') ch = '_';
    if (designFile.empty()) return "networks/" + leaf + ".json";
    const fs::path p(designFile);
    return (p.parent_path() / (p.stem().string() + "_networks") / (leaf + ".json")).generic_string();
}

std::filesystem::path absNormal(const std::filesystem::path& p) {
    std::error_code ec;
    const std::filesystem::path a = std::filesystem::absolute(p, ec);
    return (ec ? p : a).lexically_normal();
}
// Folder defaultSlotPath() uses for a design file ("" = untitled).
std::filesystem::path defaultSlotDir(const std::string& designFile) {
    namespace fs = std::filesystem;
    if (designFile.empty()) return absNormal("networks");
    const fs::path p(designFile);
    return absNormal(p.parent_path() / (p.stem().string() + "_networks"));
}

}  // namespace mech
