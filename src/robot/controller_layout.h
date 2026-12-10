#pragma once
// Per-controller network layouts: which robot inputs/outputs each subsystem's
// networks see and drive, plus the controller-only extras (signals, peer
// skills, master skill scores). See RobotDesign::mainSub / subsystems.

#include "robot/input_layout.h"
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace mech {

class RobotDesign;

// The one network that evolves during training; every other network of the
// robot is frozen (loaded from its file).
struct TrainTarget {
    enum class Role { Single, Master, Skill };
    int subsystem = 0;
    Role role = Role::Single;
    int skill = 0; // Skill: index into the subsystem's skill list
    bool operator==(const TrainTarget& o) const {
        return subsystem == o.subsystem && role == o.role && (role != Role::Skill || skill == o.skill);
    }
    bool operator!=(const TrainTarget& o) const { return !(*this == o); }
};
// "main", "tail", "main:master", "main:skill:walk".
std::string trainTargetLabel(const RobotDesign& d, const TrainTarget& t);
// Parses a label as above (subsystem by name or id, skill by name or index).
bool parseTrainTarget(const RobotDesign& d, const std::string& spec, TrainTarget& out, std::string* err = nullptr);
// Numeric slot specs used by editor buttons: "<subId>:single", "<subId>:master",
// "<subId>:skill:<index>" (parseTrainTarget takes names, for the CLI).
std::string slotSpec(const TrainTarget& t);
bool parseSlotSpec(const std::string& spec, TrainTarget& t);
bool validTrainTarget(const RobotDesign& d, const TrainTarget& t, std::string* err = nullptr);
// Every valid target, in subsystem order (Single, or Master then each skill).
std::vector<TrainTarget> allTrainTargets(const RobotDesign& d);
// The target itself if valid, otherwise the first valid one (main Single by default).
TrainTarget sanitizeTrainTarget(const RobotDesign& d, const TrainTarget& t);

// Driver: the network that drives the subsystem's outputs (a Single network or
// any skill; all skills share this layout). Master: scores the skills.
enum class ControllerRole { Driver, Master };

struct ControllerLayout {
    int subsystem = 0;
    ControllerRole role = ControllerRole::Driver;
    std::vector<int> inIdx;               // indices into the robot input vector
    std::vector<InputChannel> extraIn;    // appended after the inIdx inputs
    std::vector<int> outIdx;              // indices into the robot output vector (Driver)
    std::vector<OutputChannel> extraOut;  // appended after the outIdx outputs
    std::vector<std::string> inNames, outNames;

    int inputCount() const { return (int)inNames.size(); }
    int outputCount() const { return (int)outNames.size(); }
    // Network sizes (same minimums the classic single network always used).
    int networkInputs() const { return std::max(4, inputCount()); }
    int networkOutputs() const { return std::max(1, outputCount()); }
    // FNV-1a of every channel's kind, item id and sub-index (not its name, so
    // renaming parts keeps networks valid). Saved networks record it ("layoutHash").
    uint32_t hash() const { return hashValue; }
    uint32_t hashValue = 0;
};

ControllerLayout buildControllerLayout(const RobotDesign& d, int subsystemId, ControllerRole role,
                                       const std::vector<InputChannel>& fullIn,
                                       const std::vector<OutputChannel>& fullOut);
ControllerLayout buildControllerLayout(const RobotDesign& d, int subsystemId, ControllerRole role);
ControllerLayout trainTargetLayout(const RobotDesign& d, const TrainTarget& t);

// Subsystem owning a channel's source item; -1 = robot-wide (every scope sees it).
int channelOwner(const RobotDesign& d, const InputChannel& ch);
int channelOwner(const RobotDesign& d, const OutputChannel& ch);

} // namespace mech
