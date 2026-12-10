#pragma once
// Runs a robot's controllers: one per subsystem, each a single network or a
// master that picks one of several skill networks (hard select with a minimum
// hold time). One network may be the "trainee" (owned by the Robot and evolved);
// every other network is frozen, loaded once into a shared BrainTemplate and
// cloned per robot.

#include "evolution/i_network.h"
#include "robot/controller_layout.h"
#include <memory>
#include <string>
#include <vector>

namespace mech {

class RobotDesign;

// Immutable controller setup for one run, shared by every robot.
struct BrainTemplate {
    struct Ctrl {
        int subsystem = 0;
        std::string name;
        bool switched = false;
        double holdTime = 0.3;
        int signalCount = 0;
        ControllerLayout driver;   // Single network / every skill
        ControllerLayout master;   // switched only
        std::shared_ptr<const INetwork> single;                // frozen Single network (null = idle)
        std::shared_ptr<const INetwork> masterNet;             // frozen master (null = skill 0 only)
        std::vector<std::shared_ptr<const INetwork>> skills;   // frozen skills (null = idle)
        std::vector<std::string> skillNames;
        // Where the trainee plugs in (at most one controller has one set).
        bool traineeSingle = false;
        bool traineeMaster = false;
        int traineeSkill = -1;     // this skill runs alone, without the master
        std::vector<int> peerCtrl; // controller index for each of the subsystem's readPeers
        // Test drive: other networks a hotkey can swap in (driver layout).
        std::vector<std::shared_ptr<const INetwork>> alternates;
        std::vector<std::string> alternatePaths;
    };
    std::vector<Ctrl> ctrls;
    TrainTarget target;
    bool classic = true;   // single classic network: Robot uses the original path
    int fullOutputs = 0;   // robot output vector size
    std::vector<std::string> warnings;
    // Builds the template for `design` training `target`. Frozen networks are
    // loaded from their files and checked against their layouts; a file that
    // exists but does not fit is an error. Unset or not-yet-trained files warn (slot idles).
    // withTrainee = false: nothing is evolved; the target's own file is used too.
    static std::shared_ptr<BrainTemplate> build(const RobotDesign& design, const TrainTarget& target,
                                                bool withTrainee, std::string* err);
    // Classic template (no subsystems, main single network).
    static std::shared_ptr<BrainTemplate> classicTemplate();
    // Test drive: every network frozen (no trainee), plus the network files of
    // the design's test keys loaded as alternates. A file that does not load
    // only warns (its key does nothing).
    static std::shared_ptr<BrainTemplate> buildTest(const RobotDesign& design, std::string* err);
    // Controller index of a subsystem (-1 if none); alternate index of a path (-1 if not loaded).
    int ctrlIndex(int subsystemId) const;
    int alternateIndex(int ctrl, const std::string& path) const;
};

// A controller network file that exists (a set path without one = "not trained yet").
bool networkFileExists(const std::string& path);

// Loads `path` and checks it against `layout` (sizes, and the layout hash when
// the file records one). Returns nullptr and sets err on failure.
std::unique_ptr<INetwork> loadControllerNetwork(const std::string& path, const ControllerLayout& layout,
                                                std::string* err);

// Per-robot controller state.
class RobotBrain {
public:
    void init(std::shared_ptr<const BrainTemplate> tpl);
    bool active() const { return _tpl && !_tpl->classic; }
    const BrainTemplate* tpl() const { return _tpl.get(); }
    // Robot outputs for the full robot inputs. `trainee` may be null.
    std::vector<double> step(const std::vector<double>& fullIn, double dt, INetwork* trainee);
    // Active skill of a subsystem's controller (-1 if not switched / unknown).
    int activeSkill(int subsystemId) const;

    // Test drive: manual control per controller (indexed like tpl()->ctrls).
    // alt >= 0 runs that alternate network (the master is skipped); skill >= 0
    // forces that skill of a switched controller; idle = nothing drives it
    // (outputs 0). None set = the networks decide. Never set while training.
    struct Override {
        int skill = -1;
        int alt = -1;
        bool idle = false;
        bool operator==(const Override& o) const { return skill == o.skill && alt == o.alt && idle == o.idle; }
    };
    void setOverrides(const std::vector<Override>& o);
    // Override in effect on a subsystem's controller (default = none).
    Override overrideOf(int subsystemId) const;

private:
    struct Rt {
        std::unique_ptr<INetwork> single, master;
        std::vector<std::unique_ptr<INetwork>> skills;
        std::vector<std::unique_ptr<INetwork>> alts;
        Override ovr;
        int active = 0;
        double since = 0.0;
        std::vector<double> signals;
    };
    std::shared_ptr<const BrainTemplate> _tpl;
    std::vector<Rt> _rt;
    // Scratch (kept to avoid per-step allocation).
    std::vector<double> _in, _out;
    std::vector<std::vector<double>> _prevSignals;
    std::vector<int> _prevActive;
};

} // namespace mech
