#pragma once

#include "physics/physics.h"
#include "evolution/i_network.h"
#include "evolution/fitness_config.h"
#include "robot/input_layout.h"
#include "robot/robot_design.h"
#include "robot/robot_brain.h"
#include <vector>
#include <cstdint>
#include <memory>

namespace mech {

struct TerrainDesign;

class Robot {
public:
    Robot() = delete;
    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;
    Robot(Robot&&) noexcept = default;
    Robot& operator=(Robot&&) noexcept = default;

    Robot(int inputCount, int outputCount);

    // Build from an editable design. ownerId is used for collision filtering:
    // robots with different ownerIds do not collide.
    void buildFromDesign(PhysicsWorld& world, const class RobotDesign& design, double startX = 0.0, double startY = 0.0,
                         int ownerId = -1);
    // collisionSlot: distinct per robot within a world; used when the design
    // enables self-collision (see Body::collisionSlot).
    // finishX: terrain finish line (NAN = none), used by the goal compass and ray hit types.
    void buildFromDesignOffset(PhysicsWorld& world, const class RobotDesign& design, Vec2 offset, int ownerId = -1,
                               int collisionSlot = 0, double finishX = NAN);

    // Fills inputs in buildInputLayout() order (padded/truncated to inputCount).
    std::vector<double> getInputs() const;
    // The same, unpadded (exactly buildInputLayout(design).size() values).
    std::vector<double> sensorInputs() const;
    // One control step: sense, run the controllers (or the single classic
    // network) and applyOutputs(). Call once per physics step.
    void think();
    // Controllers for designs with subsystems / skill libraries. Without one
    // (or with a classic template) think() runs network() on getInputs().
    void setBrain(std::shared_ptr<const BrainTemplate> tpl) { _controller.init(std::move(tpl)); }
    const RobotBrain& controller() const { return _controller; }
    RobotBrain& controller() { return _controller; }
    const std::vector<InputChannel>& inputLayout() const { return _layout; }
    const std::vector<OutputChannel>& outputLayout() const { return _outLayout; }
    // Drives actuators from network outputs and advances per-step robot state
    // (clock, energy, cooldowns, grips, joint breaking). Call once per physics step.
    void applyOutputs(const std::vector<double>& outputs);

    // How an episode of `duration` seconds is scored: the fitness' scoring rounds and its
    // hands-off score delay (think() then idles the trainee during the delay of each round).
    // Call after building, wherever a robot runs scored episodes or replays one; without it
    // (test drives) the episode is one round and the trainee always drives.
    void setEpisode(const FitnessConfig& cfg, double duration);
    // Accumulate one step of fitness stats and refresh fitness().
    // terrain may be null (flat legacy ground assumed).
    void updateScore(const FitnessConfig& cfg, const TerrainDesign* terrain = nullptr);
    // duration > 0: pad an early-ended episode to full length first.
    void finalizeScore(const FitnessConfig& cfg, double duration = 0.0);

    double fitness() const { return _network ? _network->fitness() : 0.0; }
    void setFitness(double f) {
        if (_network) _network->setFitness(f);
    }
    // Chest dropped below the fitness fall height at some point this episode.
    bool fallen() const { return _fallen; }
    // Fitness is frozen ("dead"): fallen with "stop scoring on fall" on, or idle death.
    bool scoringStopped() const { return _scoringStopped; }

    INetwork& network() { return *_network; }
    const INetwork& network() const { return *_network; }
    void setNetwork(std::unique_ptr<INetwork> net) { _network = std::move(net); }
    bool hasNetwork() const { return (bool)_network; }

    Vec2 getPosition() const;

    int inputCount = 0;
    int outputCount = 0;

    // Body accessors for rendering (public)
    const std::vector<uint32_t>& bodyIdList() const { return bodyIds; }
    const std::vector<uint32_t>& thrusterIndexList() const { return thrusterIndices; }
    const std::vector<uint32_t>& jointIndexList() const { return jointIndices; }
    const std::vector<Body*>& sensorList() const { return _sensors; }

    // Runtime state for drawing.
    struct ScanVis {
        Vec2 from, to;
        bool hit = false;
    };
    const std::vector<ScanVis>& scanVis() const { return _scanVis; }
    bool energyEnabled() const { return _brain.energyEnabled; }
    double energyFraction() const { return _brain.energyCapacity > 0 ? _energy / _brain.energyCapacity : 0.0; }
    // Joint indices (into the world) of sticky-grip welds that are currently holding.
    std::vector<const Body*> grippingBodies() const;
    int jointsBroken() const { return _jointsBroken; }

    // Ray sensor results from the last getInputs() call, for drawing.
    struct RayVis {
        Vec2 from, to;
        bool hit = false;
        double proximity = 0.0;
    };
    const std::vector<RayVis>& rayVis() const { return _rayVis; }
    Joint* jointByIndex(uint32_t idx) const;
    Thruster* thrusterByIndex(uint32_t idx) const;
    uint32_t chestId() const { return chestBodyId; }
    PhysicsWorld* worldPtr() const { return world; }
    Body* bodyById(uint32_t id) const;

private:
    std::unique_ptr<INetwork> _network;  // the trainee (or the only network)
    RobotBrain _controller;
    double _currentFitness = 0.0;
    FitnessStats _stats;
    bool _fallen = false;
    bool _scoringStopped = false;

    PhysicsWorld* world = nullptr;
    uint32_t chestBodyId = 0;
    std::vector<uint32_t> bodyIds;
    std::vector<uint32_t> jointIndices;  // parallel to _jointCfg (valid design joints)
    std::vector<uint32_t> thrusterIndices;  // parallel to _thrusterCfg

    // Cached pointers into world->bodies (unique_ptr-owned, so addresses are
    // stable until the world is cleared, at which point the robot is rebuilt).
    // _bodies is parallel to bodyIds.
    std::vector<Body*> _bodies;
    std::vector<Body*> _sensors;
    Body* _chest = nullptr;

    // Network input/output channels (see input_layout.h), built from the design.
    std::vector<InputChannel> _layout;
    std::vector<OutputChannel> _outLayout;

    std::vector<DesignJoint> _jointCfg;
    struct ThrusterRt {
        DesignThruster cfg;
        double cooldown = 0.0;
        double flash = 0.0;
    };
    std::vector<ThrusterRt> _thrusterRt;
    struct SensorRt {
        DesignSensor cfg;
        Body* host = nullptr;
        int weldIndex = -1;  // world joint index of the sticky-grip weld (-1 = none)
        mutable Vec2 prevVel;  // for acceleration (updated in getInputs)
        mutable bool hasPrev = false;
    };
    std::vector<SensorRt> _sensorRt;  // parallel to _sensors
    struct ScannerRt {
        Body* host = nullptr;
        DesignScanner cfg;
        int visBase = 0;
    };
    std::vector<ScannerRt> _scanners;
    mutable std::vector<ScanVis> _scanVis;
    // Ray hit types, cached per ray from the proximity cast (index = visBase + ray).
    mutable std::vector<uint8_t> _rayHitObstacle, _rayHitFinish;

    BrainConfig _brain;
    std::vector<double> _memory;
    double _time = 0.0, _phase = 0.0, _clockRate = 1.0;
    double _energy = 0.0, _energyUsedStep = 0.0;
    double _finishX = NAN;
    double _finishDir = 1.0;  // +1: finish right of spawn, -1: left
    double _totalMass = 1.0;
    int _jointsBroken = 0;

    // Episode layout (setEpisode) and where the robot is in it.
    int _step = 0;  // control steps taken (advanced by applyOutputs)
    int _episodeSteps = 0;
    int _rounds = 1, _roundSteps = 0;  // _roundSteps: 0 = one round
    int _handsOffSteps = 0;  // steps at the start of each round the trainee does not drive
    int _round = 0;  // round being scored
    double _roundSum = 0.0;  // fitness of the finished rounds
    bool handsOff() const;

    struct RaySensorRt {
        Body* host = nullptr;
        DesignRaySensor cfg;
        int visBase = 0;  // first index into _rayVis
    };
    std::vector<RaySensorRt> _raySensors;
    mutable std::vector<RayVis> _rayVis;

    // sensorInputs() helpers: the value of one channel (robot.cpp, "Inputs").
    const Joint* jointAt(int i) const;  // i-th joint of the design (null if missing)
    const SensorRt* sensorAt(int i) const;  // i-th contact sensor (null if missing)
    double groundProbe(Vec2 from) const;
    double jointMotionInput(const InputChannel& ch) const;
    double thrusterInput(const InputChannel& ch) const;
    double rayProximityInput(const InputChannel& ch) const;
    double contactForceInput(const InputChannel& ch, double dt) const;
    double contactSlopeInput(const InputChannel& ch) const;
    double accelInput(const InputChannel& ch, double chestAngle, double dt) const;
    double scannerInput(const InputChannel& ch) const;
    double compassInput(const InputChannel& ch, Vec2 chestPos, double chestAngle) const;

    // applyOutputs() helpers (robot.cpp, "Outputs"): index = the channel's item index.
    void driveJoint(int index, double o, bool outOfEnergy);
    void driveThruster(int index, double o, bool outOfEnergy);
    void driveGrip(int index, double o);
    void breakOverloadedJoints();
    void spendEnergy(double dt);  // motors + thrust + impulses of this step against the battery

    void clearParts();
    void addPart(Body* b);
};

}  // namespace mech
