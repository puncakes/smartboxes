#pragma once

#include "physics.h"
#include "evolution/i_network.h"
#include "evolution/neat/neat_genome.h"
#include "evolution/fitness_config.h"
#include "robot/input_layout.h"
#include "editor/robot_design.h"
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
    void buildFromDesign(PhysicsWorld& world, const class RobotDesign& design, double startX = 0.0, double startY = 0.0, int ownerId = -1);
    // collisionSlot: distinct per robot within a world; used when the design
    // enables self-collision (see Body::collisionSlot).
    void buildFromDesignOffset(PhysicsWorld& world, const class RobotDesign& design, Vec2 offset, int ownerId = -1,
                               int collisionSlot = 0);

    // Fills inputs in buildInputLayout() order (padded/truncated to inputCount).
    std::vector<double> getInputs() const;
    const std::vector<InputChannel>& inputLayout() const { return _layout; }
    void applyOutputs(const std::vector<double>& outputs);

    // Accumulate one step of fitness stats and refresh fitness().
    // terrain may be null (flat legacy ground assumed).
    void updateScore(const FitnessConfig& cfg, const TerrainDesign* terrain = nullptr);
    // duration > 0: pad an early-ended episode to full length first.
    void finalizeScore(const FitnessConfig& cfg, double duration = 0.0);

    double fitness() const { return _network ? _network->fitness() : 0.0; }
    void setFitness(double f) { if (_network) _network->setFitness(f); }
    // Chest dropped below the fitness fall height at some point this episode.
    bool fallen() const { return _fallen; }
    // Fallen with "stop scoring on fall" on: fitness is frozen ("dead").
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
    const std::vector<uint32_t>& jointIndexList() const { return hingeJointIndices; }
    const std::vector<Body*>& sensorList() const { return _sensors; }

    // Ray sensor results from the last getInputs() call, for drawing.
    struct RayVis { Vec2 from, to; bool hit = false; double proximity = 0.0; };
    const std::vector<RayVis>& rayVis() const { return _rayVis; }
    Joint* jointByIndex(uint32_t idx) const;
    Thruster* thrusterByIndex(uint32_t idx) const;
    uint32_t chestId() const { return chestBodyId; }
    PhysicsWorld* worldPtr() const { return world; }
    Body* bodyById(uint32_t id) const;

private:
    std::unique_ptr<INetwork> _network;
    double _currentFitness = 0.0;
    FitnessStats _stats;
    bool _fallen = false;
    bool _scoringStopped = false;

    PhysicsWorld* world = nullptr;
    uint32_t chestBodyId = 0;
    std::vector<uint32_t> bodyIds;
    std::vector<uint32_t> hingeJointIndices;
    std::vector<uint32_t> thrusterIndices;

    // Cached pointers into world->bodies (unique_ptr-owned, so addresses are
    // stable until the world is cleared, at which point the robot is rebuilt).
    // _bodies is parallel to bodyIds.
    std::vector<Body*> _bodies;
    std::vector<Body*> _sensors;
    Body* _chest = nullptr;

    // Network input channels (see input_layout.h), built from the design.
    std::vector<InputChannel> _layout;

    struct RaySensorRt {
        Body* host = nullptr;
        DesignRaySensor cfg;
        int visBase = 0; // first index into _rayVis
    };
    std::vector<RaySensorRt> _raySensors;
    mutable std::vector<RayVis> _rayVis;

    void clearParts();
    void addPart(Body* b);
};

} // namespace mech
