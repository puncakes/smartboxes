#include "robot/robot.h"
#include "editor/robot_design.h"
#include "physics.h"
#include "mech_math.h"
#include "evolution/neat/neat_network_adapter.h"
#include <cmath>
#include <unordered_map>

namespace mech {

// ---------------------------------------------------------------------------
// Lookup helpers
// ---------------------------------------------------------------------------

Body* Robot::bodyById(uint32_t id) const {
    if (!world) return nullptr;
    for (auto& b : world->bodies)
        if (b->id == id) return b.get();
    return nullptr;
}
Joint* Robot::jointByIndex(uint32_t idx) const {
    if (!world || idx >= world->joints.size()) return nullptr;
    return &world->joints[idx];
}
Thruster* Robot::thrusterByIndex(uint32_t idx) const {
    if (!world || idx >= world->thrusters.size()) return nullptr;
    return &world->thrusters[idx];
}

Body* Robot::sensorBodyByIndex(uint32_t idx) const {
    if (!world || idx >= world->bodies.size()) return nullptr;
    auto* b = world->bodies[idx].get();
    return b->isSensor ? b : nullptr;
}

Robot::Robot(int inputCount_, int outputCount_)
    : _network(std::make_unique<NeatNetworkAdapter>(inputCount_, outputCount_)) {
    inputCount = inputCount_;
    outputCount = outputCount_;
}

// ---------------------------------------------------------------------------
// Construction helpers
// ---------------------------------------------------------------------------

namespace {
Body* addBoxBody(PhysicsWorld& w, Vec2 pos, double bw, double bh,
                 double mass, double friction, double restitution, int ownerId) {
    auto body = std::make_unique<Body>(mass);
    body->shape = Body::Box;
    body->width = bw; body->height = bh;
    body->setMass(mass);
    body->position = pos;
    body->friction = friction;
    body->restitution = restitution;
    body->ownerId = ownerId;
    return w.addBody(std::move(body));
}

void addHinge(PhysicsWorld& w, Body* a, Body* b, Vec2 anchor,
              std::vector<uint32_t>& outIndices) {
    Joint j;
    j.a = a; j.b = b;
    j.anchor = anchor;
    j.localAnchorA = anchor - a->position;
    j.localAnchorB = anchor - b->position;
    j.hasLocalAnchors = true;
    j.motorEnabled = true;
    j.maxForce = 60.0;
    j.maxMotorSpeed = 8.0;
    w.addJoint(j);
    outIndices.push_back(static_cast<uint32_t>(w.joints.size() - 1));
}

void addChestThruster(PhysicsWorld& w, Body* chest, Vec2 localOffset,
                      std::vector<uint32_t>& outIndices) {
    Thruster t;
    t.body = chest;
    t.localOffset = localOffset;
    t.localDirection = Vec2(0, -1);
    w.addThruster(t);
    outIndices.push_back(static_cast<uint32_t>(w.thrusters.size() - 1));
}
} // namespace

void Robot::buildDefault(PhysicsWorld& world_, double startX, double startY, int ownerId) {
    world = &world_;
    bodyIds.clear(); hingeJointIndices.clear(); thrusterIndices.clear();

    Body* chest = addBoxBody(world_, Vec2(startX, startY), 0.6, 0.4, 1.0, 0.6, 0.1, ownerId);
    chestBodyId = chest->id;
    bodyIds.push_back(chest->id);

    Body* lLeg = addBoxBody(world_, Vec2(startX - 0.25, startY - 0.4), 0.15, 0.5, 0.5, 0.8, 0.1, ownerId);
    bodyIds.push_back(lLeg->id);

    Body* rLeg = addBoxBody(world_, Vec2(startX + 0.25, startY - 0.4), 0.15, 0.5, 0.5, 0.8, 0.1, ownerId);
    bodyIds.push_back(rLeg->id);

    addHinge(world_, chest, lLeg, Vec2(startX - 0.25, startY - 0.15), hingeJointIndices);
    addHinge(world_, chest, rLeg, Vec2(startX + 0.25, startY - 0.15), hingeJointIndices);

    addChestThruster(world_, chest, Vec2(-0.3, 0.0), thrusterIndices);
    addChestThruster(world_, chest, Vec2(0.3, 0.0), thrusterIndices);
    _stats = FitnessStats{};
}

void Robot::buildFromDesign(PhysicsWorld& world_, const RobotDesign& design,
                            double startX, double startY, int ownerId) {
    buildFromDesignOffset(world_, design, Vec2(startX, startY), ownerId);
}

void Robot::buildFromDesignOffset(PhysicsWorld& world_, const RobotDesign& design,
                                  Vec2 offset, int ownerId) {
    world = &world_;
    bodyIds.clear(); hingeJointIndices.clear(); thrusterIndices.clear(); sensorIndices.clear();

    std::unordered_map<int, Body*> idMap;
    idMap.reserve(design.parts.size() * 2);

    for (auto& dp : design.parts) {
        auto body = std::make_unique<Body>(dp.mass);
        body->shape = (dp.shape == DesignPart::Box) ? Body::Box : Body::Circle;
        body->width = dp.width; body->height = dp.height;
        body->radius = dp.radius;
        body->setMass(dp.mass);
        body->position = dp.pos + offset;
        body->angle = dp.angle;
        body->friction = dp.friction;
        body->restitution = dp.restitution;
        body->ownerId = ownerId;
        Body* raw = world->addBody(std::move(body));
        idMap[dp.id] = raw;
        bodyIds.push_back(raw->id);
    }
    if (!design.parts.empty() && !bodyIds.empty())
        chestBodyId = bodyIds[0];

    for (auto& dj : design.joints) {
        auto itA = idMap.find(dj.bodyA), itB = idMap.find(dj.bodyB);
        if (itA == idMap.end() || itB == idMap.end()) continue;
        Joint j;
        j.a = itA->second; j.b = itB->second;
        j.anchor = dj.anchor + offset;
        j.localAnchorA = dj.localAnchorA; j.localAnchorB = dj.localAnchorB;
        j.hasLocalAnchors = dj.hasLocalAnchors;
        j.maxForce = dj.maxForce; j.maxMotorSpeed = dj.maxMotorSpeed;
        j.motorEnabled = dj.motorEnabled;
        world->addJoint(j);
        hingeJointIndices.push_back(static_cast<uint32_t>(world->joints.size() - 1));
    }
    for (auto& dt : design.thrusters) {
        auto it = idMap.find(dt.body);
        if (it == idMap.end()) continue;
        Thruster t{it->second, dt.localOffset, dt.localDirection, 0.0, dt.maxForce};
        world->addThruster(t);
        thrusterIndices.push_back(static_cast<uint32_t>(world->thrusters.size() - 1));
    }
    for (auto& ds : design.sensors) {
        auto it = idMap.find(ds.body);
        if (it == idMap.end()) continue;
        auto body = std::make_unique<Body>(ds.radius);
        body->shape = Body::Circle;
        body->radius = ds.radius;
        body->width = ds.radius * 2.0;
        body->height = ds.radius * 2.0;
        body->setMass(ds.radius);
        body->position = it->second->getWorldPoint(ds.localOffset);
        body->angle = it->second->angle;
        body->friction = 0.0;
        body->restitution = 0.0;
        body->ownerId = ownerId;
        body->isSensor = true;
        Body* raw = world->addBody(std::move(body));
        Joint j;
        j.type = Joint::Hinge;
        j.a = it->second;
        j.b = raw;
        j.anchor = it->second->getWorldPoint(ds.localOffset);
        j.localAnchorA = ds.localOffset;
        j.localAnchorB = Vec2(0,0);
        j.hasLocalAnchors = true;
        j.maxForce = 60.0;
        j.maxMotorSpeed = 0.0;
        j.motorEnabled = false;
        world->addJoint(j);
        sensorIndices.push_back(raw->id);
    }
    _stats = FitnessStats{};
    _currentFitness = 0;
    setFitness(0);
}

// ---------------------------------------------------------------------------
// Sensing & actuation
// ---------------------------------------------------------------------------

Vec2 Robot::getPosition() const {
    if (auto* b = bodyById(chestBodyId)) return b->position;
    return {};
}

std::vector<double> Robot::getInputs() const {
    std::vector<double> inputs;
    inputs.reserve(inputCount);

    for (auto idx : hingeJointIndices) {
        auto* h = jointByIndex(idx);
        inputs.push_back((h && h->a && h->b) ? h->b->angle - h->a->angle : 0.0);
    }
    for (auto idx : hingeJointIndices)
        inputs.push_back(jointByIndex(idx) ? jointByIndex(idx)->motorSpeed : 0.0);

    for (auto id : bodyIds) {
        auto* b = bodyById(id);
        inputs.push_back(b ? b->position.x : 0.0);
        inputs.push_back(b ? b->position.y : 0.0);
    }
    for (auto id : bodyIds)
        inputs.push_back(bodyById(id) ? bodyById(id)->angle : 0.0);
    for (auto id : bodyIds) {
        auto* b = bodyById(id);
        inputs.push_back(b ? b->velocity.x : 0.0);
        inputs.push_back(b ? b->velocity.y : 0.0);
    }
    for (auto id : bodyIds)
        inputs.push_back(bodyById(id) ? bodyById(id)->angularVelocity : 0.0);
    for (auto idx : thrusterIndices)
        inputs.push_back(thrusterByIndex(idx) ? thrusterByIndex(idx)->force : 0.0);

    if (auto* b = bodyById(chestBodyId)) {
        inputs.push_back(b->position.x);
        inputs.push_back(b->position.y);
    } else {
        inputs.push_back(0.0);
        inputs.push_back(0.0);
    }
    // Contact sensor inputs: 1.0 if touching, 0.0 otherwise (one per sensor).
    for (auto idx : sensorIndices) {
        auto* s = sensorBodyByIndex(idx);
        inputs.push_back(s && s->touching ? 1.0 : 0.0);
    }

    if ((int)inputs.size() < inputCount) inputs.resize(inputCount, 0.0);
    else if ((int)inputs.size() > inputCount) inputs.resize(inputCount);
    return inputs;
}

static constexpr double kMotorGain = 1.0;
static constexpr double kThrusterGain = 1.0;

void Robot::applyOutputs(const std::vector<double>& outputs) {
    int idx = 0;
    for (auto hi : hingeJointIndices) {
        if (auto* h = jointByIndex(hi); h && idx < (int)outputs.size())
            h->motorSpeed = outputs[idx] * h->maxMotorSpeed * kMotorGain;
        ++idx;
    }
    for (auto ti : thrusterIndices) {
        if (auto* t = thrusterByIndex(ti); t && idx < (int)outputs.size()) {
            // Map tanh output [-1,1] -> thrust [0,max] so the full network range is usable.
            // Previously negative outputs were clamped to 0, wasting half the output space and
            // making ES (centered ~0) appear thruster-less vs NEAT (saturated ~1).
            double f = (outputs[idx] * 0.5 + 0.5) * t->maxForce;
            f = std::clamp(f, 0.0, t->maxForce);
            t->force = f * kThrusterGain;
        }
        ++idx;
    }
}

// ---------------------------------------------------------------------------
// Scoring
// ---------------------------------------------------------------------------

void Robot::updateScore(const FitnessConfig& cfg) {
    auto* chest = bodyById(chestBodyId);
    if (!chest) return;
    FitnessSample in;
    in.chestPos = chest->position;
    in.chestVel = chest->velocity;
    in.chestAngle = chest->angle;
    in.chestAngVel = chest->angularVelocity;
    in.dt = world ? world->timeStep : 1.0 / 60.0;

    int nJ = 0;
    for (auto idx : hingeJointIndices) {
        if (auto* h = jointByIndex(idx); h && h->maxMotorSpeed > 1e-9) {
            in.jointEffort += std::min(std::fabs(h->motorSpeed) / h->maxMotorSpeed, 1.0);
            ++nJ;
        }
    }
    if (nJ) in.jointEffort /= nJ;

    int nT = 0;
    for (auto idx : thrusterIndices) {
        if (auto* t = thrusterByIndex(idx); t && t->maxForce > 1e-9) {
            in.thrustUsage += std::clamp(t->force / t->maxForce, 0.0, 1.0);
            ++nT;
        }
    }
    if (nT) in.thrustUsage /= nT;

    for (auto id : sensorIndices) {
        if (auto* b = bodyById(id); b && b->touching) { in.anyContact = true; break; }
    }

    cfg.accumulate(_stats, in);
    setFitness(cfg.evaluate(_stats));
}

void Robot::finalizeScore(const FitnessConfig& cfg) { setFitness(cfg.evaluate(_stats)); }

} // namespace mech
