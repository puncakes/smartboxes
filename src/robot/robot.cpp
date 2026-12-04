#include "robot/robot.h"
#include "editor/robot_design.h"
#include "physics.h"
#include "mech_math.h"
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace mech {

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

Robot::Robot(int inputCount_, int outputCount_)
    : _network(inputCount_, outputCount_) {
    inputCount = inputCount_;
    outputCount = outputCount_;
}

void Robot::buildDefault(PhysicsWorld& world_, double startX, double startY, int ownerId) {
    world = &world_;

    // clear any previous ids (important when rebuilding the same Robot instance)
    bodyIds.clear();
    hingeJointIndices.clear();
    thrusterIndices.clear();

    // Chest body (box)
    auto chest = std::make_unique<Body>(1.0);
    chest->shape = Body::Box;
    chest->width = 0.6;
    chest->height = 0.4;
    chest->setMass(1.0);
    chest->position = Vec2(startX, startY);
    chest->restitution = 0.1;
    chest->friction = 0.6;
    chest->ownerId = ownerId;
    Body* chestPtr = world->addBody(std::move(chest));
    chestBodyId = chestPtr->id;
    bodyIds.push_back(chestPtr->id);

    // Left leg
    auto lLeg = std::make_unique<Body>(0.5);
    lLeg->shape = Body::Box;
    lLeg->width = 0.15;
    lLeg->height = 0.5;
    lLeg->setMass(0.5);
    lLeg->position = Vec2(startX - 0.25, startY - 0.4);
    lLeg->restitution = 0.1;
    lLeg->friction = 0.8;
    lLeg->ownerId = ownerId;
    Body* lLegPtr = world->addBody(std::move(lLeg));
    bodyIds.push_back(lLegPtr->id);

    // Right leg
    auto rLeg = std::make_unique<Body>(0.5);
    rLeg->shape = Body::Box;
    rLeg->width = 0.15;
    rLeg->height = 0.5;
    rLeg->setMass(0.5);
    rLeg->position = Vec2(startX + 0.25, startY - 0.4);
    rLeg->restitution = 0.1;
    rLeg->friction = 0.8;
    rLeg->ownerId = ownerId;
    Body* rLegPtr = world->addBody(std::move(rLeg));
    bodyIds.push_back(rLegPtr->id);

    // Hinge joints chest->legs — store local anchors for correct constraint solving
    Vec2 anchor1 = Vec2(startX - 0.25, startY - 0.15);
    Vec2 anchor2 = Vec2(startX + 0.25, startY - 0.15);
    Joint h1;
    h1.type = Joint::Hinge;
    h1.a = chestPtr;
    h1.b = lLegPtr;
    h1.anchor = anchor1;
    // local anchors = world anchor - body position (angle is 0 at creation)
    h1.localAnchorA = anchor1 - chestPtr->position;
    h1.localAnchorB = anchor1 - lLegPtr->position;
    h1.hasLocalAnchors = true;
    h1.motorEnabled = true;
    h1.maxForce = 60.0;
    h1.maxMotorSpeed = 8.0;
    world->addJoint(h1);
    hingeJointIndices.push_back((uint32_t)(world->joints.size() - 1));

    Joint h2;
    h2.type = Joint::Hinge;
    h2.a = chestPtr;
    h2.b = rLegPtr;
    h2.anchor = anchor2;
    h2.localAnchorA = anchor2 - chestPtr->position;
    h2.localAnchorB = anchor2 - rLegPtr->position;
    h2.hasLocalAnchors = true;
    h2.motorEnabled = true;
    h2.maxForce = 60.0;
    h2.maxMotorSpeed = 8.0;
    world->addJoint(h2);
    hingeJointIndices.push_back((uint32_t)(world->joints.size() - 1));

    // Thrusters on chest sides
    Thruster t1;
    t1.body = bodyById(chestBodyId);
    t1.localOffset = Vec2(-0.3, 0.0);
    t1.localDirection = Vec2(0, 1);
    t1.force = 0;
    world->addThruster(t1);
    thrusterIndices.push_back((uint32_t)(world->thrusters.size() - 1));

    Thruster t2;
    t2.body = bodyById(chestBodyId);
    t2.localOffset = Vec2(0.3, 0.0);
    t2.localDirection = Vec2(0, 1);
    t2.force = 0;
    world->addThruster(t2);
    thrusterIndices.push_back((uint32_t)(world->thrusters.size() - 1));
}

void Robot::buildFromDesign(PhysicsWorld& world_, const RobotDesign& design, double startX, double startY, int ownerId) {
    buildFromDesignOffset(world_, design, Vec2(startX, startY), ownerId);
}
void Robot::buildFromDesignOffset(PhysicsWorld& world_, const RobotDesign& design, Vec2 offset, int ownerId) {
    world = &world_;
    bodyIds.clear();
    hingeJointIndices.clear();
    thrusterIndices.clear();
    // allow the design to define mass etc; we need to map design ids -> bodies
    std::unordered_map<int, Body*> idMap;
    std::unordered_map<int, uint32_t> idToBodyId;
    for (auto& dp : design.parts) {
        auto body = std::make_unique<Body>(dp.mass);
        body->shape = (dp.shape == DesignPart::Box) ? Body::Box : Body::Circle;
        body->width = dp.width;
        body->height = dp.height;
        body->radius = dp.radius;
        body->setMass(dp.mass);
        body->position = dp.pos + offset;
        body->angle = dp.angle;
        body->friction = dp.friction;
        body->restitution = dp.restitution;
        body->ownerId = ownerId;
        Body* raw = world->addBody(std::move(body));
        idMap[dp.id] = raw;
        idToBodyId[dp.id] = raw->id;
        bodyIds.push_back(raw->id);
    }
    if (!design.parts.empty() && !bodyIds.empty()) {
        // chest is first part's body
        chestBodyId = bodyIds[0];
    }
    for (auto& dj : design.joints) {
        auto itA = idMap.find(dj.bodyA);
        auto itB = idMap.find(dj.bodyB);
        if (itA==idMap.end() || itB==idMap.end()) continue;
        Joint j;
        j.type = Joint::Hinge;
        j.a = itA->second;
        j.b = itB->second;
        // anchor needs to be offset as well (design stores world anchor at creation, which already includes original pos)
        // So we offset by given offset
        j.anchor = dj.anchor + offset;
        j.localAnchorA = dj.localAnchorA;
        j.localAnchorB = dj.localAnchorB;
        j.hasLocalAnchors = dj.hasLocalAnchors;
        j.maxForce = dj.maxForce;
        j.maxMotorSpeed = dj.maxMotorSpeed;
        j.motorEnabled = dj.motorEnabled;
        j.motorSpeed = 0;
        world->addJoint(j);
        hingeJointIndices.push_back((uint32_t)(world->joints.size()-1));
    }
    for (auto& dt : design.thrusters) {
        auto it = idMap.find(dt.body);
        if (it==idMap.end()) continue;
        Thruster t;
        t.body = it->second;
        t.localOffset = dt.localOffset;
        t.localDirection = dt.localDirection;
        t.force = 0;
        world->addThruster(t);
        thrusterIndices.push_back((uint32_t)(world->thrusters.size()-1));
    }
    // reset fitness tracking
    _recordHeightSet = false;
    _recordHeight = 0;
    _curentFitness = 0;
    setFitness(0);
}

Vec2 Robot::getPosition() const {
    if (auto* b = bodyById(chestBodyId)) return b->position;
    return Vec2(0, 0);
}

std::vector<double> Robot::getInputs() const {
    std::vector<double> inputs;

    // joint angles (2 hinges)
    for (auto idx : hingeJointIndices) {
        auto* h = jointByIndex(idx);
        double angle = 0.0;
        if (h && h->a && h->b)
            angle = h->b->angle - h->a->angle;
        inputs.push_back(angle);
    }

    // hinge motor speeds
    for (auto idx : hingeJointIndices) {
        auto* h = jointByIndex(idx);
        inputs.push_back(h ? h->motorSpeed : 0.0);
    }

    // body positions (x,y each)
    for (auto id : bodyIds) {
        auto* b = bodyById(id);
        inputs.push_back(b ? b->position.x : 0.0);
        inputs.push_back(b ? b->position.y : 0.0);
    }

    // body rotations
    for (auto id : bodyIds) {
        auto* b = bodyById(id);
        inputs.push_back(b ? b->angle : 0.0);
    }

    // velocities
    for (auto id : bodyIds) {
        auto* b = bodyById(id);
        inputs.push_back(b ? b->velocity.x : 0.0);
        inputs.push_back(b ? b->velocity.y : 0.0);
    }

    // angular velocities
    for (auto id : bodyIds) {
        auto* b = bodyById(id);
        inputs.push_back(b ? b->angularVelocity : 0.0);
    }

    // thruster forces
    for (auto idx : thrusterIndices) {
        auto* t = thrusterByIndex(idx);
        inputs.push_back(t ? t->force : 0.0);
    }

    // center of mass (chest)
    if (auto* b = bodyById(chestBodyId)) {
        inputs.push_back(b->position.x);
        inputs.push_back(b->position.y);
    } else {
        inputs.push_back(0.0);
        inputs.push_back(0.0);
    }

    // triggers (none -> zero)
    inputs.push_back(0.0);

    // collider contacts (zeros)
    inputs.push_back(0.0);
    inputs.push_back(0.0);
    inputs.push_back(0.0);
    inputs.push_back(0.0);
    inputs.push_back(0.0);
    inputs.push_back(0.0);

    while ((int)inputs.size() < inputCount) inputs.push_back(0.0);
    if ((int)inputs.size() > inputCount) inputs.resize(inputCount);
    return inputs;
}

// Tuned gains: comfortable 2–3 rev/s walking pace with smooth thrust.
// Previous values (±250 rad/s, ±55 N) were explosively jerky; 0.001 was frozen.
// Chosen: ±3 rad/s hinges, ±8 N thrusters, plus low-pass to kill frame-to-frame jitter.
static constexpr double kMotorGain = 3.0;
static constexpr double kThrusterGain = 8.0;
static constexpr double kOutputSmoothing = 1.0; // 1 = raw, 0 = frozen

void Robot::applyOutputs(const std::vector<double>& outputs) {
    int idx = 0;
    for (auto hingeIdx : hingeJointIndices) {
        auto* h = jointByIndex(hingeIdx);
        if (h && idx < (int)outputs.size()) {
            double raw = outputs[idx] * kMotorGain;
            h->motorSpeed = h->motorSpeed * (1.0 - kOutputSmoothing) + raw * kOutputSmoothing;
        }
        idx++;
    }
    for (auto thrusterIdx : thrusterIndices) {
        auto* t = thrusterByIndex(thrusterIdx);
        if (t && idx < (int)outputs.size()) {
            double raw = outputs[idx] * kThrusterGain;
            t->force = t->force * (1.0 - kOutputSmoothing) + raw * kOutputSmoothing;
        }
        idx++;
    }
}

void Robot::updateScore() {
    Vec2 pos = getPosition();
    if (!_recordHeightSet) {
        _recordHeight = pos.y;
        _recordHeightSet = true;
        setFitness(_recordHeight * 10.0);
    } else if (pos.y > _recordHeight) {
        _recordHeight = pos.y;
        setFitness(_recordHeight * 10.0);
    }
}

void Robot::finalizeScore() {
    setFitness(_recordHeight * 10.0);
}

} // namespace mech
