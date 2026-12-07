#include "robot/robot.h"
#include "robot/input_layout.h"
#include "terrain/terrain.h"
#include "editor/robot_design.h"
#include "physics.h"
#include "mech_math.h"
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace mech {

// ---------------------------------------------------------------------------
// Lookup helpers
// ---------------------------------------------------------------------------

Body* Robot::bodyById(uint32_t id) const {
    if (_chest && _chest->id == id) return _chest;
    for (size_t i = 0; i < bodyIds.size(); ++i)
        if (bodyIds[i] == id) return _bodies[i];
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

void Robot::clearParts() {
    bodyIds.clear(); hingeJointIndices.clear(); thrusterIndices.clear();
    _bodies.clear(); _sensors.clear(); _chest = nullptr;
    _raySensors.clear(); _rayVis.clear();
}

void Robot::addPart(Body* b) {
    bodyIds.push_back(b->id);
    _bodies.push_back(b);
}

// No network by default: callers supply one via setNetwork(). (Creating a
// placeholder genome here drew from the global RNG and grew NEAT's innovation
// history for every robot, only to be replaced immediately.)
Robot::Robot(int inputCount_, int outputCount_) {
    inputCount = inputCount_;
    outputCount = outputCount_;
}

void Robot::buildFromDesign(PhysicsWorld& world_, const RobotDesign& design,
                            double startX, double startY, int ownerId) {
    buildFromDesignOffset(world_, design, Vec2(startX, startY), ownerId);
}

void Robot::buildFromDesignOffset(PhysicsWorld& world_, const RobotDesign& design,
                                  Vec2 offset, int ownerId, int collisionSlot) {
    const int slot = (design.selfCollision && collisionSlot >= 0 && collisionSlot < kMaxCollisionSlots) ? collisionSlot : -1;
    world = &world_;
    clearParts();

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
        body->collisionSlot = slot;
        Body* raw = world->addBody(std::move(body));
        idMap[dp.id] = raw;
        addPart(raw);
    }
    if (!design.parts.empty() && !bodyIds.empty()) {
        chestBodyId = bodyIds[0];
        _chest = _bodies[0];
    }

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
        j.enableLimit = dj.limitEnabled;
        j.lowerAngle = dj.lowerAngle;
        j.upperAngle = dj.upperAngle;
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
        _sensors.push_back(raw);
    }
    int visCount = 0;
    for (auto& rs : design.raySensors) {
        auto it = idMap.find(rs.body);
        if (it == idMap.end()) continue;
        _raySensors.push_back(RaySensorRt{it->second, rs, visCount});
        visCount += rs.count;
    }
    _rayVis.assign(visCount, RayVis{});
    _layout = buildInputLayout(design);
    _stats = FitnessStats{};
    _currentFitness = 0;
    setFitness(0);
}

// ---------------------------------------------------------------------------
// Sensing & actuation
// ---------------------------------------------------------------------------

Vec2 Robot::getPosition() const {
    if (_chest) return _chest->position;
    return {};
}

static double wrapAngle(double a) {
    a = std::fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0) a += 2.0 * M_PI;
    return a - M_PI;
}

std::vector<double> Robot::getInputs() const {
    using K = InputChannel::Kind;
    std::vector<double> inputs;
    inputs.reserve(std::max<size_t>(inputCount, _layout.size()));

    const Body* chest = _chest;
    const double chestAngle = chest ? chest->angle : 0.0;
    const Vec2 chestPos = chest ? chest->position : Vec2();
    auto bodyAt = [&](int i) -> const Body* {
        return (i >= 0 && i < (int)_bodies.size()) ? _bodies[i] : nullptr;
    };

    for (const auto& ch : _layout) {
        double v = 0.0;
        switch (ch.kind) {
        case K::JointAngle:
        case K::JointSpeed: {
            const Joint* h = ch.index < (int)hingeJointIndices.size() ? jointByIndex(hingeJointIndices[ch.index]) : nullptr;
            if (h && h->a && h->b) {
                if (ch.kind == K::JointAngle) v = wrapAngle(h->b->angle - h->a->angle) / M_PI;
                else v = h->maxMotorSpeed > 1e-9 ? h->motorSpeed / h->maxMotorSpeed : 0.0;
            }
            break;
        }
        case K::BodyRelPosX:
        case K::BodyRelPosY:
            if (const Body* b = bodyAt(ch.index); b && chest) {
                Vec2 rel = (b->position - chestPos).unrotated(chestAngle);
                v = (ch.kind == K::BodyRelPosX) ? rel.x : rel.y;
            }
            break;
        case K::BodyRelAngle:
            if (const Body* b = bodyAt(ch.index); b && chest) v = wrapAngle(b->angle - chestAngle) / M_PI;
            break;
        case K::ChestSin: v = chest ? std::sin(chestAngle) : 0.0; break;
        case K::ChestCos: v = chest ? std::cos(chestAngle) : 1.0; break;
        case K::BodyVelX:
        case K::BodyVelY:
            if (const Body* b = bodyAt(ch.index)) {
                Vec2 vel = b->velocity.unrotated(chestAngle) * kInputVelScale;
                v = (ch.kind == K::BodyVelX) ? vel.x : vel.y;
            }
            break;
        case K::BodyAngVel:
            if (const Body* b = bodyAt(ch.index)) v = b->angularVelocity * kInputAngVelScale;
            break;
        case K::ThrusterForce:
            if (ch.index < (int)thrusterIndices.size())
                if (const Thruster* t = thrusterByIndex(thrusterIndices[ch.index]); t && t->maxForce > 1e-9)
                    v = t->force / t->maxForce;
            break;
        case K::Contact:
            if (ch.index < (int)_sensors.size()) v = _sensors[ch.index]->touching ? 1.0 : 0.0;
            break;
        case K::RayProximity:
            if (ch.index < (int)_raySensors.size() && world) {
                const RaySensorRt& rs = _raySensors[ch.index];
                const Vec2 origin = rs.host->getWorldPoint(rs.cfg.localOffset);
                const double a = rs.cfg.rayAngle(ch.sub, rs.host->angle);
                const Vec2 delta = Vec2(std::cos(a), std::sin(a)) * rs.cfg.range;
                const RayHit hit = world->rayCast(origin, delta);
                v = hit.hit ? 1.0 - hit.fraction : 0.0;
                RayVis& vis = _rayVis[rs.visBase + ch.sub];
                vis.from = origin;
                vis.to = hit.hit ? hit.point : origin + delta;
                vis.hit = hit.hit;
                vis.proximity = v;
            }
            break;
        case K::GroundHeight:
            v = 1.0;
            if (chest && world) {
                RayHit hit = world->rayCast(chestPos, Vec2(0.0, -kGroundProbeRange));
                if (hit.hit) v = hit.fraction;
            }
            break;
        }
        inputs.push_back(v);
    }

    if ((int)inputs.size() != inputCount) inputs.resize(inputCount, 0.0);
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

void Robot::updateScore(const FitnessConfig& cfg, const TerrainDesign* terrain) {
    const Body* chest = _chest;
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

    for (const Body* s : _sensors) {
        if (s->touching) { in.anyContact = true; break; }
    }
    in.chestContact = chest->groundContacts > 0;
    if (terrain) {
        const double g = terrain->heightAt(chest->position.x);
        in.hasGround = g > terrain->killY;
        in.groundOffset = in.hasGround ? g - kLegacyGroundTop : 0.0;
        in.belowKill = chest->position.y < terrain->killY;
        in.startX = terrain->spawnX;
        in.finishX = terrain->finishX;
    }

    cfg.accumulate(_stats, in);
    setFitness(cfg.evaluate(_stats));
    _fallen = _stats.fallen;
    _scoringStopped = cfg.stopScoringOnFall && _stats.fallen;
}

void Robot::finalizeScore(const FitnessConfig& cfg, double duration) {
    if (duration > 0.0) {
        const double dt = world ? world->timeStep : 1.0 / 60.0;
        cfg.padToSteps(_stats, FitnessConfig::episodeSteps(duration, dt), dt);
    }
    setFitness(cfg.evaluate(_stats));
}

} // namespace mech
