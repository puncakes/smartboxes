#include "robot/robot.h"
#include "robot/input_layout.h"
#include "terrain/terrain.h"
#include "robot/robot_design.h"
#include "physics/physics.h"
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
    bodyIds.clear();
    jointIndices.clear();
    thrusterIndices.clear();
    _bodies.clear();
    _sensors.clear();
    _chest = nullptr;
    _raySensors.clear();
    _rayVis.clear();
    _rayHitObstacle.clear();
    _rayHitFinish.clear();
    _jointCfg.clear();
    _thrusterRt.clear();
    _sensorRt.clear();
    _scanners.clear();
    _scanVis.clear();
    _memory.clear();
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

void Robot::buildFromDesign(PhysicsWorld& world_, const RobotDesign& design, double startX, double startY,
                            int ownerId) {
    buildFromDesignOffset(world_, design, Vec2(startX, startY), ownerId);
}

static Body::ShapeType bodyShape(DesignPart::Shape s) {
    switch (s) {
        case DesignPart::Box: return Body::Box;
        case DesignPart::Circle: return Body::Circle;
        case DesignPart::Capsule: return Body::Capsule;
        case DesignPart::Polygon: return Body::Polygon;
    }
    return Body::Box;
}

static Joint::Type physicsJointType(DesignJoint::Type t) {
    switch (t) {
        case DesignJoint::Type::Piston: return Joint::Piston;
        case DesignJoint::Type::Wheel: return Joint::Wheel;
        default: return Joint::Hinge;
    }
}

void Robot::buildFromDesignOffset(PhysicsWorld& world_, const RobotDesign& design, Vec2 offset, int ownerId,
                                  int collisionSlot, double finishX) {
    const int slot =
        (design.selfCollision && collisionSlot >= 0 && collisionSlot < kMaxCollisionSlots) ? collisionSlot : -1;
    world = &world_;
    clearParts();

    std::unordered_map<int, Body*> idMap;
    idMap.reserve(design.parts.size() * 2);

    _totalMass = 0.0;
    for (auto& dp : design.parts) {
        auto body = std::make_unique<Body>(dp.mass);
        body->shape = bodyShape(dp.shape);
        body->width = dp.width;
        body->height = dp.height;
        body->radius = dp.radius;
        body->verts = dp.verts;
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
        _totalMass += dp.mass;
    }
    _totalMass = std::max(_totalMass, 1e-3);
    if (!design.parts.empty() && !bodyIds.empty()) {
        chestBodyId = bodyIds[0];
        _chest = _bodies[0];
    }

    for (auto& dj : design.joints) {
        auto itA = idMap.find(dj.bodyA), itB = idMap.find(dj.bodyB);
        if (itA == idMap.end() || itB == idMap.end()) continue;
        Joint j;
        j.type = physicsJointType(dj.type);
        j.a = itA->second;
        j.b = itB->second;
        j.anchor = dj.anchor + offset;
        j.localAnchorA = dj.localAnchorA;
        j.localAnchorB = dj.localAnchorB;
        j.hasLocalAnchors = dj.hasLocalAnchors;
        j.maxForce = dj.maxForce;
        j.maxMotorSpeed = dj.maxMotorSpeed;
        j.motorEnabled = dj.physicalMotor();
        j.enableLimit = dj.limitEnabled;
        j.lowerAngle = dj.lowerAngle;
        j.upperAngle = dj.upperAngle;
        j.axisAngle = dj.axisAngle;
        j.lowerTranslation = dj.lowerTranslation;
        j.upperTranslation = dj.upperTranslation;
        const bool spring = dj.control == DesignJoint::Control::Spring || dj.control == DesignJoint::Control::Passive;
        j.springEnabled = spring && dj.springHz > 0.0;
        j.springHz = (j.type == Joint::Wheel || spring) ? dj.springHz : 0.0;
        j.springDamping = dj.springDamping;
        jointIndices.push_back(static_cast<uint32_t>(world->addJoint(j)));
        _jointCfg.push_back(dj);
    }
    for (auto& dt : design.thrusters) {
        auto it = idMap.find(dt.body);
        if (it == idMap.end()) continue;
        Thruster t{it->second, dt.localOffset, dt.localDirection, 0.0, dt.maxForce};
        t.impulseMode = dt.mode == DesignThruster::Mode::Impulse;
        world->addThruster(t);
        thrusterIndices.push_back(static_cast<uint32_t>(world->thrusters.size() - 1));
        _thrusterRt.push_back(ThrusterRt{dt});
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
        j.localAnchorB = Vec2(0, 0);
        j.hasLocalAnchors = true;
        j.maxForce = 60.0;
        j.maxMotorSpeed = 0.0;
        j.motorEnabled = false;
        world->addJoint(j);
        _sensors.push_back(raw);

        SensorRt rt;
        rt.cfg = ds;
        rt.host = it->second;
        if (ds.grip == DesignSensor::Grip::Sticky) {
            // Reserved weld entry, created on demand by reviveJoint().
            Joint w;
            w.type = Joint::Weld;
            w.a = it->second;
            w.b = nullptr;
            w.hasLocalAnchors = true;
            w.broken = true;
            world->joints.push_back(w);  // no Box2D joint yet
            rt.weldIndex = (int)world->joints.size() - 1;
        }
        _sensorRt.push_back(rt);
    }
    int visCount = 0;
    for (auto& rs : design.raySensors) {
        auto it = idMap.find(rs.body);
        if (it == idMap.end()) continue;
        _raySensors.push_back(RaySensorRt{it->second, rs, visCount});
        visCount += rs.count;
    }
    _rayVis.assign(visCount, RayVis{});
    _rayHitObstacle.assign(visCount, 0);
    _rayHitFinish.assign(visCount, 0);
    int scanCount = 0;
    for (auto& sc : design.scanners) {
        auto it = idMap.find(sc.body);
        if (it == idMap.end()) continue;
        _scanners.push_back(ScannerRt{it->second, sc, scanCount});
        scanCount += sc.count;
    }
    _scanVis.assign(scanCount, ScanVis{});

    _brain = design.brain;
    _memory.assign(std::max(0, _brain.memoryCells), 0.0);
    _time = 0.0;
    _phase = 0.0;
    _step = 0;
    _round = 0;
    _roundSum = 0.0;
    _clockRate = 1.0;
    _energy = _brain.energyCapacity;
    _energyUsedStep = 0.0;
    _finishX = finishX;
    _finishDir = (std::isfinite(finishX) && finishX < offset.x) ? -1.0 : 1.0;  // finish left of spawn: leftward course
    _jointsBroken = 0;

    _layout = buildInputLayout(design);
    _outLayout = buildOutputLayout(design);
    _stats = FitnessStats{};
    _currentFitness = 0;
    setFitness(0);
}

std::vector<const Body*> Robot::grippingBodies() const {
    std::vector<const Body*> out;
    if (!world) return out;
    for (auto& s : _sensorRt)
        if (s.weldIndex >= 0 && s.weldIndex < (int)world->joints.size() && world->joints[s.weldIndex].active())
            out.push_back(s.host);
    return out;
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

// Half of a piston's stroke (normalization for its position input).
static double strokeHalf(const DesignJoint& j) {
    return std::max(1e-3, std::max(std::fabs(j.lowerTranslation), std::fabs(j.upperTranslation)));
}

// ---------------------------------------------------------------------------
// Inputs: one value per channel of the layout, in layout order (see input_layout.h).
// The helpers below compute the channel kinds that need more than a line.
// ---------------------------------------------------------------------------

const Joint* Robot::jointAt(int i) const {
    return i < (int)jointIndices.size() ? jointByIndex(jointIndices[i]) : nullptr;
}

const Robot::SensorRt* Robot::sensorAt(int i) const {
    return (i >= 0 && i < (int)_sensorRt.size()) ? &_sensorRt[i] : nullptr;
}

// Distance to the ground straight below `from`, as a fraction of kGroundProbeRange (1 = none in range).
double Robot::groundProbe(Vec2 from) const {
    if (!world) return 1.0;
    RayHit hit = world->rayCast(from, Vec2(0.0, -kGroundProbeRange));
    return hit.hit ? hit.fraction : 1.0;
}

// JointAngle / JointSpeed: normalised position and speed of a hinge, piston or wheel.
double Robot::jointMotionInput(const InputChannel& ch) const {
    using K = InputChannel::Kind;
    double v = 0.0;
    const Joint* h = jointAt(ch.index);
    if (!h || !h->a || !h->b) return 0.0;
    const DesignJoint& cfg = _jointCfg[ch.index];
    if (h->type == Joint::Piston) {
        if (ch.kind == K::JointAngle)
            v = std::clamp(h->position() / strokeHalf(cfg), -1.0, 1.0);
        else
            v = h->maxMotorSpeed > 1e-9 ? std::clamp(h->speed() / h->maxMotorSpeed, -1.0, 1.0) : 0.0;
    } else if (h->type == Joint::Wheel) {
        if (ch.kind == K::JointAngle)
            v = wrapAngle(h->b->angle - h->a->angle) / M_PI;
        else
            v = h->maxMotorSpeed > 1e-9 ? std::clamp(h->speed() / h->maxMotorSpeed, -1.0, 1.0) : 0.0;
    } else {
        // Legacy hinge inputs (unchanged).
        if (ch.kind == K::JointAngle)
            v = wrapAngle(h->b->angle - h->a->angle) / M_PI;
        else
            v = h->maxMotorSpeed > 1e-9 ? h->motorSpeed / h->maxMotorSpeed : 0.0;
    }
    return v;
}

// ThrusterForce: current force share, or the remaining cooldown of an impulse thruster.
double Robot::thrusterInput(const InputChannel& ch) const {
    double v = 0.0;
    if (ch.index < (int)thrusterIndices.size()) {
        const ThrusterRt& rt = _thrusterRt[ch.index];
        if (rt.cfg.mode == DesignThruster::Mode::Impulse) {
            // Impulse thrusters report their remaining cooldown (0 = ready).
            v = rt.cfg.cooldown > 1e-9 ? std::clamp(rt.cooldown / rt.cfg.cooldown, 0.0, 1.0) : 0.0;
        } else if (const Thruster* t = thrusterByIndex(thrusterIndices[ch.index]); t && t->maxForce > 1e-9) {
            v = t->force / t->maxForce;
        }
    }
    return v;
}

// RayProximity: casts one ray of a ray sensor (1 = touching, 0 = nothing in range) and records
// what it hit for the hit-type channels and the ray overlay.
double Robot::rayProximityInput(const InputChannel& ch) const {
    double v = 0.0;
    if (ch.index < (int)_raySensors.size() && world) {
        const RaySensorRt& rs = _raySensors[ch.index];
        const Vec2 origin = rs.host->getWorldPoint(rs.cfg.localOffset);
        const double a = rs.cfg.rayAngle(ch.sub, rs.host->angle);
        const Vec2 delta = Vec2(std::cos(a), std::sin(a)) * rs.cfg.range;
        const RayHit hit = world->rayCast(origin, delta);
        v = hit.hit ? 1.0 - hit.fraction : 0.0;
        const int vi = rs.visBase + ch.sub;
        RayVis& vis = _rayVis[vi];
        vis.from = origin;
        vis.to = hit.hit ? hit.point : origin + delta;
        vis.hit = hit.hit;
        vis.proximity = v;
        // Hit types reuse this cast (their channels come later in the layout).
        _rayHitObstacle[vi] = hit.hit && hit.obstacle;
        _rayHitFinish[vi] = hit.hit && std::isfinite(_finishX) && _finishDir * (hit.point.x - _finishX) >= 0.0;
    }
    return v;
}

// ContactForce: ground reaction on a contact sensor's part, in robot weights (0..1).
double Robot::contactForceInput(const InputChannel& ch, double dt) const {
    double v = 0.0;
    if (const SensorRt* s = sensorAt(ch.index); s && world) {
        const GroundContact gc = world->groundContact(*s->host);
        const double weight = _totalMass * std::max(1e-3, world->gravity.length());
        v = std::clamp(gc.normalImpulse / std::max(dt, 1e-6) / weight, 0.0, 1.0);
    }
    return v;
}

// ContactSlope: tilt of the ground under a contact sensor (-1..1, positive = uphill ahead).
double Robot::contactSlopeInput(const InputChannel& ch) const {
    double v = 0.0;
    if (const SensorRt* s = sensorAt(ch.index); s && world) {
        const GroundContact gc = world->groundContact(*s->host);
        // Normal tilted towards -x = ground rising to the right (uphill ahead) -> positive.
        if (gc.touching) v = std::clamp(std::atan2(-gc.normal.x, gc.normal.y) / (M_PI / 2), -1.0, 1.0);
    }
    return v;
}

// AccelX / AccelY: acceleration of a contact sensor's part in the chest frame.
double Robot::accelInput(const InputChannel& ch, double chestAngle, double dt) const {
    using K = InputChannel::Kind;
    double v = 0.0;
    if (const SensorRt* s = sensorAt(ch.index)) {
        Vec2 acc(0, 0);
        if (s->hasPrev) acc = (s->host->velocity - s->prevVel) * (1.0 / std::max(dt, 1e-6));
        acc = acc.unrotated(chestAngle) * kInputAccelScale;
        v = std::clamp(ch.kind == K::AccelX ? acc.x : acc.y, -1.0, 1.0);
        // AccelY is the last accel channel of this sensor: remember velocity now.
        if (ch.kind == K::AccelY) {
            s->prevVel = s->host->velocity;
            s->hasPrev = true;
        }
    }
    return v;
}

// ScannerHeight: ground height at one probe of a terrain scanner, relative to its host (-1 = none).
double Robot::scannerInput(const InputChannel& ch) const {
    double v = -1.0;
    if (ch.index < (int)_scanners.size() && world) {
        const ScannerRt& sc = _scanners[ch.index];
        const Vec2 hostPt = sc.host->getWorldPoint(sc.cfg.localOffset);
        const double x = hostPt.x + sc.cfg.startAhead + ch.sub * sc.cfg.spacing;
        const Vec2 from(x, hostPt.y + sc.cfg.range);
        const Vec2 delta(0.0, -2.0 * sc.cfg.range);
        const RayHit hit = world->rayCast(from, delta);
        if (hit.hit) v = std::clamp((hit.point.y - hostPt.y) / sc.cfg.range, -1.0, 1.0);
        ScanVis& vis = _scanVis[sc.visBase + ch.sub];
        vis.from = from;
        vis.to = hit.hit ? hit.point : from + delta;
        vis.hit = hit.hit;
    }
    return v;
}

// CompassSin / CompassCos / CompassDist: direction and distance to the finish line in the chest frame.
double Robot::compassInput(const InputChannel& ch, Vec2 chestPos, double chestAngle) const {
    using K = InputChannel::Kind;
    double v = 0.0;
    const Vec2 to = std::isfinite(_finishX) ? Vec2(_finishX - chestPos.x, 0.0) : Vec2(1.0, 0.0);
    const Vec2 local = to.unrotated(chestAngle);
    const double len = local.length();
    if (ch.kind == K::CompassDist)
        v = std::isfinite(_finishX) ? std::clamp(std::fabs(to.x) / kCompassRange, 0.0, 1.0) : 1.0;
    else if (len > 1e-9)
        v = (ch.kind == K::CompassSin ? local.y : local.x) / len;
    else
        v = ch.kind == K::CompassCos ? 1.0 : 0.0;
    return v;
}

std::vector<double> Robot::sensorInputs() const {
    using K = InputChannel::Kind;
    std::vector<double> inputs;
    inputs.reserve(std::max<size_t>(inputCount, _layout.size()));

    const Body* chest = _chest;
    const double chestAngle = chest ? chest->angle : 0.0;
    const Vec2 chestPos = chest ? chest->position : Vec2();
    const double dt = world ? world->timeStep : 1.0 / 60.0;
    auto bodyAt = [&](int i) -> const Body* { return (i >= 0 && i < (int)_bodies.size()) ? _bodies[i] : nullptr; };

    for (const auto& ch : _layout) {
        double v = 0.0;
        switch (ch.kind) {
            case K::JointAngle:
            case K::JointSpeed: v = jointMotionInput(ch); break;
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
            case K::ThrusterForce: v = thrusterInput(ch); break;
            case K::Contact:
                if (ch.index < (int)_sensors.size()) v = _sensors[ch.index]->touching ? 1.0 : 0.0;
                break;
            case K::RayProximity: v = rayProximityInput(ch); break;
            case K::GroundHeight: v = chest ? groundProbe(chestPos) : 1.0; break;

            // ---- Optional channels ----
            case K::JointLoad:
                if (const Joint* h = jointAt(ch.index); h && h->maxForce > 1e-9)
                    v = std::clamp(h->motorLoad() / h->maxForce, -1.0, 1.0);
                break;
            case K::ContactForce: v = contactForceInput(ch, dt); break;
            case K::ContactSlope: v = contactSlopeInput(ch); break;
            case K::BodyHeight:
                v = 1.0;
                if (const SensorRt* s = sensorAt(ch.index)) v = groundProbe(s->host->position);
                break;
            case K::AccelX:
            case K::AccelY: v = accelInput(ch, chestAngle, dt); break;
            case K::RayHitObstacle:
            case K::RayHitFinish:
                if (ch.index < (int)_raySensors.size()) {
                    const int vi = _raySensors[ch.index].visBase + ch.sub;
                    if (vi < (int)_rayHitObstacle.size())
                        v = (ch.kind == K::RayHitObstacle ? _rayHitObstacle[vi] : _rayHitFinish[vi]) ? 1.0 : 0.0;
                }
                break;
            case K::ScannerHeight: v = scannerInput(ch); break;
            case K::ClockSin: v = std::sin(_phase * (ch.sub + 1)); break;
            case K::ClockCos: v = std::cos(_phase * (ch.sub + 1)); break;
            case K::Memory:
                if (ch.sub < (int)_memory.size()) v = _memory[ch.sub];
                break;
            case K::CompassSin:
            case K::CompassCos:
            case K::CompassDist: v = compassInput(ch, chestPos, chestAngle); break;
            case K::Energy:
                v = _brain.energyCapacity > 0 ? std::clamp(_energy / _brain.energyCapacity, 0.0, 1.0) : 0.0;
                break;
            default: break;  // controller-only kinds (peers, skill state) are filled by RobotBrain
        }
        inputs.push_back(v);
    }

    return inputs;
}

std::vector<double> Robot::getInputs() const {
    std::vector<double> inputs = sensorInputs();
    if ((int)inputs.size() != inputCount) inputs.resize(inputCount, 0.0);
    return inputs;
}

static constexpr double kMotorGain = 1.0;
static constexpr double kThrusterGain = 1.0;
static constexpr double kImpulseFlash = 0.1;  // s the flame shows after an impulse

// The trainee is idle during the score delay of each round (FitnessConfig::handsOffDelay).
bool Robot::handsOff() const {
    if (_handsOffSteps <= 0) return false;
    // The last round also takes the steps left over by the division.
    const int inRound = _roundSteps > 0 ? _step - std::min(_step / _roundSteps, _rounds - 1) * _roundSteps : _step;
    return inRound < _handsOffSteps;
}

void Robot::think() {
    const bool idle = handsOff();
    if (!_controller.active()) {
        // Zero outputs: what an idle controller gives in the test drive.
        applyOutputs(idle ? std::vector<double>(_outLayout.size(), 0.0) : _network->compute(getInputs()));
        return;
    }
    const double dt = world ? world->timeStep : 1.0 / 60.0;
    applyOutputs(_controller.step(sensorInputs(), dt, idle ? nullptr : _network.get()));
}

// ---------------------------------------------------------------------------
// Outputs: one actuator command per channel of the output layout, then the per-step robot state
// (clock, cooldowns, joint breaking, energy). o is a network output in [-1, 1].
// ---------------------------------------------------------------------------

// JointDrive: motor speed, servo target or spring target, by the joint's control mode.
void Robot::driveJoint(int index, double o, bool outOfEnergy) {
    if (index >= (int)jointIndices.size()) return;
    Joint* h = jointByIndex(jointIndices[index]);
    if (!h || !h->active()) return;
    const DesignJoint& cfg = _jointCfg[index];
    switch (cfg.control) {
        case DesignJoint::Control::Speed: h->motorSpeed = o * h->maxMotorSpeed * kMotorGain; break;
        case DesignJoint::Control::Servo: {
            double target, pos;
            if (h->type == Joint::Piston) {
                const double lo = std::min(cfg.lowerTranslation, cfg.upperTranslation);
                const double hi = std::max(cfg.lowerTranslation, cfg.upperTranslation);
                target = lo + (o * 0.5 + 0.5) * (hi - lo);
                pos = h->position();
            } else {
                if (cfg.limitEnabled) {
                    const double lo = std::min(cfg.lowerAngle, cfg.upperAngle);
                    const double hi = std::max(cfg.lowerAngle, cfg.upperAngle);
                    target = lo + (o * 0.5 + 0.5) * (hi - lo);
                } else {
                    target = o * M_PI;
                }
                pos = (h->a && h->b) ? wrapAngle(h->b->angle - h->a->angle - h->restAngle) : 0.0;
            }
            const double err = h->type == Joint::Piston ? target - pos : wrapAngle(target - pos);
            h->motorSpeed = std::clamp(cfg.servoGain * err, -h->maxMotorSpeed, h->maxMotorSpeed);
            break;
        }
        case DesignJoint::Control::Spring:
            if (h->type == Joint::Piston) {
                h->springTarget = o * 0.5 * std::fabs(cfg.upperTranslation - cfg.lowerTranslation);
            } else if (h->type == Joint::Hinge) {
                h->springTarget =
                    cfg.limitEnabled ? o * 0.5 * std::fabs(cfg.upperAngle - cfg.lowerAngle) : o * M_PI * 0.5;
            } else {
                h->motorSpeed = o * h->maxMotorSpeed;  // wheel: spring is the suspension
            }
            break;
        case DesignJoint::Control::Passive: break;
    }
    if (outOfEnergy) h->motorSpeed = 0.0;
}

// ThrusterThrottle: continuous thrust, or firing an impulse thruster that is off cooldown.
void Robot::driveThruster(int index, double o, bool outOfEnergy) {
    if (index >= (int)thrusterIndices.size()) return;
    Thruster* t = thrusterByIndex(thrusterIndices[index]);
    if (!t) return;
    ThrusterRt& rt = _thrusterRt[index];
    if (rt.cfg.mode == DesignThruster::Mode::Impulse) {
        if (o > 0.0 && rt.cooldown <= 0.0 && !outOfEnergy && t->body) {
            const Vec2 dir = t->worldDirection();
            t->body->applyImpulse(dir * -rt.cfg.impulse, t->body->getWorldPoint(t->localOffset));
            rt.cooldown = rt.cfg.cooldown;
            rt.flash = kImpulseFlash;
            _energyUsedStep += rt.cfg.impulse * _brain.thrusterEnergy;
        }
        t->force = rt.flash > 0.0 ? t->maxForce : 0.0;  // display only
    } else {
        // Map tanh output [-1,1] -> thrust [0,max] so the full network range is usable.
        // Previously negative outputs were clamped to 0, wasting half the output space and
        // making ES (centered ~0) appear thruster-less vs NEAT (saturated ~1).
        double f = (o * 0.5 + 0.5) * t->maxForce;
        f = std::clamp(f, 0.0, t->maxForce);
        t->force = outOfEnergy ? 0.0 : f * kThrusterGain;
    }
}

// Grip: variable friction of a contact sensor's part, or welding it to the ground it touches.
void Robot::driveGrip(int index, double o) {
    if (index >= (int)_sensorRt.size() || !world) return;
    SensorRt& s = _sensorRt[index];
    if (s.cfg.grip == DesignSensor::Grip::Friction) {
        const double f = s.cfg.gripMinFriction + (o * 0.5 + 0.5) * (s.cfg.gripMaxFriction - s.cfg.gripMinFriction);
        if (b2Shape_IsValid(s.host->b2shapeId)) b2Shape_SetFriction(s.host->b2shapeId, (float)f);
    } else if (s.cfg.grip == DesignSensor::Grip::Sticky && s.weldIndex >= 0) {
        Joint& w = world->joints[s.weldIndex];
        if (o > 0.0) {
            if (!w.active() && _sensors[index]->touching) {
                const GroundContact gc = world->groundContact(*s.host);
                if (gc.touching && b2Body_IsValid(gc.ground)) {
                    w.groundBody = gc.ground;
                    w.localAnchorA = (gc.point - s.host->position).unrotated(s.host->angle);
                    const b2Vec2 lb = b2Body_GetLocalPoint(gc.ground, b2Pos{(float)gc.point.x, (float)gc.point.y});
                    w.localAnchorB = Vec2(lb.x, lb.y);
                    w.hasLocalAnchors = true;
                    world->reviveJoint((size_t)s.weldIndex);
                }
            }
        } else if (w.active()) {
            world->breakJoint((size_t)s.weldIndex);
        }
    }
}

// Breakable joints and grip welds that exceed their force limit.
void Robot::breakOverloadedJoints() {
    if (!world) return;
    for (size_t k = 0; k < jointIndices.size(); ++k) {
        const DesignJoint& cfg = _jointCfg[k];
        if (cfg.breakForce <= 0.0) continue;
        Joint* h = jointByIndex(jointIndices[k]);
        if (h && h->active() && h->reactionForce() > cfg.breakForce) {
            world->breakJoint(jointIndices[k]);
            ++_jointsBroken;
        }
    }
    for (auto& s : _sensorRt) {
        if (s.weldIndex < 0) continue;
        Joint& w = world->joints[s.weldIndex];
        if (w.active() && s.cfg.gripMaxForce > 0.0 && w.reactionForce() > s.cfg.gripMaxForce)
            world->breakJoint((size_t)s.weldIndex);
    }
}

void Robot::spendEnergy(double dt) {
    if (!_brain.energyEnabled) return;
    // Impulses fired above, plus motor power (from the last solve) and thrust.
    double used = _energyUsedStep;
    for (size_t k = 0; k < jointIndices.size(); ++k)
        if (Joint* h = jointByIndex(jointIndices[k]); h && h->active() && h->motorEnabled)
            used += std::fabs(h->motorLoad() * h->speed()) * dt;
    for (size_t k = 0; k < thrusterIndices.size(); ++k)
        if (Thruster* t = thrusterByIndex(thrusterIndices[k]); t && !t->impulseMode)
            used += t->force * dt * _brain.thrusterEnergy;
    // Can't spend more than is stored (motors braking on an empty battery still do work).
    const double available = _energy + _brain.energyRegen * dt;
    used = std::min(used, available);
    _energyUsedStep = used;
    _energy = std::clamp(available - used, 0.0, _brain.energyCapacity);
}

void Robot::applyOutputs(const std::vector<double>& outputs) {
    using K = OutputChannel::Kind;
    const double dt = world ? world->timeStep : 1.0 / 60.0;
    const size_t n = std::min(outputs.size(), _outLayout.size());
    const bool outOfEnergy = _brain.energyEnabled && _energy <= 0.0;
    _energyUsedStep = 0.0;  // energy spent this step (read by updateScore)

    for (size_t i = 0; i < n; ++i) {
        const OutputChannel& oc = _outLayout[i];
        const double o = outputs[i];
        switch (oc.kind) {
            case K::JointDrive: driveJoint(oc.index, o, outOfEnergy); break;
            case K::ThrusterThrottle: driveThruster(oc.index, o, outOfEnergy); break;
            case K::ThrusterGimbal:
                if (oc.index < (int)thrusterIndices.size())
                    if (Thruster* t = thrusterByIndex(thrusterIndices[oc.index]))
                        t->angleOffset = std::clamp(o, -1.0, 1.0) * _thrusterRt[oc.index].cfg.gimbalRange;
                break;
            case K::Grip: driveGrip(oc.index, o); break;
            case K::Memory:
                if (oc.index < (int)_memory.size()) _memory[oc.index] = o;
                break;
            case K::ClockRate: _clockRate = std::pow(2.0, std::clamp(o, -1.0, 1.0)); break;
            default: break;  // controller-only kinds (signals, skill scores) never reach the robot
        }
    }

    // ---- Per-step state ----
    _time += dt;
    ++_step;
    if (_brain.clockCount > 0)
        _phase = std::fmod(_phase + 2.0 * M_PI * _brain.clockHz * _clockRate * dt, 2.0 * M_PI * 64.0);
    for (auto& rt : _thrusterRt) {
        rt.cooldown = std::max(0.0, rt.cooldown - dt);
        rt.flash = std::max(0.0, rt.flash - dt);
    }
    breakOverloadedJoints();
    spendEnergy(dt);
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
    for (auto idx : jointIndices) {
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
        if (s->touching) {
            in.anyContact = true;
            break;
        }
    }
    in.chestContact = chest->groundContacts > 0;
    in.energyUsed = _energyUsedStep;
    in.jointsBroken = _jointsBroken;
    in.gripping = !grippingBodies().empty();
    if (terrain) {
        const double g = terrain->heightAt(chest->position.x);
        in.hasGround = g > terrain->killY;
        in.groundOffset = in.hasGround ? g - kLegacyGroundTop : 0.0;
        in.belowKill = chest->position.y < terrain->killY;
        in.startX = terrain->spawnX;
        in.finishX = terrain->finishX;
    }

    cfg.accumulate(_stats, in);
    // Scoring rounds: bank the round that just ended and start the next one from here.
    if (_roundSteps > 0 && _round + 1 < _rounds && _stats.steps + _stats.warmupSteps >= _roundSteps) {
        _roundSum += cfg.evaluate(_stats);
        ++_round;
        _stats = FitnessConfig::nextRound(_stats);
    }
    setFitness((_roundSum + cfg.evaluate(_stats)) / (_round + 1));
    _fallen = _stats.fallen;
    // A robot that died in an earlier round is scored again in the next one.
    _scoringStopped = cfg.isDead(_stats) && _round + 1 >= _rounds;
}

void Robot::setEpisode(const FitnessConfig& cfg, double duration) {
    const double dt = world ? world->timeStep : 1.0 / 60.0;
    _episodeSteps = FitnessConfig::episodeSteps(duration, dt);
    _rounds = std::clamp(cfg.rounds, 1, FitnessConfig::kMaxRounds);
    _roundSteps = _rounds > 1 ? _episodeSteps / _rounds : 0;
    if (_roundSteps <= 0) _rounds = 1, _roundSteps = 0;  // episode too short to split
    _handsOffSteps = cfg.handsOffDelay ? cfg.delaySteps(dt) : 0;
}

void Robot::finalizeScore(const FitnessConfig& cfg, double duration) {
    if (duration > 0.0) {
        const double dt = world ? world->timeStep : 1.0 / 60.0;
        // Only the round being scored can have ended early.
        cfg.padToSteps(_stats, FitnessConfig::episodeSteps(duration, dt) - _round * _roundSteps, dt);
    }
    setFitness((_roundSum + cfg.evaluate(_stats)) / (_round + 1));
}

}  // namespace mech
