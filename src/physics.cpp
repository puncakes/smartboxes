#include "physics.h"
#include <algorithm>
#include <cmath>

namespace mech {

// ---------------------------------------------------------------------------
// Body helpers
// ---------------------------------------------------------------------------

void Body::_pullFromB2() {
    if (!b2Body_IsValid(b2bodyId)) return;
    b2Pos pos = b2Body_GetPosition(b2bodyId);
    b2Rot rot = b2Body_GetRotation(b2bodyId);
    position = Vec2(pos.x, pos.y);
    // b2Rot is (c,s)
    angle = std::atan2((double)rot.s, (double)rot.c);
    b2Vec2 vel = b2Body_GetLinearVelocity(b2bodyId);
    velocity = Vec2(vel.x, vel.y);
    angularVelocity = (double)b2Body_GetAngularVelocity(b2bodyId);
}

void Body::_pushToB2() {
    if (!b2Body_IsValid(b2bodyId)) return;
    if (b2Shape_IsValid(b2shapeId)) {
        b2Shape_SetFriction(b2shapeId, (float)friction);
        b2Shape_SetRestitution(b2shapeId, (float)restitution);
    }
}

Vec2 Body::getWorldPoint(const Vec2& localPoint) const {
    if (b2Body_IsValid(b2bodyId)) {
        b2Pos wp = b2Body_GetWorldPoint(b2bodyId, b2Vec2{(float)localPoint.x, (float)localPoint.y});
        return Vec2((double)wp.x, (double)wp.y);
    }
    // fallback: direct math (identical to old implementation)
    Mat3 rot = Mat3::rotation(angle);
    Mat3 trans = Mat3::translation(position.x, position.y);
    Mat3 world = trans * rot;
    return world.transformPoint(localPoint);
}

Vec2 Body::getWorldVector(const Vec2& localVector) const {
    if (b2Body_IsValid(b2bodyId)) {
        b2Vec2 wv = b2Body_GetWorldVector(b2bodyId, b2Vec2{(float)localVector.x, (float)localVector.y});
        return Vec2((double)wv.x, (double)wv.y);
    }
    Mat3 rot = Mat3::rotation(angle);
    return rot.transformVector(localVector);
}

void Body::applyForce(const Vec2& f, const Vec2& worldPoint) {
    if (b2Body_IsValid(b2bodyId)) {
        b2Body_ApplyForce(b2bodyId, b2Vec2{(float)f.x, (float)f.y},
                          b2Pos{(float)worldPoint.x, (float)worldPoint.y}, true);
    } else {
        // before body is added to world: accumulate
        forceAccum += f;
        Vec2 r = worldPoint - position;
        torqueAccum += Vec2::cross(r, f);
    }
}

void Body::applyImpulse(const Vec2& j, const Vec2& worldPoint) {
    if (b2Body_IsValid(b2bodyId)) {
        b2Body_ApplyLinearImpulse(b2bodyId, b2Vec2{(float)j.x, (float)j.y},
                                  b2Pos{(float)worldPoint.x, (float)worldPoint.y}, true);
        // angular part is implicit in b2Body_ApplyLinearImpulse
    } else {
        velocity += j * invMass;
        Vec2 r = worldPoint - position;
        angularVelocity += invInertia * Vec2::cross(r, j);
    }
}

// ---------------------------------------------------------------------------
// PhysicsWorld
// ---------------------------------------------------------------------------

static b2Filter makeFilterFor() {
    // Collision filtering is handled by the CustomFilterCallback (ownerId-based).
    // Category/mask bits are kept at defaults; the callback decides per-pair.
    return b2DefaultFilter();
}

PhysicsWorld::PhysicsWorld() {
    b2WorldDef def = b2DefaultWorldDef();
    def.gravity = b2Vec2{(float)gravity.x, (float)gravity.y};
    // 6 substeps matches the old engine's 6*substep stepping.
    def.enableSleep = true;
    _worldId = b2CreateWorld(&def);
    _worldValid = true;

    // Install the ownerId-based collision filter
    b2World_SetCustomFilterCallback(_worldId, &PhysicsWorld::_shouldCollideCallback, this);
}

PhysicsWorld::~PhysicsWorld() {
    if (_worldValid && b2World_IsValid(_worldId)) {
        b2DestroyWorld(_worldId);
    }
    _worldId = {};
    _worldValid = false;
}

bool PhysicsWorld::_shouldCollideCallback(b2ShapeId shapeA, b2ShapeId shapeB, void* ctx) {
    auto* self = static_cast<PhysicsWorld*>(ctx);
    (void)self;
    // Look up ownerIds via shape userData (which stores Body*)
    auto* a = static_cast<Body*>(b2Shape_GetUserData(shapeA));
    auto* b = static_cast<Body*>(b2Shape_GetUserData(shapeB));
    if (!a || !b) return true;
    // Sensors report contact but exert no physical response, so they collide
    // with anything (ground and other robots alike). Otherwise keep the old
    // rule: two robot-owned bodies (ownerId != -1) don't collide.
    if (a->isSensor || b->isSensor) return true;
    // old rule: if both owners are valid robots, don't collide (ownerId != -1)
    if (a->ownerId != -1 && b->ownerId != -1) return false;
    // otherwise (at least one is static/ground), collide
    return true;
}

b2ShapeId PhysicsWorld::_attachShape(Body& b) {
    b2ShapeDef sdef = b2DefaultShapeDef();
    sdef.material.friction = (float)b.friction;
    sdef.material.restitution = (float)b.restitution;
    // Box2D 3.x derives mass from density*area; map mech mass to a matching density.
    double area = 0.0;
    if (b.shape == Body::Circle) area = M_PI * b.radius * b.radius;
    else area = b.width * b.height;
    sdef.density = (area > 1e-9) ? (float)(b.mass / area) : 1.0f;
    sdef.filter = makeFilterFor();
    sdef.enableCustomFiltering = true;
    sdef.isSensor = b.isSensor;
    sdef.enableSensorEvents = b.isSensor;
    // Box2D 3.x: shapes are created on a body
    b2ShapeId sid{};
    if (b.shape == Body::Circle) {
        b2Circle circle{};
        circle.center = b2Vec2{0.0f, 0.0f};
        circle.radius = (float)b.radius;
        // Box2D 3.x: b2CreateCircleShape
        sid = b2CreateCircleShape(b.b2bodyId, &sdef, &circle);
    } else {
        b2Polygon poly = b2MakeBox((float)(b.width * 0.5), (float)(b.height * 0.5));
        sid = b2CreatePolygonShape(b.b2bodyId, &sdef, &poly);
    }
    if (b2Shape_IsValid(sid)) {
        b2Shape_SetUserData(sid, &b);
    }
    return sid;
}

Body* PhysicsWorld::addBody(std::unique_ptr<Body> body) {
    if (!body) return nullptr;
    Body* raw = body.get();
    raw->id = _nextBodyId++;

    // keep gravity in sync (in case it was changed before first body)
    if (_worldValid) {
        b2World_SetGravity(_worldId, b2Vec2{(float)gravity.x, (float)gravity.y});
    }

    // create the underlying Box2D body
    b2BodyDef bdef = b2DefaultBodyDef();
    bdef.type = raw->isStatic ? b2_staticBody : b2_dynamicBody;
    bdef.position = b2Pos{(float)raw->position.x, (float)raw->position.y};
    bdef.rotation = b2MakeRot((float)raw->angle);
    bdef.linearVelocity = b2Vec2{(float)raw->velocity.x, (float)raw->velocity.y};
    bdef.angularVelocity = (float)raw->angularVelocity;
    // light linear/angular damping to match old engine's 0.99 per-step decay
    bdef.linearDamping = 0.2f;
    bdef.angularDamping = 0.2f;
    bdef.isAwake = true;

    raw->b2bodyId = b2CreateBody(_worldId, &bdef);
    raw->b2shapeId = _attachShape(*raw);

    b2Body_SetUserData(raw->b2bodyId, raw);

    // flush any pre-world forces already queued on the Body
    if (raw->forceAccum.x != 0.0 || raw->forceAccum.y != 0.0 || raw->torqueAccum != 0.0) {
        b2Vec2 f{(float)raw->forceAccum.x, (float)raw->forceAccum.y};
        b2Body_ApplyForceToCenter(raw->b2bodyId, f, true);
        if (raw->torqueAccum != 0.0) b2Body_ApplyTorque(raw->b2bodyId, (float)raw->torqueAccum, true);
        raw->forceAccum = Vec2(0, 0);
        raw->torqueAccum = 0.0;
    }

    bodies.push_back(std::move(body));
    return raw;
}

void PhysicsWorld::removeBody(Body* body) {
    if (!body) return;
    if (b2Body_IsValid(body->b2bodyId)) {
        b2DestroyBody(body->b2bodyId);
        body->b2bodyId = {};
        body->b2shapeId = {};
    }
    auto it = std::find_if(bodies.begin(), bodies.end(),
        [body](const std::unique_ptr<Body>& b) { return b.get() == body; });
    if (it != bodies.end()) bodies.erase(it);
}

void PhysicsWorld::_createB2Joint(Joint& j) {
    if (!j.a || !j.b) return;
    if (!b2Body_IsValid(j.a->b2bodyId) || !b2Body_IsValid(j.b->b2bodyId)) return;

    b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
    def.base.bodyIdA = j.a->b2bodyId;
    def.base.bodyIdB = j.b->b2bodyId;
    // local anchors: Box2D expects them in each body's local space
    if (j.hasLocalAnchors) {
        def.base.localFrameA.p = b2Vec2{(float)j.localAnchorA.x, (float)j.localAnchorA.y};
        def.base.localFrameB.p = b2Vec2{(float)j.localAnchorB.x, (float)j.localAnchorB.y};
        def.base.localFrameA.q = b2Rot_identity;
        def.base.localFrameB.q = b2Rot_identity;
    } else {
        // anchor as world point -> convert to each body's local
        b2Vec2 wa{(float)j.anchor.x, (float)j.anchor.y};
        def.base.localFrameA.p = b2Body_GetLocalPoint(j.a->b2bodyId, b2Pos{wa.x, wa.y});
        def.base.localFrameB.p = b2Body_GetLocalPoint(j.b->b2bodyId, b2Pos{wa.x, wa.y});
        def.base.localFrameA.q = b2Rot_identity;
        def.base.localFrameB.q = b2Rot_identity;
    }
    def.enableMotor = j.motorEnabled;
    def.motorSpeed = (float)j.motorSpeed;
    def.maxMotorTorque = (float)j.maxForce;
    def.enableLimit = false;
    def.enableSpring = false;

    j.b2jointId = b2CreateRevoluteJoint(_worldId, &def);
}

void PhysicsWorld::addJoint(const Joint& joint) {
    joints.push_back(joint);
    _createB2Joint(joints.back());
}

void PhysicsWorld::addThruster(const Thruster& thruster) {
    thrusters.push_back(thruster);
}

void PhysicsWorld::clearDynamic() {
    // Collect non-static bodies before erasing (Box2D destroys shapes/collisions
    // alongside bodies, but joints must be destroyed explicitly first).
    // Destroy all joints first so they don't reference bodies we're about to drop.
    for (auto& j : joints) {
        if (b2Joint_IsValid(j.b2jointId)) {
            b2DestroyJoint(j.b2jointId);
            j.b2jointId = {};
        }
    }
    joints.clear();

    // Build kept vs removed sets
    std::vector<std::unique_ptr<Body>> kept;
    kept.reserve(bodies.size());
    for (auto& b : bodies) {
        if (b->isStatic) {
            kept.push_back(std::move(b));
        } else {
            if (b2Body_IsValid(b->b2bodyId)) {
                b2DestroyBody(b->b2bodyId);
                b->b2bodyId = {};
                b->b2shapeId = {};
            }
        }
    }
    bodies = std::move(kept);
    // reassign stable ids for remaining bodies
    for (size_t i = 0; i < bodies.size(); ++i) bodies[i]->id = (uint32_t)i;

    thrusters.clear();
}

// ---------------------------------------------------------------------------
// Per-step helpers
// ---------------------------------------------------------------------------

void PhysicsWorld::_updateMotors() {
    for (auto& j : joints) {
        if (!b2Joint_IsValid(j.b2jointId)) continue;
        // Forward motorSpeed writes (done each frame by Robot::applyOutputs)
        b2RevoluteJoint_EnableMotor(j.b2jointId, j.motorEnabled);
        b2RevoluteJoint_SetTargetMotorSpeed(j.b2jointId, (float)j.motorSpeed);
        b2RevoluteJoint_SetMaxMotorTorque(j.b2jointId, (float)j.maxForce);
        // clamp semantics are also done by Box2D internally based on maxMotorTorque;
        // we additionally limit speed at the caller (Robot) via maxMotorSpeed.
    }
}

void PhysicsWorld::_applyThrusters() {
    for (auto& t : thrusters) {
        if (!t.body) continue;
        if (std::fabs(t.force) < 1e-4) continue;
        // localDirection and localOffset are in body local frame
        b2Vec2 dir{(float)t.localDirection.x, (float)t.localDirection.y};
        // Normalize like old engine handled implicitly via Body helpers
        float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
        if (len > 1e-6f) { dir.x /= len; dir.y /= len; }
        b2BodyId bid = t.body->b2bodyId;
        if (!b2Body_IsValid(bid)) continue;
        b2Vec2 worldDir = b2Body_GetWorldVector(bid, dir);
        b2Pos worldPoint = b2Body_GetWorldPoint(bid, b2Vec2{(float)t.localOffset.x, (float)t.localOffset.y});
        // Rocket semantics: thrust is opposite to the nozzle/exhaust direction
        b2Vec2 force{-worldDir.x * (float)t.force, -worldDir.y * (float)t.force};
        b2Body_ApplyForce(bid, force, worldPoint, true);
        // Clear caller's local accumulator if it also uses Body::applyForce
        // (the robot directly drives thruster force, not forceAccum).
    }
}

void PhysicsWorld::_pullAll() {
    for (auto& b : bodies) b->_pullFromB2();
}

void PhysicsWorld::_processContactEvents() {
    b2ContactEvents events = b2World_GetContactEvents(_worldId);
    for (int i = 0; i < events.beginCount; ++i) {
        auto* a = static_cast<Body*>(b2Shape_GetUserData(events.beginEvents[i].shapeIdA));
        auto* b = static_cast<Body*>(b2Shape_GetUserData(events.beginEvents[i].shapeIdB));
        if (a && a->isSensor) a->touching = true;
        if (b && b->isSensor) b->touching = true;
    }
    for (int i = 0; i < events.endCount; ++i) {
        auto* a = static_cast<Body*>(b2Shape_GetUserData(events.endEvents[i].shapeIdA));
        auto* b = static_cast<Body*>(b2Shape_GetUserData(events.endEvents[i].shapeIdB));
        if (a && a->isSensor) a->touching = false;
        if (b && b->isSensor) b->touching = false;
    }
}

void PhysicsWorld::step() {
    // Sync gravity each step in case caller mutated it
    b2World_SetGravity(_worldId, b2Vec2{(float)gravity.x, (float)gravity.y});

    // Push pending thruster forces + joint motor updates into Box2D
    _applyThrusters();
    _updateMotors();

    // Flush any residual per-body accumulators (rare, only when callers use
    // Body::applyForce before the body was added to the world).
    for (auto& b : bodies) {
        if (b->forceAccum.x != 0.0 || b->forceAccum.y != 0.0) {
            b2Body_ApplyForceToCenter(b->b2bodyId, b2Vec2{(float)b->forceAccum.x, (float)b->forceAccum.y}, true);
            b->forceAccum = Vec2(0, 0);
        }
        if (b->torqueAccum != 0.0) {
            b2Body_ApplyTorque(b->b2bodyId, (float)b->torqueAccum, true);
            b->torqueAccum = 0.0;
        }
    }

    constexpr int subSteps = 4;
    b2World_Step(_worldId, (float)timeStep, subSteps);

    _pullAll();
    _processContactEvents();
}

} // namespace mech
