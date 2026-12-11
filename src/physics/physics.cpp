#include "physics/physics.h"
#include <algorithm>
#include <cmath>
#include <mutex>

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

double Body::area() const {
    switch (shape) {
        case Circle: return M_PI * radius * radius;
        case Box: return width * height;
        case Capsule: return M_PI * 0.25 * height * height + std::max(0.0, width - height) * height;
        case Polygon: {
            double a = 0;
            for (size_t i = 0; i < verts.size(); ++i) a += Vec2::cross(verts[i], verts[(i + 1) % verts.size()]);
            return std::fabs(a) * 0.5;
        }
    }
    return 0.0;
}

static std::mutex& worldTableMutex() {
    static std::mutex m;
    return m;
}

static int& liveWorlds() {  // guarded by worldTableMutex()
    static int n = 0;
    return n;
}

int PhysicsWorld::liveCount() {
    std::lock_guard<std::mutex> lk(worldTableMutex());
    return liveWorlds();
}

static double wrapPi(double a) {
    a = std::fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0) a += 2.0 * M_PI;
    return a - M_PI;
}

bool Joint::active() const {
    return !broken && b2Joint_IsValid(b2jointId);
}

double Joint::position() const {
    if (!active()) return 0.0;
    switch (type) {
        case Piston: return b2PrismaticJoint_GetCurrentTranslation(b2jointId);
        case Hinge:
        case Wheel: return (a && b) ? wrapPi(b->angle - a->angle) : 0.0;
        default: return 0.0;
    }
}
double Joint::speed() const {
    if (!active()) return 0.0;
    switch (type) {
        case Piston: return b2PrismaticJoint_GetCurrentSpeed(b2jointId);
        case Hinge:
        case Wheel: return (a && b) ? b->angularVelocity - a->angularVelocity : 0.0;
        default: return 0.0;
    }
}
double Joint::motorLoad() const {
    if (!active()) return 0.0;
    switch (type) {
        case Hinge: return b2RevoluteJoint_GetCurrentMotorTorque(b2jointId);
        case Piston: return b2PrismaticJoint_GetCurrentMotorForce(b2jointId);
        case Wheel: return b2WheelJoint_GetCurrentMotorTorque(b2jointId);
        default: return 0.0;
    }
}
double Joint::reactionForce() const {
    if (!active()) return 0.0;
    b2Vec2 f = b2Joint_GetConstraintForce(b2jointId);
    return std::sqrt((double)f.x * f.x + (double)f.y * f.y);
}

Vec2 Thruster::worldDirection() const {
    Vec2 d = localDirection.normalized();
    if (angleOffset != 0.0) d = d.rotated(angleOffset);
    return body ? body->getWorldVector(d) : d;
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
        b2Body_ApplyForce(b2bodyId, b2Vec2{(float)f.x, (float)f.y}, b2Pos{(float)worldPoint.x, (float)worldPoint.y},
                          true);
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

void Body::setLinearVelocity(const Vec2& v) {
    velocity = v;
    if (b2Body_IsValid(b2bodyId)) b2Body_SetLinearVelocity(b2bodyId, b2Vec2{(float)v.x, (float)v.y});
}

void Body::setTransform(const Vec2& pos, double ang) {
    position = pos;
    angle = ang;
    velocity = Vec2(0, 0);
    angularVelocity = 0.0;
    if (!b2Body_IsValid(b2bodyId)) return;
    b2Body_SetTransform(b2bodyId, b2Pos{(float)pos.x, (float)pos.y}, b2MakeRot((float)ang));
    b2Body_SetLinearVelocity(b2bodyId, b2Vec2{0.0f, 0.0f});
    b2Body_SetAngularVelocity(b2bodyId, 0.0f);
}

void Body::setEnabled(bool on) {
    if (!b2Body_IsValid(b2bodyId) || b2Body_IsEnabled(b2bodyId) == on) return;
    if (on)
        b2Body_Enable(b2bodyId);
    else
        b2Body_Disable(b2bodyId);
}

bool Body::enabled() const {
    return b2Body_IsValid(b2bodyId) && b2Body_IsEnabled(b2bodyId);
}

// ---------------------------------------------------------------------------
// PhysicsWorld
// ---------------------------------------------------------------------------

// Collision filtering. Encodes the ownerId rule in Box2D's filter bits so the
// broadphase rejects robot-robot pairs before they become candidate pairs
// (all robots spawn on top of each other, so a per-pair callback is O(N^2)).
// Categories live in physics.h. Sensors exclude robot parts because a foot
// sensor overlaps its own leg.
static b2Filter makeFilterFor(const Body& b) {
    b2Filter f = b2DefaultFilter();
    const bool priv = b.privateSlot >= 0 && b.privateSlot < kMaxCollisionSlots;
    const uint64_t privBit = priv ? 1ull << (kFirstSlotBit + b.privateSlot) : 0;
    if (b.isSensor) {
        f.categoryBits = kCatSensor;
        f.maskBits = kCatStatic | privBit;  // its robot's props count as ground
    } else if (priv && b.isProp) {
        // Static geometry, the robot's parts and its other props; its sensors and rays see it.
        f.categoryBits = privBit;
        f.maskBits = kCatStatic | privBit | kCatSensor | kCatRay;
    } else if (priv) {
        // Robot part with props of its own: the slot bit lets the props (and, with self-collision,
        // its other parts) touch it. Without self-collision a negative group keeps the parts apart.
        f.categoryBits = kCatRobot | privBit;
        f.maskBits = kCatStatic | privBit;
        if (b.collisionSlot < 0) f.groupIndex = -(b.privateSlot + 1);
    } else if (b.ownerId != -1 && b.privateSlot >= kMaxCollisionSlots) {
        // Props in this world, but no slot left for this robot: it must not touch anyone else's.
        f.categoryBits = kCatRobot;
        f.maskBits = kCatStatic;
    } else if (b.ownerId != -1 && b.collisionSlot >= 0 && b.collisionSlot < kMaxCollisionSlots) {
        // Collide with static geometry and with parts sharing this robot's slot bit.
        const uint64_t slotBit = 1ull << (kFirstSlotBit + b.collisionSlot);
        f.categoryBits = kCatRobot | slotBit;
        f.maskBits = kCatStatic | slotBit;
    } else if (b.ownerId != -1) {
        f.categoryBits = kCatRobot;
        f.maskBits = B2_DEFAULT_MASK_BITS & ~kCatRobot;
    } else {
        f.categoryBits = kCatStatic;
        f.maskBits = B2_DEFAULT_MASK_BITS;
    }
    return f;
}

PhysicsWorld::PhysicsWorld(int workerCount) {
    b2WorldDef def = b2DefaultWorldDef();
    // No task callbacks: with workerCount > 1 Box2D uses its internal scheduler.
    // Populations are sharded across many single-threaded worlds instead
    // (see SimulationRunner), so the default is 1.
    def.workerCount = std::max(1, workerCount);
    def.gravity = b2Vec2{(float)gravity.x, (float)gravity.y};
    // 6 substeps matches the old engine's 6*substep stepping.
    def.enableSleep = true;
    {
        // Box2D keeps a global world table: creation/destruction must not race
        // (editor training sessions build worlds on their own threads).
        std::lock_guard<std::mutex> lk(worldTableMutex());
        _worldId = b2CreateWorld(&def);
        ++liveWorlds();
    }
    _worldValid = true;
}

PhysicsWorld::~PhysicsWorld() {
    if (_worldValid && b2World_IsValid(_worldId)) {
        std::lock_guard<std::mutex> lk(worldTableMutex());
        b2DestroyWorld(_worldId);
        --liveWorlds();
    }
    _worldId = {};
    _worldValid = false;
}

b2ShapeId PhysicsWorld::_attachShape(Body& b) {
    b2ShapeDef sdef = b2DefaultShapeDef();
    sdef.material.friction = (float)b.friction;
    sdef.material.restitution = (float)b.restitution;
    // Box2D 3.x derives mass from density*area; map mech mass to a matching density.
    const double area = b.area();
    sdef.density = (area > 1e-9) ? (float)(b.mass / area) : 1.0f;
    sdef.filter = makeFilterFor(b);
    sdef.isSensor = b.isSensor;
    // Robot parts report touches with static geometry (Body::groundContacts).
    sdef.enableContactEvents = !b.isSensor && b.ownerId != -1;
    // Box2D 3.x: sensor overlaps are only reported when BOTH shapes opt in.
    // Sensors only detect static/ground shapes (see makeFilterFor).
    sdef.enableSensorEvents = b.isSensor || b.ownerId == -1 || b.isProp;
    // Box2D 3.x: shapes are created on a body
    b2ShapeId sid{};
    if (b.shape == Body::Circle) {
        b2Circle circle{};
        circle.center = b2Vec2{0.0f, 0.0f};
        circle.radius = (float)b.radius;
        // Box2D 3.x: b2CreateCircleShape
        sid = b2CreateCircleShape(b.b2bodyId, &sdef, &circle);
    } else if (b.shape == Body::Capsule) {
        const float r = (float)(b.height * 0.5);
        const float h = (float)std::max(0.0, b.width * 0.5 - b.height * 0.5);
        b2Capsule cap{b2Vec2{-h, 0.0f}, b2Vec2{h, 0.0f}, r};
        sid = b2CreateCapsuleShape(b.b2bodyId, &sdef, &cap);
    } else {
        b2Polygon poly = b2MakeBox((float)(b.width * 0.5), (float)(b.height * 0.5));
        if (b.shape == Body::Polygon && b.verts.size() >= 3) {
            b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
            int n = 0;
            for (auto& v : b.verts) {
                if (n >= B2_MAX_POLYGON_VERTICES) break;
                pts[n++] = b2Vec2{(float)v.x, (float)v.y};
            }
            b2Hull hull = b2ComputeHull(pts, n);
            if (hull.count >= 3) poly = b2MakePolygon(&hull, 0.0f);  // degenerate -> box fallback
        }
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
    bdef.type = raw->isStatic ? b2_staticBody : raw->isKinematic ? b2_kinematicBody : b2_dynamicBody;
    bdef.position = b2Pos{(float)raw->position.x, (float)raw->position.y};
    bdef.rotation = b2MakeRot((float)raw->angle);
    bdef.linearVelocity = b2Vec2{(float)raw->velocity.x, (float)raw->velocity.y};
    bdef.angularVelocity = (float)raw->angularVelocity;
    // light linear/angular damping to match old engine's 0.99 per-step decay
    bdef.linearDamping = raw->isKinematic ? 0.0f : 0.2f;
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
    auto it =
        std::find_if(bodies.begin(), bodies.end(), [body](const std::unique_ptr<Body>& b) { return b.get() == body; });
    if (it != bodies.end()) bodies.erase(it);
}

void PhysicsWorld::_createB2Joint(Joint& j) {
    j.b2jointId = {};
    if (!j.a || !b2Body_IsValid(j.a->b2bodyId)) return;
    const bool toGround = !j.b;
    if (toGround ? !b2Body_IsValid(j.groundBody) : !b2Body_IsValid(j.b->b2bodyId)) return;
    const b2BodyId idB = toGround ? j.groundBody : j.b->b2bodyId;

    // Local anchor points.
    b2Vec2 la, lb;
    if (j.hasLocalAnchors) {
        la = b2Vec2{(float)j.localAnchorA.x, (float)j.localAnchorA.y};
        lb = b2Vec2{(float)j.localAnchorB.x, (float)j.localAnchorB.y};
    } else {
        b2Pos wa{(float)j.anchor.x, (float)j.anchor.y};
        la = b2Body_GetLocalPoint(j.a->b2bodyId, wa);
        lb = b2Body_GetLocalPoint(idB, wa);
        // Record them for drawing (the Box2D joint keeps using la/lb as computed here).
        j.localAnchorA = Vec2(la.x, la.y);
        j.localAnchorB = Vec2(lb.x, lb.y);
    }
    const double angA = j.a->angle;
    const double angB = toGround ? (double)b2Rot_GetAngle(b2Body_GetRotation(idB)) : j.b->angle;

    auto setBase = [&](b2JointDef& d, double frameAngleA, double frameAngleB) {
        d.bodyIdA = j.a->b2bodyId;
        d.bodyIdB = idB;
        d.localFrameA.p = la;
        d.localFrameB.p = lb;
        d.localFrameA.q = b2MakeRot((float)frameAngleA);
        d.localFrameB.q = b2MakeRot((float)frameAngleB);
    };
    switch (j.type) {
        case Joint::Hinge: {
            // Frame B is rotated so the joint angle is 0 in the creation pose: limits
            // and the spring target are then relative to that pose and stay inside
            // Box2D's [-0.99*pi, 0.99*pi] even for parts created at large angles.
            // (Parts at the same angle get an identity rotation, as before.)
            b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
            setBase(def.base, 0.0, angA - angB);
            def.enableMotor = j.motorEnabled;
            def.motorSpeed = (float)j.motorSpeed;
            def.maxMotorTorque = (float)j.maxForce;
            def.enableLimit = j.enableLimit;
            constexpr double kMaxLimit = 0.99 * M_PI;
            if (j.enableLimit) {
                def.lowerAngle = (float)std::clamp(std::min(j.lowerAngle, j.upperAngle), -kMaxLimit, kMaxLimit);
                def.upperAngle = (float)std::clamp(std::max(j.lowerAngle, j.upperAngle), -kMaxLimit, kMaxLimit);
            }
            def.enableSpring = j.springEnabled;
            def.hertz = (float)j.springHz;
            def.dampingRatio = (float)j.springDamping;
            def.targetAngle = (float)std::clamp(j.springTarget, -kMaxLimit, kMaxLimit);
            j.b2jointId = b2CreateRevoluteJoint(_worldId, &def);
            break;
        }
        case Joint::Piston: {
            // Frames aligned at creation: B slides along A's axis without rotating.
            b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
            setBase(def.base, j.axisAngle, j.axisAngle + angA - angB);
            def.enableMotor = j.motorEnabled;
            def.motorSpeed = (float)j.motorSpeed;
            def.maxMotorForce = (float)j.maxForce;
            def.enableLimit = j.enableLimit;
            def.lowerTranslation = (float)std::min(j.lowerTranslation, j.upperTranslation);
            def.upperTranslation = (float)std::max(j.lowerTranslation, j.upperTranslation);
            def.enableSpring = j.springEnabled;
            def.hertz = (float)j.springHz;
            def.dampingRatio = (float)j.springDamping;
            def.targetTranslation = (float)j.springTarget;
            j.b2jointId = b2CreatePrismaticJoint(_worldId, &def);
            break;
        }
        case Joint::Wheel: {
            b2WheelJointDef def = b2DefaultWheelJointDef();
            setBase(def.base, j.axisAngle, j.axisAngle + angA - angB);
            def.enableMotor = j.motorEnabled;
            def.motorSpeed = (float)j.motorSpeed;
            def.maxMotorTorque = (float)j.maxForce;
            def.enableSpring = j.springHz > 0.0;
            def.hertz = (float)j.springHz;
            def.dampingRatio = (float)j.springDamping;
            def.enableLimit = true;
            def.lowerTranslation = (float)std::min(j.lowerTranslation, j.upperTranslation);
            def.upperTranslation = (float)std::max(j.lowerTranslation, j.upperTranslation);
            j.b2jointId = b2CreateWheelJoint(_worldId, &def);
            break;
        }
        case Joint::Weld: {
            b2WeldJointDef def = b2DefaultWeldJointDef();
            setBase(def.base, 0.0, angA - angB);
            j.b2jointId = b2CreateWeldJoint(_worldId, &def);
            break;
        }
    }
}

size_t PhysicsWorld::addJoint(const Joint& joint) {
    joints.push_back(joint);
    Joint& j = joints.back();
    if (j.a && j.b) j.restAngle = j.b->angle - j.a->angle;
    _createB2Joint(j);
    return joints.size() - 1;
}

void PhysicsWorld::breakJoint(size_t index) {
    if (index >= joints.size()) return;
    Joint& j = joints[index];
    if (b2Joint_IsValid(j.b2jointId)) b2DestroyJoint(j.b2jointId);
    j.b2jointId = {};
    j.broken = true;
}

void PhysicsWorld::reviveJoint(size_t index) {
    if (index >= joints.size()) return;
    Joint& j = joints[index];
    if (b2Joint_IsValid(j.b2jointId)) b2DestroyJoint(j.b2jointId);
    j.broken = false;
    _createB2Joint(j);
    if (!b2Joint_IsValid(j.b2jointId)) j.broken = true;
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

void PhysicsWorld::clearStatic() {
    for (auto id : _chainBodies)
        if (b2Body_IsValid(id)) b2DestroyBody(id);
    _chainBodies.clear();

    std::vector<std::unique_ptr<Body>> kept;
    kept.reserve(bodies.size());
    for (auto& b : bodies) {
        if (!b->isStatic) {
            kept.push_back(std::move(b));
            continue;
        }
        if (b2Body_IsValid(b->b2bodyId)) b2DestroyBody(b->b2bodyId);
    }
    bodies = std::move(kept);
}

void PhysicsWorld::addStaticChain(const std::vector<Vec2>& points, double friction) {
    if (points.size() < 2 || !_worldValid) return;
    // Reverse to right-to-left so Box2D's right-hand normal points up/out of the solid.
    std::vector<b2Vec2> pts;
    pts.reserve(points.size());
    for (auto it = points.rbegin(); it != points.rend(); ++it) {
        b2Vec2 p{(float)it->x, (float)it->y};
        if (!pts.empty()) {
            const float dx = p.x - pts.back().x, dy = p.y - pts.back().y;
            if (dx * dx + dy * dy < 1e-4f) continue;  // closer than ~linear slop
        }
        pts.push_back(p);
    }
    if (pts.size() < 2) return;

    b2BodyDef bdef = b2DefaultBodyDef();
    bdef.type = b2_staticBody;
    b2BodyId bid = b2CreateBody(_worldId, &bdef);

    // Ghost points continue the end segments so the ends collide smoothly.
    auto extend = [](b2Vec2 from, b2Vec2 to) {
        b2Vec2 d{to.x - from.x, to.y - from.y};
        float l = std::sqrt(d.x * d.x + d.y * d.y);
        if (l < 1e-6f) return b2Vec2{to.x + 1.0f, to.y};
        return b2Vec2{to.x + d.x / l, to.y + d.y / l};
    };
    b2SurfaceMaterial mat = b2DefaultSurfaceMaterial();
    mat.friction = (float)friction;
    mat.restitution = 0.0f;

    b2ChainDef cdef = b2DefaultChainDef();
    cdef.points = pts.data();
    cdef.pointCount = (int)pts.size();
    cdef.ghost1 = extend(pts[1], pts[0]);
    cdef.ghost2 = extend(pts[pts.size() - 2], pts.back());
    cdef.materials = &mat;
    cdef.materialCount = 1;
    cdef.filter.categoryBits = kCatStatic;
    cdef.filter.maskBits = B2_DEFAULT_MASK_BITS;
    cdef.isLoop = false;
    cdef.enableSensorEvents = true;
    b2CreateChain(bid, &cdef);
    _chainBodies.push_back(bid);
}

// ---------------------------------------------------------------------------
// Per-step helpers
// ---------------------------------------------------------------------------

void PhysicsWorld::_updateMotors() {
    for (auto& j : joints) {
        if (j.broken || !b2Joint_IsValid(j.b2jointId)) continue;
        // Forward motorSpeed / spring target writes (done each frame by Robot::applyOutputs).
        // Speed is limited at the caller (Robot) via maxMotorSpeed.
        switch (j.type) {
            case Joint::Hinge:
                b2RevoluteJoint_EnableMotor(j.b2jointId, j.motorEnabled);
                b2RevoluteJoint_SetTargetMotorSpeed(j.b2jointId, (float)j.motorSpeed);
                b2RevoluteJoint_SetMaxMotorTorque(j.b2jointId, (float)j.maxForce);
                if (j.springEnabled)
                    b2RevoluteJoint_SetTargetAngle(j.b2jointId,
                                                   (float)std::clamp(j.springTarget, -0.99 * M_PI, 0.99 * M_PI));
                break;
            case Joint::Piston:
                b2PrismaticJoint_EnableMotor(j.b2jointId, j.motorEnabled);
                b2PrismaticJoint_SetTargetMotorSpeed(j.b2jointId, (float)j.motorSpeed);
                b2PrismaticJoint_SetMaxMotorForce(j.b2jointId, (float)j.maxForce);
                if (j.springEnabled) b2PrismaticJoint_SetTargetTranslation(j.b2jointId, (float)j.springTarget);
                break;
            case Joint::Wheel:
                b2WheelJoint_EnableMotor(j.b2jointId, j.motorEnabled);
                b2WheelJoint_SetTargetMotorSpeed(j.b2jointId, (float)j.motorSpeed);
                b2WheelJoint_SetMaxMotorTorque(j.b2jointId, (float)j.maxForce);
                break;
            case Joint::Weld: break;
        }
    }
}

void PhysicsWorld::_applyThrusters() {
    for (auto& t : thrusters) {
        if (!t.body || t.impulseMode) continue;
        if (std::fabs(t.force) < 1e-4) continue;
        // localDirection and localOffset are in body local frame (plus gimbal offset)
        b2Vec2 dir{(float)t.localDirection.x, (float)t.localDirection.y};
        float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
        if (len > 1e-6f) {
            dir.x /= len;
            dir.y /= len;
        }
        if (t.angleOffset != 0.0) {
            const float c = std::cos((float)t.angleOffset), sn = std::sin((float)t.angleOffset);
            dir = b2Vec2{dir.x * c - dir.y * sn, dir.x * sn + dir.y * c};
        }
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

// Box2D 3.x reports sensor overlaps as sensor events (not contact events).
// A sensor may overlap several shapes at once, so keep a count.
void PhysicsWorld::_processSensorEvents() {
    b2SensorEvents events = b2World_GetSensorEvents(_worldId);
    for (int i = 0; i < events.beginCount; ++i) {
        b2ShapeId sid = events.beginEvents[i].sensorShapeId;
        if (!b2Shape_IsValid(sid)) continue;
        if (auto* s = static_cast<Body*>(b2Shape_GetUserData(sid))) {
            ++s->touchCount;
            s->touching = true;
        }
    }
    for (int i = 0; i < events.endCount; ++i) {
        // End events are also emitted for destroyed sensors (clearDynamic).
        b2ShapeId sid = events.endEvents[i].sensorShapeId;
        if (!b2Shape_IsValid(sid)) continue;
        if (auto* s = static_cast<Body*>(b2Shape_GetUserData(sid))) {
            s->touchCount = std::max(0, s->touchCount - 1);
            s->touching = s->touchCount > 0;
        }
    }
}

RayHit PhysicsWorld::rayCast(Vec2 origin, Vec2 translation, uint64_t mask) const {
    RayHit out;
    if (!_worldValid) return out;
    b2QueryFilter filter{kCatRay, mask};
    b2Pos o{};
    o.x = (float)origin.x;
    o.y = (float)origin.y;
    b2RayResult r = b2World_CastRayClosest(_worldId, o, b2Vec2{(float)translation.x, (float)translation.y}, filter);
    if (!r.hit) return out;
    out.hit = true;
    out.fraction = r.fraction;
    out.point = Vec2(r.point.x, r.point.y);
    out.normal = Vec2(r.normal.x, r.normal.y);
    if (b2Shape_IsValid(r.shapeId))
        if (auto* body = static_cast<Body*>(b2Shape_GetUserData(r.shapeId))) {
            out.obstacle = body->isStatic || body->isProp;
            out.body = body;
        }
    return out;
}

// Ground to a robot part: static geometry, or a level prop (only its own robot's ever touch it).
static bool isGround(b2ShapeId shape) {
    if (b2Body_GetType(b2Shape_GetBody(shape)) == b2_staticBody) return true;
    const auto* body = static_cast<const Body*>(b2Shape_GetUserData(shape));
    return body && body->isProp;
}

GroundContact PhysicsWorld::groundContact(const Body& body) const {
    GroundContact gc;
    if (!b2Body_IsValid(body.b2bodyId)) return gc;
    b2ContactData data[16];
    const int n = b2Body_GetContactData(body.b2bodyId, data, 16);
    Vec2 nsum(0, 0);
    for (int i = 0; i < n; ++i) {
        const b2ContactData& c = data[i];
        if (!b2Shape_IsValid(c.shapeIdA) || !b2Shape_IsValid(c.shapeIdB)) continue;
        const b2BodyId ba = b2Shape_GetBody(c.shapeIdA), bb = b2Shape_GetBody(c.shapeIdB);
        const bool aStatic = isGround(c.shapeIdA), bStatic = isGround(c.shapeIdB);
        if (aStatic == bStatic) continue;  // only robot-vs-ground
        const b2Manifold& m = c.manifold;
        if (m.pointCount <= 0) continue;
        double imp = 0;
        for (int k = 0; k < m.pointCount; ++k) imp += m.points[k].totalNormalImpulse;
        if (imp <= 0.0) continue;
        // Manifold normal points from shape A to shape B; flip so it points out of the ground.
        Vec2 nrm(m.normal.x, m.normal.y);
        if (aStatic) { /* A = ground -> already out of the ground */
        } else
            nrm = -nrm;
        gc.touching = true;
        gc.normalImpulse += imp;
        nsum += nrm * imp;
        gc.ground = aStatic ? ba : bb;
        const b2Pos ca = b2Body_GetWorldCenter(ba);
        gc.point = Vec2((double)ca.x + m.points[0].anchorA.x, (double)ca.y + m.points[0].anchorA.y);
    }
    if (gc.touching && nsum.length() > 1e-9) gc.normal = nsum.normalized();
    return gc;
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
    _processSensorEvents();
    _processContactEvents();
}

// Counts touches between robot parts and static geometry (terrain).
void PhysicsWorld::_processContactEvents() {
    b2ContactEvents ev = b2World_GetContactEvents(_worldId);
    auto robotPart = [](b2ShapeId a, b2ShapeId b) -> Body* {
        if (!b2Shape_IsValid(a) || !b2Shape_IsValid(b)) return nullptr;
        if (!isGround(b)) return nullptr;
        auto* body = static_cast<Body*>(b2Shape_GetUserData(a));
        return (body && body->ownerId != -1 && !body->isSensor && !body->isProp) ? body : nullptr;
    };
    for (int i = 0; i < ev.beginCount; ++i) {
        const auto& e = ev.beginEvents[i];
        if (Body* p = robotPart(e.shapeIdA, e.shapeIdB)) ++p->groundContacts;
        if (Body* p = robotPart(e.shapeIdB, e.shapeIdA)) ++p->groundContacts;
    }
    for (int i = 0; i < ev.endCount; ++i) {
        // End events can name destroyed shapes (robotPart checks validity).
        const auto& e = ev.endEvents[i];
        if (Body* p = robotPart(e.shapeIdA, e.shapeIdB)) p->groundContacts = std::max(0, p->groundContacts - 1);
        if (Body* p = robotPart(e.shapeIdB, e.shapeIdA)) p->groundContacts = std::max(0, p->groundContacts - 1);
    }
}

}  // namespace mech
