#pragma once

#include "mech_math.h"
#include <box2d/box2d.h>
#include <vector>
#include <memory>
#include <cstdint>
#include <cmath>

namespace mech {

struct Body;
struct Joint;
struct Thruster;

// Stable id alias
using BodyId = uint32_t;

// Internal helpers — defined in physics.cpp
namespace b2detail {
struct Bodies {
    std::vector<std::unique_ptr<Body>> list;
    b2WorldId worldId = b2WorldId{};
    // map mech BodyId -> index into Bodies::list (keeps ids stable after erasures)
    uint32_t nextId = 0;
};
}

// ---------------------------------------------------------------------------
// Body — thin Box2D wrapper.  Field *names* match the old physics.h so that
// robot.cpp / simulation.cpp / the renderer never need to be touched.
// ---------------------------------------------------------------------------
struct Body {
    enum ShapeType { Circle, Box };
    ShapeType shape = Circle;
    double radius = 0.5;
    double width = 1.0;
    double height = 1.0;

    // Physical properties — mirror Box2D material/density so callers can set
    // them *before* the body is added to the world, and read them back via
    // the field name.
    double mass = 1.0;
    double invMass = 1.0;
    double inertia = 1.0;
    double invInertia = 1.0;

    // Kinematic state — proxied through Box2D accessors
    Vec2 position;
    Vec2 velocity;
    double angle = 0.0;
    double angularVelocity = 0.0;

    // Force accumulators (kept for compatibility; flushed into Box2D each step)
    Vec2 forceAccum;
    double torqueAccum = 0.0;

    double restitution = 0.1;
    double friction = 0.6;

    bool isStatic = false;
    bool sleeping = false;

    uint32_t id = 0;

    // Collision filtering — ownerId scheme preserved (robots with same owner
    // should not collide with each other; ground has -1).
    int ownerId = -1;

    bool isTrigger = false;
    bool intersecting = false;

    // ---- Box2D handles (set after body is added to the world) ----
    b2BodyId b2bodyId = {};
    b2ShapeId b2shapeId = {};

    // Box2D requires a concrete owner for shape/body lifetime. Keep raw Body*?
    // The PhysicsWorld destroys everything, so handles are enough.

    Body(double m = 1.0) { setMass(m); }

    // ---- Helpers that delegate to Box2D when live, otherwise local state ----
    void setMass(double m) {
        mass = m;
        invMass = m > 0.0 ? 1.0 / m : 0.0;
        double I;
        if (shape == Circle)
            I = 0.5 * mass * radius * radius;
        else
            I = (1.0 / 12.0) * mass * (width * width + height * height);
        inertia = I;
        invInertia = I > 0.0 ? 1.0 / I : 0.0;
    }

    // Sync the public fields from Box2D (called once per step).
    void _pullFromB2();

    // Push pending property changes into Box2D.
    void _pushToB2();

    Vec2 getWorldPoint(const Vec2& localPoint) const;
    Vec2 getWorldVector(const Vec2& localVector) const;
    void applyForce(const Vec2& f, const Vec2& worldPoint);
    void applyImpulse(const Vec2& j, const Vec2& worldPoint);
};

// ---------------------------------------------------------------------------
// Joint  — revolute with motor
// ---------------------------------------------------------------------------
struct Joint {
    enum Type { Hinge };
    Type type = Hinge;
    Body* a = nullptr;
    Body* b = nullptr;
    Vec2 anchor;
    Vec2 localAnchorA;
    Vec2 localAnchorB;
    bool hasLocalAnchors = false;
    double maxForce = 60.0;
    double maxMotorSpeed = 8.0;
    double motorSpeed = 0;   // target angular velocity (radians/s)
    bool motorEnabled = false;

    b2JointId b2jointId = {};
};

// ---------------------------------------------------------------------------
// Thruster  — a force applied each step
// ---------------------------------------------------------------------------
struct Thruster {
    Body* body = nullptr;
    Vec2 localOffset;
    Vec2 localDirection;
    double force = 0.0;
};

// ---------------------------------------------------------------------------
// Contact — mirror of b2ContactEvent hit info for the old resolve path.
// Filled by PhysicsWorld::step() so callers that inspect contacts still work.
// ---------------------------------------------------------------------------
struct Contact {
    Body* a = nullptr;
    Body* b = nullptr;
    Vec2 point;
    Vec2 normal;
    double depth = 0;
    double friction = 0.6;
    double restitution = 0.1;
};

// ---------------------------------------------------------------------------
// PhysicsWorld — owns the Box2D b2WorldId and forwards Bodies/Joints/Thrusters
// into it.  Public fields/methods mirror the old API 1-for-1.
// ---------------------------------------------------------------------------
class PhysicsWorld {
public:
    double gravityScale = -9.81;
    Vec2 gravity = Vec2(0, -9.81);
    double timeStep = 1.0 / 60.0;
    int velocityIterations = 8;
    int positionIterations = 3;

    std::vector<std::unique_ptr<Body>> bodies;
    std::vector<Joint> joints;
    std::vector<Thruster> thrusters;

    PhysicsWorld();
    ~PhysicsWorld();

    // No copy
    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    Body* addBody(std::unique_ptr<Body> body);
    void removeBody(Body* body);
    void addJoint(const Joint& joint);
    void addThruster(const Thruster& thruster);

    // Keep static/ground, drop everything else
    void clearDynamic();

    // Advance one timeStep (Box2D handles substeps/collision response itself)
    void step();

    // Direct access to the underlying Box2D world (only needed if callers
    // want raw b2* APIs).
    b2WorldId b2worldId() const { return _worldId; }

private:
    b2WorldId _worldId = {};
    bool _worldValid = false;
    uint32_t _nextBodyId = 0;

    // Rebuild filter category/mask from ownerId
    static b2Filter _makeFilter(const Body& b);

    // Create the Box2D shape for a body (Box or Circle).
    static b2ShapeId _attachShape(Body& b);

    // Update joint anchors / motor parameters in Box2D.
    void _createB2Joint(Joint& j);
    void _updateMotors();

    // Push pending thruster forces into Box2D.
    void _applyThrusters();

    // Pull positions/velocities back into Body fields after a step.
    void _pullAll();

    // Helpers for collision filtering callback
    static bool _shouldCollideCallback(b2ShapeId shapeA, b2ShapeId shapeB, void* context);
};

} // namespace mech
