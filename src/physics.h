#pragma once

#include "mech_math.h"
#include <box2d/box2d.h>
#include <vector>
#include <memory>
#include <cstdint>

namespace mech {

struct Body;
struct Joint;
struct Thruster;

using BodyId = uint32_t;

// ---------------------------------------------------------------------------
// Body — thin Box2D wrapper.
// ---------------------------------------------------------------------------
struct Body {
    enum ShapeType { Circle, Box };
    ShapeType shape = Circle;
    double radius = 0.5;
    double width = 1.0;
    double height = 1.0;

    double mass = 1.0, invMass = 1.0;
    double inertia = 1.0, invInertia = 1.0;

    Vec2 position, velocity;
    double angle = 0.0, angularVelocity = 0.0;

    Vec2 forceAccum;
    double torqueAccum = 0.0;

    double restitution = 0.1, friction = 0.6;
    bool isStatic = false, sleeping = false;
    uint32_t id = 0;
    int ownerId = -1; // -1 = ground/static; robots with ownerId != -1 don't collide
    bool isTrigger = false, intersecting = false;

    b2BodyId b2bodyId = {};
    b2ShapeId b2shapeId = {};

    explicit Body(double m = 1.0) { setMass(m); }

    void setMass(double m) {
        mass = m;
        invMass = m > 0.0 ? 1.0 / m : 0.0;
        const double I = (shape == Circle) ? 0.5 * mass * radius * radius
                                           : (1.0 / 12.0) * mass * (width * width + height * height);
        inertia = I;
        invInertia = I > 0.0 ? 1.0 / I : 0.0;
    }

    void _pullFromB2();
    void _pushToB2();

    Vec2 getWorldPoint(const Vec2& localPoint) const;
    Vec2 getWorldVector(const Vec2& localVector) const;
    void applyForce(const Vec2& f, const Vec2& worldPoint);
    void applyImpulse(const Vec2& j, const Vec2& worldPoint);
};

// ---------------------------------------------------------------------------
// Joint — revolute with motor
// ---------------------------------------------------------------------------
struct Joint {
    enum Type { Hinge };
    Type type = Hinge;
    Body* a = nullptr;
    Body* b = nullptr;
    Vec2 anchor, localAnchorA, localAnchorB;
    bool hasLocalAnchors = false;
    double maxForce = 60.0, maxMotorSpeed = 8.0, motorSpeed = 0.0;
    bool motorEnabled = false;
    b2JointId b2jointId = {};
};

// ---------------------------------------------------------------------------
// Thruster — force applied each step
// ---------------------------------------------------------------------------
struct Thruster {
    Body* body = nullptr;
    Vec2 localOffset, localDirection;
    double force = 0.0;
};

// ---------------------------------------------------------------------------
// Contact — filled by PhysicsWorld::step() for callers that inspect contacts.
// ---------------------------------------------------------------------------
struct Contact {
    Body *a = nullptr, *b = nullptr;
    Vec2 point, normal;
    double depth = 0.0, friction = 0.6, restitution = 0.1;
};

// ---------------------------------------------------------------------------
// PhysicsWorld — owns the Box2D world and forwards Bodies/Joints/Thrusters.
// ---------------------------------------------------------------------------
class PhysicsWorld {
public:
    Vec2 gravity = Vec2(0, -9.81);
    double timeStep = 1.0 / 60.0;
    // Legacy iteration counts (Box2D 3.x uses sub-step count in step() instead).
    int velocityIterations = 8, positionIterations = 3;

    std::vector<std::unique_ptr<Body>> bodies;
    std::vector<Joint> joints;
    std::vector<Thruster> thrusters;

    PhysicsWorld();
    ~PhysicsWorld();
    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    Body* addBody(std::unique_ptr<Body> body);
    void removeBody(Body* body);
    void addJoint(const Joint& joint);
    void addThruster(const Thruster& thruster);
    void clearDynamic();
    void step();

    b2WorldId b2worldId() const { return _worldId; }

private:
    b2WorldId _worldId = {};
    bool _worldValid = false;
    uint32_t _nextBodyId = 0;

    static b2Filter _makeFilter();
    static b2ShapeId _attachShape(Body& b);
    void _createB2Joint(Joint& j);
    void _updateMotors();
    void _applyThrusters();
    void _pullAll();
    static bool _shouldCollideCallback(b2ShapeId shapeA, b2ShapeId shapeB, void* context);
};

} // namespace mech
