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

// Collision categories (see makeFilterFor in physics.cpp).
//   - static/ground (ownerId == -1): collides with everything
//   - robot parts   (ownerId != -1): collide with everything except other robot parts
//   - sensors: no physical response; they only detect static/ground shapes
static constexpr uint64_t kCatStatic = 1ull << 0;
static constexpr uint64_t kCatRobot  = 1ull << 1;
static constexpr uint64_t kCatSensor = 1ull << 2;
static constexpr uint64_t kCatRay    = 1ull << 3; // query category used by ray casts
static constexpr int kFirstSlotBit = 4;            // per-robot self-collision bits start here
static constexpr int kMaxCollisionSlots = 64 - kFirstSlotBit;

// Closest hit of a ray cast. fraction is in [0,1] of the cast translation.
struct RayHit {
    bool hit = false;
    double fraction = 1.0;
    Vec2 point, normal;
};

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
    int ownerId = -1; // -1 = ground/static; robots with ownerId != -1 don't collide (set before addBody)
    // Robot parts: >= 0 enables collision with the robot's own other parts.
    // Each robot in a world needs a distinct slot (< kMaxCollisionSlots).
    int collisionSlot = -1;
    bool isSensor = false; // contact sensor: reports overlap, exerts no physical response
    bool touching = false; // sensor currently overlaps the ground (only meaningful for sensors)
    int touchCount = 0;    // number of shapes the sensor overlaps
    int groundContacts = 0; // robot parts: static shapes currently touching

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
    // Angle limits relative to the pose at creation (b->angle - a->angle then).
    bool enableLimit = false;
    double lowerAngle = -1.0, upperAngle = 1.0;
    b2JointId b2jointId = {};
};

// ---------------------------------------------------------------------------
// Thruster — force applied each step
// ---------------------------------------------------------------------------
struct Thruster {
    Body* body = nullptr;
    Vec2 localOffset, localDirection;
    double force = 0.0;
    double maxForce = 12.0;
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

    // workerCount: threads Box2D may use inside step() (its internal scheduler).
    explicit PhysicsWorld(int workerCount = 1);
    ~PhysicsWorld();
    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    Body* addBody(std::unique_ptr<Body> body);
    void removeBody(Body* body);
    void addJoint(const Joint& joint);
    void addThruster(const Thruster& thruster);
    void clearDynamic();
    // Removes all static geometry (static Bodies and chains).
    void clearStatic();
    // Static one-sided ground polyline. `points` run left to right with solid
    // below the line (reversed for Box2D's right-hand normal). Category kCatStatic,
    // sensor events enabled so contact sensors detect it.
    void addStaticChain(const std::vector<Vec2>& points, double friction);
    void step();

    // Closest hit along origin -> origin + translation against shapes in `mask`.
    // Default mask is static geometry only: robots sharing a world are other
    // population members and must stay invisible. Read-only; safe to call from
    // the thread that owns this world between steps.
    RayHit rayCast(Vec2 origin, Vec2 translation, uint64_t mask = kCatStatic) const;

    b2WorldId b2worldId() const { return _worldId; }

private:
    b2WorldId _worldId = {};
    bool _worldValid = false;
    uint32_t _nextBodyId = 0;
    std::vector<b2BodyId> _chainBodies; // static bodies holding terrain chains

    static b2ShapeId _attachShape(Body& b);
    void _createB2Joint(Joint& j);
    void _updateMotors();
    void _applyThrusters();
    void _pullAll();
    void _processSensorEvents();
    void _processContactEvents();
};

} // namespace mech
