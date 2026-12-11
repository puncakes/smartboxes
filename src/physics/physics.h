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
//   - private group (Body::privateSlot >= 0): a robot and the level props that are its own (crates,
//     platforms, doors). They share one slot bit: the props collide with static geometry, with
//     that robot and with each other, and with nothing of any other robot in the world. Robots in
//     a world either all have a private group or none has (it follows from the terrain).
static constexpr uint64_t kCatStatic = 1ull << 0;
static constexpr uint64_t kCatRobot = 1ull << 1;
static constexpr uint64_t kCatSensor = 1ull << 2;
static constexpr uint64_t kCatRay = 1ull << 3;  // query category used by ray casts
static constexpr int kFirstSlotBit = 4;  // per-robot self-collision bits start here
static constexpr int kMaxCollisionSlots = 64 - kFirstSlotBit;

// Closest hit of a ray cast. fraction is in [0,1] of the cast translation.
struct RayHit {
    bool hit = false;
    double fraction = 1.0;
    Vec2 point, normal;
    bool obstacle = false;  // hit a Body (terrain obstacle, level prop) rather than a terrain chain
    const struct Body* body = nullptr;  // that Body
};

// Summary of a body's touches with static geometry (from Box2D contact data).
struct GroundContact {
    bool touching = false;
    double normalImpulse = 0.0;  // summed over manifold points (N*s per step)
    Vec2 normal = Vec2(0, 1);  // average surface normal, pointing out of the ground
    Vec2 point;  // a contact point (world)
    b2BodyId ground = {};  // static body touched
};

// ---------------------------------------------------------------------------
// Body — thin Box2D wrapper.
// ---------------------------------------------------------------------------
struct Body {
    // Capsule: width = full length, height = diameter (along local x).
    // Polygon: convex `verts` (local).
    enum ShapeType { Circle, Box, Capsule, Polygon };
    ShapeType shape = Circle;
    double radius = 0.5;
    double width = 1.0;
    double height = 1.0;
    std::vector<Vec2> verts;

    double mass = 1.0, invMass = 1.0;
    double inertia = 1.0, invInertia = 1.0;

    Vec2 position, velocity;
    double angle = 0.0, angularVelocity = 0.0;

    Vec2 forceAccum;
    double torqueAccum = 0.0;

    double restitution = 0.1, friction = 0.6;
    bool isStatic = false, sleeping = false;
    uint32_t id = 0;
    int ownerId = -1;  // -1 = ground/static; robots with ownerId != -1 don't collide (set before addBody)
    // Robot parts: >= 0 enables collision with the robot's own other parts.
    // Each robot in a world needs a distinct slot (< kMaxCollisionSlots).
    int collisionSlot = -1;
    // >= 0: member of that private group (a robot with level props, its sensors, the props).
    // Same numbering and range as collisionSlot; kMaxCollisionSlots or more = a robot in a world
    // with props that has no slot of its own (it touches static geometry only). Set before addBody.
    int privateSlot = -1;
    bool isProp = false;  // level prop of the private group: ground to its robot, invisible to the others
    bool isKinematic = false;  // moved by setLinearVelocity() only (platforms, doors); set before addBody
    bool isSensor = false;  // contact sensor: reports overlap, exerts no physical response
    bool touching = false;  // sensor currently overlaps the ground (only meaningful for sensors)
    int touchCount = 0;  // number of shapes the sensor overlaps
    int groundContacts = 0;  // robot parts: static shapes currently touching

    b2BodyId b2bodyId = {};
    b2ShapeId b2shapeId = {};

    explicit Body(double m = 1.0) { setMass(m); }

    double area() const;

    void setMass(double m) {
        mass = m;
        invMass = m > 0.0 ? 1.0 / m : 0.0;
        // Approximate for capsule/polygon (Box2D computes the real inertia).
        const double I =
            (shape == Circle) ? 0.5 * mass * radius * radius : (1.0 / 12.0) * mass * (width * width + height * height);
        inertia = I;
        invInertia = I > 0.0 ? 1.0 / I : 0.0;
    }

    void _pullFromB2();
    void _pushToB2();

    Vec2 getWorldPoint(const Vec2& localPoint) const;
    Vec2 getWorldVector(const Vec2& localVector) const;
    void applyForce(const Vec2& f, const Vec2& worldPoint);
    void applyImpulse(const Vec2& j, const Vec2& worldPoint);
    void setLinearVelocity(const Vec2& v);  // kinematic bodies: how they are moved
    void setTransform(const Vec2& pos, double ang);  // teleport, at rest
    // Off: the body leaves the simulation (no collisions, no motion) but keeps its place in the world.
    void setEnabled(bool on);
    bool enabled() const;
};

// ---------------------------------------------------------------------------
// Joint — revolute (Hinge), prismatic (Piston), wheel, or weld (runtime grip).
// ---------------------------------------------------------------------------
struct Joint {
    enum Type { Hinge, Piston, Wheel, Weld };
    Type type = Hinge;
    Body* a = nullptr;
    Body* b = nullptr;
    // Weld to static ground: b == nullptr and groundBody is used instead.
    b2BodyId groundBody = {};
    Vec2 anchor, localAnchorA, localAnchorB;
    bool hasLocalAnchors = false;
    double maxForce = 60.0, maxMotorSpeed = 8.0, motorSpeed = 0.0;
    bool motorEnabled = false;
    // Angle limits relative to the pose at creation (b->angle - a->angle then).
    bool enableLimit = false;
    double lowerAngle = -1.0, upperAngle = 1.0;
    // Piston / Wheel: axis in A's frame (rad) and translation limits (m).
    double axisAngle = M_PI / 2;
    double lowerTranslation = -0.2, upperTranslation = 0.2;
    // Spring (hinge/piston: towards springTarget; wheel: suspension).
    bool springEnabled = false;
    double springHz = 4.0, springDamping = 0.7;
    double springTarget = 0.0;  // rad (hinge, relative to rest pose) or m (piston)
    double restAngle = 0.0;  // b->angle - a->angle at creation (set by addJoint)
    bool broken = false;  // destroyed at runtime (break force / grip release)
    b2JointId b2jointId = {};

    bool active() const;
    // Joint position: hinge/wheel relative angle (rad, wrapped), piston translation (m).
    double position() const;
    double speed() const;  // rad/s or m/s
    double motorLoad() const;  // current motor torque/force
    double reactionForce() const;  // |constraint force| (N)
};

// ---------------------------------------------------------------------------
// Thruster — force applied each step
// ---------------------------------------------------------------------------
struct Thruster {
    Body* body = nullptr;
    Vec2 localOffset, localDirection;
    double force = 0.0;
    double maxForce = 12.0;
    double angleOffset = 0.0;  // gimbal steering (rad), applied to localDirection
    bool impulseMode = false;  // force is display-only; the robot applies impulses itself
    Vec2 worldDirection() const;  // nozzle direction including the gimbal offset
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

    // Box2D worlds alive in the process (Box2D allows B2_MAX_WORLDS = 128).
    static int liveCount();
    static constexpr int kMaxLive = 128;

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
    // Returns the index into `joints`.
    size_t addJoint(const Joint& joint);
    // Destroy the Box2D joint but keep the entry (indices stay valid).
    void breakJoint(size_t index);
    // (Re)create a broken/inactive joint entry, e.g. a grip weld with new anchors.
    void reviveJoint(size_t index);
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
    // population members and must stay invisible. A robot with a private group passes
    // privateRayMask(slot) to see its own props too. Read-only; safe to call from
    // the thread that owns this world between steps.
    static uint64_t privateRayMask(int privateSlot) {
        return privateSlot >= 0 && privateSlot < kMaxCollisionSlots ? kCatStatic | (1ull << (kFirstSlotBit + privateSlot))
                                                                    : kCatStatic;
    }
    RayHit rayCast(Vec2 origin, Vec2 translation, uint64_t mask = kCatStatic) const;
    // Touches between `body` and static geometry (or a prop of its private group) this step.
    GroundContact groundContact(const Body& body) const;

    b2WorldId b2worldId() const { return _worldId; }

private:
    b2WorldId _worldId = {};
    bool _worldValid = false;
    uint32_t _nextBodyId = 0;
    std::vector<b2BodyId> _chainBodies;  // static bodies holding terrain chains

    static b2ShapeId _attachShape(Body& b);
    void _createB2Joint(Joint& j);
    void _updateMotors();
    void _applyThrusters();
    void _pullAll();
    void _processSensorEvents();
    void _processContactEvents();
};

}  // namespace mech
