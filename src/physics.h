#pragma once

#include "mech_math.h"
#include <vector>
#include <memory>
#include <cstdint>

namespace mech {

struct Body;

struct Contact {
    Body* a = nullptr;
    Body* b = nullptr;
    Vec2 point;       // world space contact point
    Vec2 normal;      // normal from a to b
    double depth = 0; // penetration depth
    double friction = 0.6;
    double restitution = 0.1;
};

struct Joint {
    enum Type { Hinge };
    Type type = Hinge;
    Body* a = nullptr;
    Body* b = nullptr;
    Vec2 anchor;           // world space anchor (kept for compat / debugging)
    Vec2 localAnchorA;     // anchor in A's local space
    Vec2 localAnchorB;     // anchor in B's local space
    bool hasLocalAnchors = false;
    double maxForce = 60.0;  // motor torque budget — limits angular acceleration
    double maxMotorSpeed = 8.0; // hard ceiling on angular velocity for motor-driven bodies
    double motorSpeed = 0;   // target angular velocity
    bool motorEnabled = false;
};

struct Thruster {
    Body* body = nullptr;
    Vec2 localOffset;      // offset from body center
    Vec2 localDirection;   // direction of thrust in local space
    double force = 0.0;    // current thrust force magnitude
};

struct Body {
    enum ShapeType { Circle, Box };
    ShapeType shape = Circle;
    double radius = 0.5;      // for circle
    double width = 1.0;       // for box
    double height = 1.0;      // for box
    double mass = 1.0;
    double invMass = 1.0;
    double inertia = 1.0;
    double invInertia = 1.0;

    Vec2 position;
    Vec2 velocity;
    double angle = 0.0;
    double angularVelocity = 0.0;

    Vec2 forceAccum;
    double torqueAccum = 0.0;

    double restitution = 0.1;
    double friction = 0.6;

    bool isStatic = false;
    bool sleeping = false;

    uint32_t id = 0;

    // collision filtering: robots with same or different ownerId should not collide
    // -1 = static/ground (collides with everything), >=0 = robot index
    int ownerId = -1;

    // tag for sensor/trigger
    bool isTrigger = false;

    // sensor state
    bool intersecting = false;

    Body(double m = 1.0) {
        setMass(m);
    }

    void setMass(double m) {
        mass = m;
        invMass = m > 0.0 ? 1.0 / m : 0.0;
        // approximate inertia based on shape
        double I;
        if (shape == Circle)
            I = 0.5 * mass * radius * radius;
        else
            I = (1.0/12.0) * mass * (width*width + height*height);
        inertia = I;
        invInertia = I > 0.0 ? 1.0 / I : 0.0;
    }

    Vec2 getWorldPoint(const Vec2& localPoint) const {
        Mat3 rot = Mat3::rotation(angle);
        Mat3 trans = Mat3::translation(position.x, position.y);
        Mat3 world = trans * rot;
        return world.transformPoint(localPoint);
    }

    Vec2 getWorldVector(const Vec2& localVector) const {
        Mat3 rot = Mat3::rotation(angle);
        return rot.transformVector(localVector);
    }

    void applyForce(const Vec2& f, const Vec2& worldPoint) {
        forceAccum += f;
        Vec2 r = worldPoint - position;
        torqueAccum += Vec2::cross(r, f);
    }

    void applyImpulse(const Vec2& j, const Vec2& worldPoint) {
        velocity += j * invMass;
        Vec2 r = worldPoint - position;
        angularVelocity += invInertia * Vec2::cross(r, j);
    }
};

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

    PhysicsWorld() = default;

    Body* addBody(std::unique_ptr<Body> body);
    void removeBody(Body* body);

    void addJoint(const Joint& joint);
    void addThruster(const Thruster& thruster);

    // remove all non-static bodies, joints and thrusters but keep the static ground
    void clearDynamic();

    // step the simulation
    void step();

private:
    std::vector<Contact> detectCollisions();
    void resolveContacts(std::vector<Contact>& contacts);
    void applyJoints();
    void applyThrusters();
    void integrate(double dt);
};

} // namespace mech
