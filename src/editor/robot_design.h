#pragma once
#include "mech_math.h"
#include <vector>
#include <string>
#include <cstdint>

namespace mech {

class PhysicsWorld;
class Robot;

inline Vec2 toLocalSpace(Vec2 worldDelta, double bodyAngle) {
    return worldDelta.unrotated(bodyAngle);
}

// Editable robot blueprint
struct DesignPart {
    int id = -1;
    enum Shape { Box, Circle } shape = Box;
    double width = 0.6;   // for Box
    double height = 0.4;
    double radius = 0.5;  // for Circle
    double mass = 1.0;
    double friction = 0.6;
    double restitution = 0.1;
    Vec2 pos = Vec2(0, 1);
    double angle = 0.0; // radians
    std::string name;

    bool contains(Vec2 worldPoint) const;
    Vec2 getSize() const { return Vec2(width, height); }
};

struct DesignJoint {
    int id = -1;
    int bodyA = -1;
    int bodyB = -1;
    Vec2 anchor = Vec2(0,0); // world anchor at creation
    Vec2 localAnchorA = Vec2(0,0);
    Vec2 localAnchorB = Vec2(0,0);
    bool hasLocalAnchors = false;
    double maxForce = 60.0;
    double maxMotorSpeed = 8.0;
    bool motorEnabled = true;
    double initialAngle = 0.0;
    // Angle limits (rad) relative to the design pose.
    bool limitEnabled = false;
    double lowerAngle = -1.2, upperAngle = 1.2;
};

struct DesignThruster {
    int id = -1;
    int body = -1;
    Vec2 localOffset = Vec2(0,0);
    Vec2 localDirection = Vec2(0,1);
    double maxForce = 12.0;
};

struct DesignSensor {
    int id = -1;
    int body = -1;        // host part id this sensor attaches to
    Vec2 localOffset = Vec2(0,0); // offset from host body center
    double radius = 0.25; // sensor circle radius
};

// Ray-cast "vision" sensor: a fan of `count` rays from a point on the host part.
// Each ray gives one network input: proximity = 1 - hitDistance/range
// (1 = touching, 0 = nothing within range). Rays see static terrain only.
struct DesignRaySensor {
    int id = -1;
    int body = -1;                 // host part id
    Vec2 localOffset = Vec2(0,0);  // origin, host-local
    double angle = -0.5;           // fan centre direction (rad, 0 = +x/forward, negative = down)
    double fov = 1.0;              // fan spread (rad); ignored when count == 1
    int count = 5;                 // number of rays (= network inputs)
    double range = 3.0;            // metres
    bool worldAligned = true;      // true: gimballed (angle is in world frame); false: rotates with host

    // World direction angle of ray i given the host's world angle.
    double rayAngle(int i, double hostAngle) const {
        double a = worldAligned ? angle : angle + hostAngle;
        if (count > 1) a += fov * ((double)i / (count - 1) - 0.5);
        return a;
    }
};

// Recompute a joint's per-body local anchors from its world anchor.
inline void refreshJointLocals(DesignJoint& j, const DesignPart* a, const DesignPart* b) {
    if (!a || !b) return;
    j.localAnchorA = toLocalSpace(j.anchor - a->pos, a->angle);
    j.localAnchorB = toLocalSpace(j.anchor - b->pos, b->angle);
    j.hasLocalAnchors = true;
}

class RobotDesign {
public:
    std::vector<DesignPart> parts;
    std::vector<DesignJoint> joints;
    std::vector<DesignThruster> thrusters;
    std::vector<DesignSensor> sensors;
    std::vector<DesignRaySensor> raySensors;

    int nextPartId = 0;
    int nextJointId = 0;
    int nextThrusterId = 0;
    int nextSensorId = 0;
    int nextRaySensorId = 0;

    std::string name = "CustomRobot";
    Vec2 gravity = Vec2(0, -9.81);
    // Parts of the same robot collide with each other (hinged pairs excepted).
    bool selfCollision = false;

    RobotDesign() { buildDefault(); }

    void clear();
    void buildDefault();

    // Part operations
    int addBox(Vec2 pos, double w=0.6, double h=0.4, double mass=1.0);
    int addCircle(Vec2 pos, double r=0.5, double mass=1.0);
    bool removePart(int id);
    DesignPart* findPart(int id);
    const DesignPart* findPart(int id) const;
    DesignPart* findPartByIndex(size_t idx) { return idx < parts.size() ? &parts[idx] : nullptr; }

    // Joint operations
    int addJoint(int bodyA, int bodyB, Vec2 anchor);
    bool removeJoint(int id);
    DesignJoint* findJoint(int id);
    const DesignJoint* findJoint(int id) const;

    // Thruster operations
    int addThruster(int bodyId, Vec2 localOffset, Vec2 localDir);
    bool removeThruster(int id);
    DesignThruster* findThruster(int id);
    const DesignThruster* findThruster(int id) const;

    // Sensor operations
    int addSensor(int bodyId, Vec2 localOffset, double radius);
    bool removeSensor(int id);
    DesignSensor* findSensor(int id);
    const DesignSensor* findSensor(int id) const;

    // Axis-aligned bounds of all parts; false if there are none.
    bool bounds(Vec2& mn, Vec2& mx) const;

    // Ray sensor operations
    int addRaySensor(int bodyId, Vec2 localOffset);
    bool removeRaySensor(int id);
    DesignRaySensor* findRaySensor(int id);
    const DesignRaySensor* findRaySensor(int id) const;
    int pickRaySensor(Vec2 worldPos, double radius=0.3) const;

    // Helpers
    int inputCountNeeded() const; // size of buildInputLayout(*this) (robot/input_layout.h)
    int outputCountNeeded() const;

    // Serialization
    bool saveToFile(const std::string& path) const;
    bool loadFromFile(const std::string& path);

    // Geometry helpers
    int pickPart(Vec2 worldPos, double tolerance=0.15) const;
    int pickJoint(Vec2 worldPos, double radius=0.25) const;
    int pickThruster(Vec2 worldPos, double radius=0.3) const;
    int pickSensor(Vec2 worldPos, double radius=0.3) const;

    std::string toJsonString() const;
    bool fromJsonString(const std::string& json);

private:
    void recomputeLocalAnchors(DesignJoint& j);
};

} // namespace mech
