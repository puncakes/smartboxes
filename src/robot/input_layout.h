#pragma once

#include <string>
#include <vector>

namespace mech {

class RobotDesign;

// Version of the network input layout. Networks store the layout they were
// trained with ("inputLayout" in neuralmech-network JSON); a mismatch means the
// inputs have different meaning even if the counts agree.
//   v1 (implicit, legacy): absolute world positions/angles/velocities, unscaled.
//   v2: egocentric (chest frame), normalized to roughly [-1,1].
constexpr int kInputLayoutVersion = 2;

// Normalization constants for v2 inputs.
constexpr double kInputVelScale    = 0.2;  // m/s   -> ~[-1,1] for +-5 m/s
constexpr double kInputAngVelScale = 0.1;  // rad/s -> ~[-1,1] for +-10 rad/s
constexpr double kGroundProbeRange = 3.0;  // m: chest height probe range

// One network input. `index` refers to the robot's per-kind lists, which are
// built in design order and skip entries whose host part is missing (the same
// rule Robot::buildFromDesignOffset uses).
struct InputChannel {
    enum class Kind {
        JointAngle,     // hinge relative angle (b - a), wrapped, / pi
        JointSpeed,     // commanded motor speed / maxMotorSpeed
        BodyRelPosX,    // non-chest body position relative to chest, chest frame (m)
        BodyRelPosY,
        BodyRelAngle,   // non-chest body angle relative to chest, wrapped, / pi
        ChestSin,       // sin/cos of chest world angle (gravity direction)
        ChestCos,
        BodyVelX,       // body linear velocity in chest frame * kInputVelScale
        BodyVelY,
        BodyAngVel,     // body angular velocity * kInputAngVelScale
        ThrusterForce,  // force / maxForce, [0,1]
        Contact,        // contact sensor touching static geometry, 0/1
        RayProximity,   // ray sensor `index`, ray `sub`: 1 - hitDist/range, 0 = no hit
        GroundHeight,   // chest height above terrain / kGroundProbeRange, [0,1] (1 = nothing below in range)
    };
    Kind kind;
    int index = 0;
    int sub = 0;       // ray number within a ray sensor
    std::string name;
};

// Count of each per-kind list after skipping entries with missing host parts.
struct DesignIoCounts {
    int bodies = 0;
    int joints = 0;
    int thrusters = 0;
    int sensors = 0;
    int raySensors = 0;
};
DesignIoCounts designIoCounts(const RobotDesign& design);

// Ordered list of inputs for a design. Its size is the network input count.
std::vector<InputChannel> buildInputLayout(const RobotDesign& design);

} // namespace mech
