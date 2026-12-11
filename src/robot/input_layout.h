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
constexpr double kInputVelScale = 0.2;  // m/s   -> ~[-1,1] for +-5 m/s
constexpr double kInputAngVelScale = 0.1;  // rad/s -> ~[-1,1] for +-10 rad/s
constexpr double kGroundProbeRange = 3.0;  // m: chest height probe range
constexpr double kInputAccelScale = 0.02;  // m/s^2 -> ~[-1,1] for +-50 m/s^2
constexpr double kCompassRange = 50.0;  // m
constexpr double kEnemyCompassRange = 20.0;  // m

// One network input. `index` refers to the robot's per-kind lists, which are
// built in design order and skip entries whose host part is missing (the same
// rule Robot::buildFromDesignOffset uses).
struct InputChannel {
    enum class Kind {
        JointAngle,  // hinge relative angle (b - a), wrapped, / pi
        JointSpeed,  // commanded motor speed / maxMotorSpeed
        BodyRelPosX,  // non-chest body position relative to chest, chest frame (m)
        BodyRelPosY,
        BodyRelAngle,  // non-chest body angle relative to chest, wrapped, / pi
        ChestSin,  // sin/cos of chest world angle (gravity direction)
        ChestCos,
        BodyVelX,  // body linear velocity in chest frame * kInputVelScale
        BodyVelY,
        BodyAngVel,  // body angular velocity * kInputAngVelScale
        ThrusterForce,  // force / maxForce, [0,1]
        Contact,  // contact sensor touching static geometry, 0/1
        RayProximity,  // ray sensor `index`, ray `sub`: 1 - hitDist/range, 0 = no hit
        GroundHeight,  // chest height above terrain / kGroundProbeRange, [0,1] (1 = nothing below in range)
        // --- Optional channels (only present when enabled in the design) ---
        JointLoad,  // motor torque/force / maxForce, [-1,1]
        ContactForce,  // sensor `index`: host ground normal force / robot weight, [0,1]
        ContactSlope,  // sensor `index`: surface slope under the host, [-1,1]
        BodyHeight,  // sensor `index`: host height above terrain / kGroundProbeRange, [0,1]
        AccelX,  // sensor `index`: host acceleration, chest frame * kInputAccelScale
        AccelY,
        RayHitObstacle,  // ray sensor `index`, ray `sub`: 1 if the hit is an obstacle
        RayHitFinish,  // ray sensor `index`, ray `sub`: 1 if the hit is past the finish line
        ScannerHeight,  // scanner `index`, probe `sub`: terrain height - host height, / range
        ClockSin,  // sin/cos(2*pi*clockHz*(sub+1)*t)
        ClockCos,
        Memory,  // memory cell `sub` (previous step's output)
        CompassSin,  // direction to the finish line in the chest frame
        CompassCos,
        CompassDist,  // distance to the finish / kCompassRange, clamped [0,1]
        Energy,  // energy / capacity, [0,1]
        // --- Controller extras (only in controller layouts, never in the robot layout) ---
        PeerSignal,  // subsystem `index` signal `sub` (previous step)
        PeerSkill,  // subsystem `index` runs skill `sub`, 0/1
        SkillActive,  // master: own skill `sub` is active, 0/1
        SkillTime,  // master: time since the last switch / holdTime, clamped [0,1]
        // --- Combat (optional robot channels; listed last so the kinds above keep their numbers) ---
        EnemySin,  // direction to the nearest enemy alive in the chest frame (0, 0 without one)
        EnemyCos,
        EnemyDist,  // its distance / kEnemyCompassRange, clamped [0,1] (1 without one)
        GunAim,  // gun (thruster `index`): an enemy is in its line of fire, 1 - distance / range
        RayHitEnemy,  // ray sensor `index`, ray `sub`: 1 if the hit is an enemy
    };
    Kind kind;
    int index = 0;
    int sub = 0;  // ray number within a ray sensor
    std::string name;
    int itemId = -1;  // id of the design item this channel reads (-1 = robot-wide)
};

// One network output, in buildOutputLayout() order.
struct OutputChannel {
    enum class Kind {
        JointDrive,  // joint `index`: speed (Speed), target (Servo), rest offset (Spring)
        ThrusterThrottle,  // thruster `index`: throttle (Continuous) or fire (Impulse)
        ThrusterGimbal,  // thruster `index`: nozzle angle / gimbalRange
        Grip,  // contact sensor `index`: grip strength / stick
        Memory,  // memory cell `index`
        ClockRate,  // clock rate multiplier in [0.5, 2]
        // --- Controller extras (only in controller layouts) ---
        Signal,  // own signal `index`, readable by peer subsystems
        SkillScore,  // master: score of skill `index` (highest runs)
    };
    Kind kind;
    int index = 0;
    std::string name;
    int itemId = -1;  // id of the design item this channel drives (-1 = robot-wide)
};
std::vector<OutputChannel> buildOutputLayout(const RobotDesign& design);

// Count of each per-kind list after skipping entries with missing host parts.
struct DesignIoCounts {
    int bodies = 0;
    int joints = 0;
    int thrusters = 0;
    int sensors = 0;
    int raySensors = 0;
    int scanners = 0;
};
DesignIoCounts designIoCounts(const RobotDesign& design);

// Ordered list of inputs for a design. Its size is the network input count.
std::vector<InputChannel> buildInputLayout(const RobotDesign& design);

}  // namespace mech
