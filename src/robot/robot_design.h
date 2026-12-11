#pragma once
#include "mech_math.h"
#include <vector>
#include <string>
#include <cstdint>
#include <iosfwd>

namespace mech {

class PhysicsWorld;
class Robot;

inline Vec2 toLocalSpace(Vec2 worldDelta, double bodyAngle) {
    return worldDelta.unrotated(bodyAngle);
}

// Editable robot blueprint
// Material presets fill friction/restitution (and a density hint for "auto mass").
// Editing friction or restitution by hand switches a part to Custom.
enum class PartMaterial { Custom, Rubber, Metal, Wood, Ice };
constexpr int kPartMaterialCount = 5;
const char* partMaterialName(PartMaterial m);
PartMaterial partMaterialFromName(const std::string& s);
// Friction, restitution and density (kg/m^2) of a preset (Custom returns false).
bool partMaterialValues(PartMaterial m, double& friction, double& restitution, double& density);

constexpr double kPartHpBase = 20.0, kPartHpPerKg = 20.0;  // automatic part hit points

struct DesignPart {
    int id = -1;
    // Capsule: width = full length (caps included), height = diameter.
    // Polygon: convex, `verts` in part-local coordinates (3..8 points).
    enum Shape { Box, Circle, Capsule, Polygon } shape = Box;
    double width = 0.6;  // for Box / Capsule
    double height = 0.4;
    double radius = 0.5;  // for Circle
    double mass = 1.0;
    double friction = 0.6;
    double restitution = 0.1;
    Vec2 pos = Vec2(0, 1);
    double angle = 0.0;  // radians
    std::string name;
    PartMaterial material = PartMaterial::Custom;
    std::vector<Vec2> verts;  // Polygon only
    // Hit points on levels with enemies; 0 = automatic from the mass (see hitPoints()). A part at 0
    // falls off (its joints break); the chest (parts[0]) at 0 loses the level.
    double hp = 0.0;
    double hitPoints() const { return hp > 0.0 ? hp : kPartHpBase + kPartHpPerKg * mass; }
    // Looks only (never physics, layouts or hashes). `art`: sprite gfx/parts/<art>.png stretched over the
    // shape's box (artSize()); "" = the flat shape. `sockets`: part-local points where catalog parts
    // snap on (see robot/part_catalog.h). Both are written to the design JSON only when set.
    std::string art;
    std::vector<Vec2> sockets;
    Vec2 artSize() const { return shape == Circle ? Vec2(2.0 * radius, 2.0 * radius) : Vec2(width, height); }

    bool contains(Vec2 worldPoint) const;

    double area() const;
    // Radius of the smallest circle around pos containing the shape.
    double boundRadius() const;
    // Axis-aligned half-extents of the rotated shape.
    Vec2 halfExtents() const;
    // Regular polygon with `sides` corners fitted to width x height.
    void makeRegularPolygon(int sides);
    void cycleShape();  // Box -> Circle -> Capsule -> Polygon -> Box, keeping roughly the same size
    // Polygon: replace verts by their convex hull (<= 8 points, counter-clockwise)
    // and set width/height to the symmetric bounds 2*max|x|, 2*max|y|.
    void normalizePolygon();
    Vec2 getSize() const { return Vec2(width, height); }
};

struct DesignJoint {
    // Hinge: revolute. Piston: B slides along `axisAngle` (A-local) without rotating.
    // Wheel: B spins freely and rides a suspension along `axisAngle`.
    enum class Type { Hinge, Piston, Wheel };
    // Speed: output = motor speed. Servo: output = target position (P controller).
    // Spring: spring-damper; the output shifts its rest position (wheel: the
    //         spring is the suspension and the output drives the motor if enabled).
    // Passive: spring only (if springHz > 0), no motor, no network output.
    enum class Control { Speed, Servo, Spring, Passive };
    int id = -1;
    Type type = Type::Hinge;
    Control control = Control::Speed;
    int bodyA = -1;
    int bodyB = -1;
    Vec2 anchor = Vec2(0, 0);  // world anchor at creation
    Vec2 localAnchorA = Vec2(0, 0);
    Vec2 localAnchorB = Vec2(0, 0);
    bool hasLocalAnchors = false;
    double maxForce = 60.0;
    double maxMotorSpeed = 8.0;
    bool motorEnabled = true;
    double initialAngle = 0.0;
    // Angle limits (rad) relative to the design pose.
    bool limitEnabled = false;
    double lowerAngle = -1.2, upperAngle = 1.2;
    // Piston / Wheel
    double axisAngle = M_PI / 2;  // slide axis in A's frame (rad), default up
    double lowerTranslation = -0.2, upperTranslation = 0.2;  // piston stroke / wheel travel (m)
    // Servo gain: motor speed = servoGain * error (clamped to maxMotorSpeed).
    double servoGain = 10.0;
    // Spring (Spring mode, and wheel suspension).
    double springHz = 4.0, springDamping = 0.7;
    // Joint snaps when its reaction force exceeds this (N). 0 = unbreakable.
    double breakForce = 0.0;
    // Extra input: motor torque/force as a fraction of maxForce.
    bool senseLoad = false;

    bool hasOutput() const { return control != Control::Passive; }
    // Whether the Box2D motor runs. Speed keeps the legacy "enabled" flag.
    bool physicalMotor() const {
        switch (control) {
            case Control::Speed: return motorEnabled;
            case Control::Servo: return true;
            case Control::Spring: return type == Type::Wheel && motorEnabled;
            default: return false;
        }
    }
};
const char* jointTypeName(DesignJoint::Type t);
const char* jointControlName(DesignJoint::Control c);

struct DesignThruster {
    int id = -1;
    int body = -1;
    Vec2 localOffset = Vec2(0, 0);
    Vec2 localDirection = Vec2(0, 1);
    double maxForce = 12.0;
    // Continuous: output = throttle. Impulse: output > 0 fires `impulse` (N*s)
    // once, then waits `cooldown` seconds (a jump actuator).
    // Gun: output > 0 fires one shot along the nozzle (a ray: the first enemy on it within `range`
    // takes `damage`, terrain stops it), kicks the part back with `impulse`, then waits `cooldown`.
    enum class Mode { Continuous, Impulse, Gun };
    Mode mode = Mode::Continuous;
    double impulse = 4.0;
    double cooldown = 1.0;
    double damage = 10.0;  // Gun: hit points per shot
    double range = 8.0;  // Gun: metres
    bool fires() const { return mode != Mode::Continuous; }  // impulse or gun: fire + cooldown
    // Gimbal: extra output steers the nozzle +-gimbalRange (rad). 0 = fixed.
    double gimbalRange = 0.0;
};

struct DesignSensor {
    int id = -1;
    int body = -1;  // host part id this sensor attaches to
    Vec2 localOffset = Vec2(0, 0);  // offset from host body center
    double radius = 0.25;  // sensor circle radius
    // Extra inputs (each adds one or two network inputs).
    bool senseForce = false;  // host's ground contact force / robot weight, [0,1]
    bool senseSlope = false;  // slope of the surface the host touches, [-1,1]
    bool senseHeight = false;  // host height above terrain / kGroundProbeRange, [0,1]
    bool senseAccel = false;  // host acceleration (x, y) in the chest frame (2 inputs)
    // Grip actuator on the host part (adds one output).
    //   Friction: host friction = lerp(gripMinFriction, gripMaxFriction, output).
    //   Sticky: output > 0 while touching ground welds the host to it; the weld
    //           breaks above gripMaxForce (N).
    enum class Grip { None, Friction, Sticky };
    Grip grip = Grip::None;
    double gripMinFriction = 0.05, gripMaxFriction = 1.5;
    double gripMaxForce = 80.0;

    int extraInputs() const {
        return (senseForce ? 1 : 0) + (senseSlope ? 1 : 0) + (senseHeight ? 1 : 0) + (senseAccel ? 2 : 0);
    }
};

// Ray-cast "vision" sensor: a fan of `count` rays from a point on the host part.
// Each ray gives one network input: proximity = 1 - hitDistance/range
// (1 = touching, 0 = nothing within range). Rays see static terrain only.
struct DesignRaySensor {
    int id = -1;
    int body = -1;  // host part id
    Vec2 localOffset = Vec2(0, 0);  // origin, host-local
    double angle = -0.5;  // fan centre direction (rad, 0 = +x/forward, negative = down)
    double fov = 1.0;  // fan spread (rad); ignored when count == 1
    int count = 5;  // number of rays (= network inputs)
    double range = 3.0;  // metres
    bool worldAligned = true;  // true: gimballed (angle is in world frame); false: rotates with host
    // Two extra inputs per ray: hit is an obstacle / hit is past the finish line.
    bool senseHitType = false;
    // The rays also stop at enemies, plus one extra input per ray: the hit is an enemy.
    bool senseEnemy = false;

    // World direction angle of ray i given the host's world angle.
    double rayAngle(int i, double hostAngle) const {
        double a = worldAligned ? angle : angle + hostAngle;
        if (count > 1) a += fov * ((double)i / (count - 1) - 0.5);
        return a;
    }
};

// Terrain scanner: `count` vertical probes spaced `spacing` apart, starting
// `startAhead` in front of the host (world x). Each probe reports the terrain
// height relative to the host, / range, in [-1,1] (-1 = nothing within range).
struct DesignScanner {
    int id = -1;
    int body = -1;
    Vec2 localOffset = Vec2(0, 0);
    int count = 5;
    double spacing = 0.4;
    double startAhead = 0.3;
    double range = 2.0;  // probes look from host y + range down to host y - range
};

// Robot-wide network extras. All off by default (layout unchanged).
struct BrainConfig {
    int clockCount = 0;  // sin/cos pairs at clockHz * (1..count)
    double clockHz = 1.0;
    bool clockEvolve = false;  // extra output scales the clock rate in [0.5, 2]
    int memoryCells = 0;  // outputs fed back as inputs next step
    bool goalCompass = false;  // sin/cos to the finish line + distance
    bool enemyCompass = false;  // sin/cos to the nearest enemy alive + distance (0, 0, 1 without one)
    bool energyEnabled = false;
    double energyCapacity = 200.0;  // J
    double energyRegen = 5.0;  // J/s
    double thrusterEnergy = 1.0;  // J per N*s of thrust
};

// ---- Controllers: subsystems, skill libraries, master networks ----
// Kinds of design items a subsystem can own.
enum class DesignItemKind { Part, Joint, Thruster, Sensor, RaySensor, Scanner };
constexpr int kDesignItemKindCount = 6;

// What one network slot (a skill, or a subsystem's single / master network)
// trains with, when it differs from the design. Empty = the design's.
struct SlotSetup {
    // Course (empty both = the design's terrain): a terrain file (resolved path;
    // stored relative) or a generator spec (formatGeneratorSpec).
    std::string terrain;
    std::string terrainGen;
    bool terrainFlip = false;  // mirror that course (finish on the other side)
    // Own training parameters: trainingParamsToJson() object plus "gravityY".
    std::string trainingJson;

    bool ownTerrain() const { return !terrain.empty() || !terrainGen.empty(); }
    bool empty() const { return !ownTerrain() && !terrainFlip && trainingJson.empty(); }
};

// One entry of a skill library: a network trained on its subsystem's layout.
struct DesignSkill {
    std::string name;
    std::string network;  // neuralmech-network file (resolved path; stored relative)
    std::string fitnessJson;  // optional embedded FitnessConfig used to train this skill
    SlotSetup setup;  // course + training parameters of this skill
};

// A group of design items with its own controller. The implicit main
// subsystem (id 0) owns every item no other subsystem claims.
//   Single:   one network drives the subsystem's outputs.
//   Switched: a master network scores the skills; the best one (held for at
//             least holdTime seconds) drives the outputs.
struct DesignSubsystem {
    enum class Mode { Single, Switched };
    // All: every robot input. Own: inputs of owned items plus the robot-wide
    // ones (chest orientation/height, clocks, compass, energy).
    enum class Scope { All, Own };
    int id = 0;
    std::string name;
    std::vector<int> members[kDesignItemKindCount];  // item ids by DesignItemKind (unused for main)
    Scope scope = Scope::Own;
    Mode mode = Mode::Single;
    std::string network;  // Single: frozen network used when this subsystem is not being trained
    std::string master;  // Switched: master network
    std::vector<DesignSkill> skills;
    SlotSetup ctrlSetup;  // course + training parameters of the single / master network
    double holdTime = 0.3;
    int signalCount = 0;  // extra outputs other subsystems can read
    std::vector<int> readPeers;  // subsystem ids whose signals / active skill are inputs here

    std::vector<int>& list(DesignItemKind k) { return members[(int)k]; }
    const std::vector<int>& list(DesignItemKind k) const { return members[(int)k]; }
    bool owns(DesignItemKind k, int id) const;
};
const char* designItemKindName(DesignItemKind k);

// What was last used with a design, written by saveToFile (not part of
// toJsonString, so it never affects undo or the dirty check): the fitness
// config embedded as a "fitness" object, plus optional "link*" file keys.
// Paths are stored relative to the design file and returned resolved.
struct DesignLinks {
    std::string fitnessJson;  // embedded FitnessConfig::toJson() object
    std::string trainingJson;  // embedded trainingParamsToJson() object
    std::string network;  // neuralmech-network JSON
    std::string terrain;  // terrain JSON
    std::string terrainGen;  // generator spec ("hills,seed=3,...") when the terrain has no file
    bool empty() const {
        return fitnessJson.empty() && trainingJson.empty() && network.empty() && terrain.empty() && terrainGen.empty();
    }
};

// Recompute a joint's per-body local anchors from its world anchor.
inline void refreshJointLocals(DesignJoint& j, const DesignPart* a, const DesignPart* b) {
    if (!a || !b) return;
    j.localAnchorA = toLocalSpace(j.anchor - a->pos, a->angle);
    j.localAnchorB = toLocalSpace(j.anchor - b->pos, b->angle);
    j.hasLocalAnchors = true;
}

// Test-drive hotkey: while testing, the key forces a skill of a switched
// controller (overriding its master), drives a controller with another
// network file of the same layout, or (skill and network both empty = "auto")
// hands it back to its master / own network. Hold = only while the key is
// down; latch = until another latch key of that controller (or the same key again).
struct TestKey {
    int key = 0;  // GLFW key code (see util/key_names.h); 0 = unbound target
    int subsystem = 0;  // controller
    std::string skill;  // set: force this skill (by name)
    std::string network;  // else set: run this file (resolved path; stored relative)
    bool hold = false;
    bool isAuto() const { return skill.empty() && network.empty(); }
    bool sameTarget(const TestKey& o) const {
        return subsystem == o.subsystem && skill == o.skill && network == o.network;
    }
};

// Test drive: what drives a controller while none of its keys is active.
// No entry = Auto (the master decides / the controller's own network).
struct TestDefault {
    enum class Kind { Auto, Skill, Network, None };
    int subsystem = 0;
    Kind kind = Kind::Auto;
    std::string skill;  // Kind::Skill (by name)
    std::string network;  // Kind::Network (resolved path; stored relative)
};

class RobotDesign {
public:
    std::vector<DesignPart> parts;
    std::vector<DesignJoint> joints;
    std::vector<DesignThruster> thrusters;
    std::vector<DesignSensor> sensors;
    std::vector<DesignRaySensor> raySensors;
    std::vector<DesignScanner> scanners;
    BrainConfig brain;
    // Controller of the main subsystem (id 0, owns everything unclaimed) and
    // the extra subsystems (ids >= 1). Defaults = the classic single network.
    DesignSubsystem mainSub = makeMainSubsystem();
    std::vector<DesignSubsystem> subsystems;
    int nextSubsystemId = 1;
    std::vector<TestKey> testKeys;  // test-drive hotkeys (one binding per key)
    std::vector<TestDefault> testDefaults;  // per controller; Auto entries are not kept
    const TestDefault* testDefaultFor(int subsystem) const;
    void setTestDefault(const TestDefault& d);  // Kind::Auto removes the entry
    // Keep test keys / defaults in step with a controller's skills.
    void testSkillRenamed(int subsystem, const std::string& from, const std::string& to);
    void testSkillRemoved(int subsystem, const std::string& name);

    int nextPartId = 0;
    int nextJointId = 0;
    int nextThrusterId = 0;
    int nextSensorId = 0;
    int nextRaySensorId = 0;
    int nextScannerId = 0;

    std::string name = "CustomRobot";
    Vec2 gravity = Vec2(0, -9.81);
    // Parts of the same robot collide with each other (hinged pairs excepted).
    bool selfCollision = false;

    RobotDesign() { buildDefault(); }

    void clear();
    void buildDefault();

    // Part operations
    int addBox(Vec2 pos, double w = 0.6, double h = 0.4, double mass = 1.0);
    int addCircle(Vec2 pos, double r = 0.5, double mass = 1.0);
    int addCapsule(Vec2 pos, double len = 0.8, double diameter = 0.25, double mass = 1.0);
    int addPolygon(Vec2 pos, int sides = 5, double size = 0.5, double mass = 1.0);
    // Copy of an existing part (new id), placed at pos.
    int duplicatePart(const DesignPart& src, Vec2 pos);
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
    int pickRaySensor(Vec2 worldPos, double radius = 0.3) const;

    // Terrain scanner operations
    int addScanner(int bodyId, Vec2 localOffset);
    bool removeScanner(int id);
    DesignScanner* findScanner(int id);
    const DesignScanner* findScanner(int id) const;
    int pickScanner(Vec2 worldPos, double radius = 0.3) const;

    // Copy/paste: a fragment holding `partIds`, the joints between them and the
    // attachments hosted on them. pasteFragment() adds a fragment with fresh ids,
    // moved by `offset` (names get a "_copy" suffix); returns the new part ids in fragment order.
    RobotDesign copyParts(const std::vector<int>& partIds) const;
    std::vector<int> pasteFragment(const RobotDesign& frag, Vec2 offset);

    // Re-parenting keeps the item where it is in the world (offsets, directions
    // and axes are re-expressed in the new part's frame). Return false if refused.
    enum class AttachKind { Thruster, Sensor, RaySensor, Scanner };
    bool reparentAttachment(AttachKind kind, int id, int newHost);
    bool setJointBody(int jointId, bool bodyA, int newBody);  // refuses the other body's id
    bool swapJointBodies(int jointId);

    // Adds a fragment whose part `fragHostId` stands for an existing part: that part is not copied,
    // and the fragment's joints and attachments on it go to `hostId` instead (a catalog part with its
    // mount, see robot/part_catalog.h). The fragment is turned by `turn` (rad) about `pivot` (fragment
    // coordinates) and then moved by `offset`. Names are kept. Returns the new part ids.
    std::vector<int> attachFragment(const RobotDesign& frag, int fragHostId, int hostId, Vec2 offset,
                                    Vec2 pivot = Vec2(0, 0), double turn = 0.0);

    // Subsystems. Id 0 is main. subsystemOf() returns the owning subsystem id
    // (0 if unclaimed); assignToSubsystem() moves an item (0 = back to main).
    static DesignSubsystem makeMainSubsystem();
    DesignSubsystem* findSubsystem(int id);
    const DesignSubsystem* findSubsystem(int id) const;
    int subsystemOf(DesignItemKind k, int itemId) const;
    void assignToSubsystem(DesignItemKind k, int itemId, int subId);
    int addSubsystem(const std::string& name = "");
    bool removeSubsystem(int id);  // its items go back to main
    // True when there are no extra subsystems and main is a plain Single
    // network: the robot runs exactly the classic one-network path.
    bool classicController() const;
    // Subsystem ids in evaluation order: main first, then subsystems.
    std::vector<int> subsystemIds() const;
    bool itemExists(DesignItemKind k, int id) const;
    // Every file the controllers reference: networks and skill terrains (for path rewriting).
    template <class F>
    void forEachNetworkPath(F&& f) {
        auto one = [&](DesignSubsystem& s) {
            f(s.network);
            f(s.master);
            f(s.ctrlSetup.terrain);
            for (auto& sk : s.skills) {
                f(sk.network);
                f(sk.setup.terrain);
            }
        };
        one(mainSub);
        for (auto& s : subsystems) one(s);
        for (auto& tk : testKeys) f(tk.network);
        for (auto& td : testDefaults) f(td.network);
    }

    // Network size
    int inputCountNeeded() const;  // size of buildInputLayout(*this) (robot/input_layout.h)
    int outputCountNeeded() const;

    // Serialization
    bool saveToFile(const std::string& path, const DesignLinks* links = nullptr) const;
    bool loadFromFile(const std::string& path, DesignLinks* links = nullptr);
    // The same without the file: what saveToFile(path) would write / reading `content` as if it
    // were the file at `path` (stored links are relative to that file's folder).
    std::string fileText(const std::string& path, const DesignLinks* links = nullptr) const;
    bool loadFromText(const std::string& content, const std::string& path, DesignLinks* links = nullptr);

    // Geometry helpers
    int pickPart(Vec2 worldPos, double tolerance = 0.15) const;
    int pickJoint(Vec2 worldPos, double radius = 0.25) const;
    int pickThruster(Vec2 worldPos, double radius = 0.3) const;
    int pickSensor(Vec2 worldPos, double radius = 0.3) const;

    std::string toJsonString() const;
    bool fromJsonString(const std::string& json);

private:
    void recomputeLocalAnchors(DesignJoint& j);
    void writeSubsystemJson(std::ostream& os, const DesignSubsystem& s, const std::string& indent) const;
    // toJsonString / fromJsonString sections that need the whole design (robot_design_json.cpp).
    void writeControllersJson(std::ostream& os) const;
    void readControllersJson(const std::string& json);
    void readTestDriveJson(const std::string& json);
};

}  // namespace mech
