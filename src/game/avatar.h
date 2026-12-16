#pragma once

#include "mech_math.h"
#include "terrain/terrain.h"

namespace mech {

// What the player asks of the character for one step.
struct AvatarInput {
    double move = 0.0;  // -1 left .. +1 right
    bool run = false;
    bool jump = false;  // pressed (held counts: it jumps again on landing)
};

// The player's character in a location: a kinematic walker in the side view. It walks and runs on
// the terrain's surfaces and obstacle tops, steps up small ledges, is stopped by walls, jumps and
// falls. No physics engine: the ground is asked of the TerrainDesign (groundBelow / solidAt), so a
// location needs no Box2D world and the motion is exactly repeatable (fixed step, plain arithmetic).
struct Avatar {
    static constexpr double kStep = 1.0 / 60.0;  // s per step()
    static constexpr double kWidth = 0.5, kHeight = 1.6;  // m
    static constexpr double kWalk = 2.6, kRun = 4.8;  // m/s
    static constexpr double kAccel = 30.0, kAirAccel = 12.0;  // m/s^2 towards the wanted speed
    static constexpr double kGravity = 24.0;  // m/s^2
    static constexpr double kJumpHeight = 1.15;  // m
    static constexpr double kStepUp = 0.36;  // m: a ledge this low is walked up
    static constexpr double kCoyote = 0.10;  // s after walking off an edge in which a jump still works

    enum class Anim { Idle, Walk, Run, Jump, Fall };

    Vec2 pos;  // the feet
    Vec2 vel;
    bool grounded = false;
    int facing = 1;  // +1 right, -1 left
    Anim anim = Anim::Idle;
    double animTime = 0.0;  // s in the current animation
    double sinceGround = 0.0;
    Vec2 safe;  // where it last stood: a fall out of the level puts it back there
    int falls = 0;  // how often that happened

    Vec2 centre() const { return pos + Vec2(0.0, kHeight * 0.5); }
    // Standing at x on the ground below `fromY` (no ground there: at fromY, falling).
    void place(const TerrainDesign& terrain, double x, double fromY);
    void step(const TerrainDesign& terrain, const AvatarInput& input);

private:
    void setAnim(Anim a);
};

}  // namespace mech
