#include "game/avatar.h"
#include <algorithm>
#include <cmath>

namespace mech {

namespace {
// The ground under the feet: the highest thing to stand on under the middle or either edge of the
// soles (so half a foot on a ledge is still standing on it), not above maxY.
bool groundUnder(const TerrainDesign& t, double x, double maxY, double& ground) {
    bool any = false;
    for (double dx : {0.0, -Avatar::kWidth * 0.3, Avatar::kWidth * 0.3}) {
        double g;
        if (!t.groundBelow(x + dx, maxY, g)) continue;
        ground = any ? std::max(ground, g) : g;
        any = true;
    }
    return any;
}
}  // namespace

void Avatar::setAnim(Anim a) {
    if (anim == a) {
        animTime += kStep;
        return;
    }
    anim = a;
    animTime = 0.0;
}

void Avatar::place(const TerrainDesign& terrain, double x, double fromY) {
    *this = Avatar();
    pos = Vec2(x, fromY);
    double g;
    if (groundUnder(terrain, x, fromY + kStepUp, g)) {
        pos.y = g;
        grounded = true;
    }
    safe = pos;
}

void Avatar::step(const TerrainDesign& terrain, const AvatarInput& in) {
    const double dt = kStep;
    const double want = std::clamp(in.move, -1.0, 1.0) * (in.run ? kRun : kWalk);
    const double accel = (grounded ? kAccel : kAirAccel) * dt;
    vel.x += std::clamp(want - vel.x, -accel, accel);
    if (std::fabs(in.move) > 0.05) facing = in.move > 0.0 ? 1 : -1;

    // Sideways: stopped by whatever rises above a step's height in front of the body.
    if (std::fabs(vel.x) > 1e-9) {
        const double nx = pos.x + vel.x * dt, lead = nx + (vel.x > 0.0 ? 1.0 : -1.0) * kWidth * 0.5;
        if (terrain.solidAt(lead, pos.y + kStepUp, pos.y + kHeight))
            vel.x = 0.0;
        else
            pos.x = nx;
    }
    // The ends of the world are walls.
    double minX, maxX;
    if (terrain.walkRangeX(minX, maxX)) {
        const double lo = minX + kWidth * 0.5, hi = maxX - kWidth * 0.5;
        if (lo < hi && (pos.x < lo || pos.x > hi)) {
            pos.x = std::clamp(pos.x, lo, hi);
            vel.x = 0.0;
        }
    }

    // Up and down.
    sinceGround = grounded ? 0.0 : sinceGround + dt;
    if (in.jump && (grounded || sinceGround <= kCoyote) && vel.y <= 0.0) {
        vel.y = std::sqrt(2.0 * kGravity * kJumpHeight);
        grounded = false;
        sinceGround = kCoyote + 1.0;  // one jump per take-off
    }
    vel.y -= kGravity * dt;
    double ny = pos.y + vel.y * dt;
    if (vel.y > 0.0) {  // a ceiling stops the head
        if (terrain.solidAt(pos.x, pos.y + kHeight, ny + kHeight + 1e-6)) {
            vel.y = 0.0;
            ny = pos.y;
        }
        pos.y = ny;
        grounded = false;
    } else {
        // Walking: follow the ground up a step and down a slope. Falling: land on what is below.
        double g;
        const bool below = groundUnder(terrain, pos.x, pos.y + kStepUp, g);
        if (below && (ny <= g || (grounded && g >= pos.y - kStepUp))) {
            pos.y = g;
            vel.y = 0.0;
            grounded = true;
        } else {
            pos.y = ny;
            grounded = false;
        }
    }
    if (grounded)
        safe = pos;
    else if (pos.y < terrain.killY) {  // out of the level: back to where it last stood
        pos = safe;
        vel = Vec2();
        grounded = true;
        ++falls;
    }

    const double speed = std::fabs(vel.x);
    setAnim(!grounded ? (vel.y > 0.0 ? Anim::Jump : Anim::Fall)
                      : speed > (kWalk + kRun) * 0.5 ? Anim::Run
                      : speed > 0.2                  ? Anim::Walk
                                                     : Anim::Idle);
}

}  // namespace mech
