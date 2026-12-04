#include "physics.h"
#include <algorithm>
#include <cmath>

namespace mech {

Body* PhysicsWorld::addBody(std::unique_ptr<Body> body) {
    Body* raw = body.get();
    raw->id = (uint32_t)bodies.size();
    bodies.push_back(std::move(body));
    return raw;
}

void PhysicsWorld::removeBody(Body* body) {
    auto it = std::find_if(bodies.begin(), bodies.end(),
        [body](const std::unique_ptr<Body>& b) { return b.get() == body; });
    if (it != bodies.end()) bodies.erase(it);
}

void PhysicsWorld::addJoint(const Joint& joint) { joints.push_back(joint); }
void PhysicsWorld::addThruster(const Thruster& thruster) { thrusters.push_back(thruster); }

void PhysicsWorld::clearDynamic() {
    // keep static bodies (ground) — remove everything else
    std::vector<std::unique_ptr<Body>> kept;
    kept.reserve(bodies.size());
    for (auto& b : bodies) {
        if (b->isStatic) kept.push_back(std::move(b));
    }
    bodies = std::move(kept);
    // reassign ids for remaining bodies so future lookups stay consistent
    for (size_t i = 0; i < bodies.size(); ++i) bodies[i]->id = (uint32_t)i;
    joints.clear();
    thrusters.clear();
}

void PhysicsWorld::integrate(double dt) {
    for (auto& b : bodies) {
        if (b->isStatic) continue;
        b->velocity += gravity * dt;
        b->velocity += b->forceAccum * b->invMass * dt;
        b->angularVelocity += b->torqueAccum * b->invInertia * dt;

        // damping
        b->velocity *= 0.99;
        b->angularVelocity *= 0.99;

        b->position += b->velocity * dt;
        b->angle += b->angularVelocity * dt;

        b->forceAccum = Vec2(0, 0);
        b->torqueAccum = 0.0;

        b->intersecting = false;
    }
}

std::vector<Contact> PhysicsWorld::detectCollisions() {
    std::vector<Contact> contacts;
    int n = (int)bodies.size();
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            Body* a = bodies[i].get();
            Body* b = bodies[j].get();
            if (a->isStatic && b->isStatic) continue;
            // robots should not collide with other robots — only with static ground
            // (also disable self-collision between parts of the same robot for stability)
            if (a->ownerId != -1 && b->ownerId != -1) continue;

            // circle-circle
            if (a->shape == Body::Circle && b->shape == Body::Circle) {
                Vec2 diff = b->position - a->position;
                double distSq = diff.lengthSq();
                double radii = a->radius + b->radius;
                if (distSq < radii * radii && distSq > 0.0001) {
                    double dist = std::sqrt(distSq);
                    Contact c;
                    c.a = a; c.b = b;
                    c.normal = diff / dist;
                    c.point = a->position + c.normal * a->radius;
                    c.depth = radii - dist;
                    c.friction = std::sqrt(a->friction * b->friction);
                    c.restitution = std::sqrt(a->restitution * b->restitution);
                    contacts.push_back(c);
                }
            } else if (a->shape == Body::Circle || b->shape == Body::Circle) {
                // circle vs box: approximate as circle vs point of box center
                Body* circ = (a->shape == Body::Circle) ? a : b;
                Body* box = (a->shape == Body::Circle) ? b : a;
                Vec2 diff = box->position - circ->position;
                double distSq = diff.lengthSq();
                double radii = circ->radius + std::max(box->width, box->height) * 0.5;
                if (distSq < radii * radii && distSq > 0.0001) {
                    double dist = std::sqrt(distSq);
                    Contact c;
                    c.a = circ; c.b = box;
                    c.normal = diff / dist;
                    c.point = circ->position + c.normal * circ->radius;
                    c.depth = radii - dist;
                    c.friction = std::sqrt(a->friction * b->friction);
                    c.restitution = std::sqrt(a->restitution * b->restitution);
                    contacts.push_back(c);
                }
            } else {
                // box-box: AABB overlap using world-space corners
                auto corners = [](const Body* bo, Vec2 out[4]) {
                    double c = std::cos(bo->angle), s = std::sin(bo->angle);
                    double hw = bo->width * 0.5, hh = bo->height * 0.5;
                    Vec2 local[4] = {
                        Vec2(-hw, -hh), Vec2(hw, -hh), Vec2(hw, hh), Vec2(-hw, hh)
                    };
                    for (int k = 0; k < 4; k++) {
                        out[k].x = bo->position.x + local[k].x * c - local[k].y * s;
                        out[k].y = bo->position.y + local[k].x * s + local[k].y * c;
                    }
                };
                Vec2 ac[4], bc[4];
                corners(a, ac);
                corners(b, bc);

                double aminX = ac[0].x, amaxX = ac[0].x, aminY = ac[0].y, amaxY = ac[0].y;
                double bminX = bc[0].x, bmaxX = bc[0].x, bminY = bc[0].y, bmaxY = bc[0].y;
                for (int k = 1; k < 4; k++) {
                    aminX = std::min(aminX, ac[k].x); amaxX = std::max(amaxX, ac[k].x);
                    aminY = std::min(aminY, ac[k].y); amaxY = std::max(amaxY, ac[k].y);
                    bminX = std::min(bminX, bc[k].x); bmaxX = std::max(bmaxX, bc[k].x);
                    bminY = std::min(bminY, bc[k].y); bmaxY = std::max(bmaxY, bc[k].y);
                }
                if (amaxX < bminX || bmaxX < aminX || amaxY < bminY || bmaxY < aminY) {
                    continue; // no AABB overlap
                }

                // penetration along the axis of least overlap
                double overlapX = std::min(amaxX, bmaxX) - std::max(aminX, bminX);
                double overlapY = std::min(amaxY, bmaxY) - std::max(aminY, bminY);
                Contact c;
                c.a = a; c.b = b;
                if (overlapX < overlapY) {
                    c.normal = (a->position.x < b->position.x) ? Vec2(1.0, 0.0) : Vec2(-1.0, 0.0);
                    c.depth = overlapX;
                    c.point = Vec2((std::max(aminX, bminX) + std::min(amaxX, bmaxX)) * 0.5,
                                   (a->position.y + b->position.y) * 0.5);
                } else {
                    c.normal = (a->position.y < b->position.y) ? Vec2(0.0, 1.0) : Vec2(0.0, -1.0);
                    c.depth = overlapY;
                    c.point = Vec2((a->position.x + b->position.x) * 0.5,
                                   (std::max(aminY, bminY) + std::min(amaxY, bmaxY)) * 0.5);
                }
                c.friction = std::sqrt(a->friction * b->friction);
                c.restitution = std::sqrt(a->restitution * b->restitution);
                contacts.push_back(c);
            }
        }
    }
    return contacts;
}

void PhysicsWorld::resolveContacts(std::vector<Contact>& contacts) {
    const double slop = 0.01;
    const double percent = 0.8;

    for (auto& c : contacts) {
        if (c.a->isTrigger || c.b->isTrigger) {
            // trigger: just mark intersecting
            c.a->intersecting = true;
            c.b->intersecting = true;
            continue;
        }

        double im = c.a->invMass + c.b->invMass;
        if (im == 0.0) continue;

        // relative velocity
        Vec2 ra = c.point - c.a->position;
        Vec2 rb = c.point - c.b->position;
        Vec2 va = c.a->velocity + Vec2(-c.a->angularVelocity * ra.y, c.a->angularVelocity * ra.x);
        Vec2 vb = c.b->velocity + Vec2(-c.b->angularVelocity * rb.y, c.b->angularVelocity * rb.x);
        Vec2 rv = vb - va;

        double velAlongNormal = Vec2::dot(rv, c.normal);

        if (velAlongNormal > 0.0) continue;

        double e = std::min(c.a->restitution, c.b->restitution);
        double j = -(1.0 + e) * velAlongNormal / im;
        Vec2 impulse = c.normal * j;
        c.a->applyImpulse(-impulse, c.point);
        c.b->applyImpulse(impulse, c.point);

        // friction
        Vec2 tangent = rv - c.normal * Vec2::dot(rv, c.normal);
        double tangentLen = tangent.length();
        if (tangentLen > 0.0001) {
            tangent = tangent / tangentLen;
            double jt = -Vec2::dot(rv, tangent) / im;
            double mu = std::sqrt(c.a->friction * c.b->friction);
            if (std::fabs(jt) < j * mu) {
                c.a->applyImpulse(-tangent * jt, c.point);
                c.b->applyImpulse(tangent * jt, c.point);
            } else {
                Vec2 frictionImpulse = tangent * -j * mu;
                c.a->applyImpulse(-frictionImpulse, c.point);
                c.b->applyImpulse(frictionImpulse, c.point);
            }
        }

        // position correction
        Vec2 correction = c.normal * std::max(c.depth - slop, 0.0) / im * percent;
        if (!c.a->isStatic) c.a->position -= correction * c.a->invMass;
        if (!c.b->isStatic) c.b->position += correction * c.b->invMass;
    }
}

void PhysicsWorld::applyJoints() {
    for (auto& j : joints) {
        Body* a = j.a;
        Body* b = j.b;
        if (!a || !b) continue;

        Vec2 worldAnchorA, worldAnchorB;
        if (j.hasLocalAnchors) {
            worldAnchorA = a->getWorldPoint(j.localAnchorA);
            worldAnchorB = b->getWorldPoint(j.localAnchorB);
        } else {
            // legacy fallback: anchor stored as world point (old code incorrectly used
            // getWorldPoint(worldAnchor) which doubled translation). Just use it directly.
            worldAnchorA = j.anchor;
            worldAnchorB = j.anchor;
        }
        Vec2 diff = worldAnchorB - worldAnchorA;

        // soft position correction (spring-like) — move bodies toward each other
        // to reduce anchor separation diff = B - A
        double kp = 20.0;
        Vec2 correction = diff * kp * timeStep;
        // distribute by inverse mass so lighter body moves more
        double totalInvMass = a->invMass + b->invMass;
        if (totalInvMass > 1e-9) {
            if (!a->isStatic) a->position += correction * (a->invMass / totalInvMass);
            if (!b->isStatic) b->position -= correction * (b->invMass / totalInvMass);
        } else {
            if (!a->isStatic) a->position += correction * 0.5;
            if (!b->isStatic) b->position -= correction * 0.5;
        }

        // motor: apply torque to reach target angular velocity
        // original formula used invInertia*maxForce*dt (≈90× gain) which explodes to NaN.
        // use a stable proportional controller with clamped gain.
        if (j.motorEnabled) {
            double lim = j.maxMotorSpeed;
            double target = std::clamp(j.motorSpeed, -lim, lim);
            // simple P-controller with gentle gain — lerp toward target by 10% per step
            double gain = 5.0; // 5*dt ≈0.08 per frame
            double da = (target - a->angularVelocity) * gain * timeStep;
            double db = (-target - b->angularVelocity) * gain * timeStep;
            // clamp to prevent huge jumps when target changes abruptly
            double maxDelta = j.maxForce * timeStep * 0.05; // ~0.05 rad/s per frame at 60 force
            if (da > maxDelta) da = maxDelta; if (da < -maxDelta) da = -maxDelta;
            if (db > maxDelta) db = maxDelta; if (db < -maxDelta) db = -maxDelta;
            a->angularVelocity += da;
            b->angularVelocity += db;
            // hard ceiling: no motor-driven body may exceed maxMotorSpeed regardless of impulses
            a->angularVelocity = std::clamp(a->angularVelocity, -lim, lim);
            b->angularVelocity = std::clamp(b->angularVelocity, -lim, lim);
        }
    }
}

void PhysicsWorld::applyThrusters() {
    for (auto& t : thrusters) {
        if (!t.body || t.body->isStatic) continue;
        if (std::fabs(t.force) < 0.0001) continue;
        Vec2 dir = t.body->getWorldVector(t.localDirection);
        Vec2 point = t.body->getWorldPoint(t.localOffset);
        t.body->applyForce(dir * t.force, point);
    }
}

static double groundTopY(const std::vector<std::unique_ptr<Body>>& bodies) {
    for (auto& b : bodies) if (b->isStatic && b->shape == Body::Box) {
        // ground is the 40×1 box at y=-0.6
        return b->position.y + b->height * 0.5;
    }
    return -0.1;
}

static void clampToGround(std::vector<std::unique_ptr<Body>>& bodies) {
    double gTop = groundTopY(bodies);
    for (auto& b : bodies) {
        if (b->isStatic) continue;
        // true world-space bottom = min Y of all 4 rotated corners
        double c = std::cos(b->angle), s = std::sin(b->angle);
        double hw = b->width * 0.5, hh = b->height * 0.5;
        double ys[4];
        double lx[4] = {-hw, hw, hw, -hw};
        double ly[4] = {-hh, -hh, hh, hh};
        double minY = 1e9;
        for (int k = 0; k < 4; ++k) {
            double wy = b->position.y + lx[k] * s + ly[k] * c;
            ys[k] = wy;
            minY = std::min(minY, wy);
        }
        (void)ys;
        if (minY < gTop) {
            double push = gTop - minY;
            b->position.y += push;
            if (b->velocity.y < 0) b->velocity.y = 0;
        }
    }
}

static void applyGroundFriction(std::vector<std::unique_ptr<Body>>& bodies, double dt) {
    double gTop = groundTopY(bodies);
    double groundFriction = 0.95;
    for (auto& b : bodies) if (b->isStatic) { groundFriction = b->friction; break; }
    const double contactEps = 0.03; // consider within 3cm as in contact
    for (auto& b : bodies) {
        if (b->isStatic) continue;
        double c = std::cos(b->angle), s = std::sin(b->angle);
        double hw = b->width * 0.5, hh = b->height * 0.5;
        double lx[4] = {-hw, hw, hw, -hw};
        double ly[4] = {-hh, -hh, hh, hh};
        double minY = 1e9;
        for (int k = 0; k < 4; ++k) minY = std::min(minY, b->position.y + lx[k] * s + ly[k] * c);
        if (minY > gTop + contactEps) continue; // not in contact
        double mu = std::sqrt(b->friction * groundFriction);
        // Coulomb-inspired tangential damping; dt is sub-step dt
        double decay = 1.0 - std::clamp(mu * 4.0 * dt, 0.0, 0.9);
        b->velocity.x *= decay;
        b->angularVelocity *= (1.0 - std::clamp(mu * 2.0 * dt, 0.0, 0.5));
        // static-friction stick: if barely moving, snap to zero
        if (std::fabs(b->velocity.x) < 0.05) b->velocity.x = 0;
        if (std::fabs(b->angularVelocity) < 0.08) b->angularVelocity = 0;
    }
}

void PhysicsWorld::step() {
    const int subSteps = 6;
    const double sd = timeStep / subSteps;
    for (int s = 0; s < subSteps; ++s) {
        applyThrusters();

        // integrate velocities with sub-dt
        for (auto& b : bodies) {
            if (b->isStatic) continue;
            b->velocity += gravity * sd;
            b->velocity += b->forceAccum * b->invMass * sd;
            b->angularVelocity += b->torqueAccum * b->invInertia * sd;
            b->forceAccum = Vec2(0, 0);
            b->torqueAccum = 0.0;
        }

        // joints before collision so their correction doesn't undo contact response;
        // use sub-dt for kp scaling
        {
            // temporarily override timeStep for joint kp scaling inside applyJoints
            // applyJoints uses timeStep internally — save/restore
            double saved = timeStep;
            timeStep = sd;
            applyJoints();
            timeStep = saved;
        }

        auto contacts = detectCollisions();
        resolveContacts(contacts);
        // second pass: joints can have re-introduced penetration, catch it
        {
            double saved = timeStep;
            timeStep = sd;
            applyJoints();
            timeStep = saved;
        }
        contacts = detectCollisions();
        resolveContacts(contacts);

        // integrate positions with sub-dt
        for (auto& b : bodies) {
            if (b->isStatic) continue;
            b->position += b->velocity * sd;
            b->angle += b->angularVelocity * sd;
            b->velocity *= 0.998; // slightly lighter per-substep damping (0.998^6 ≈ 0.988)
            b->angularVelocity *= 0.998;
            b->intersecting = false;
        }
        clampToGround(bodies);
        applyGroundFriction(bodies, sd);
    }
}

} // namespace mech
