// Property-panel actions for the newer design features: generic "act:" buttons
// (toggles and cycles) and numeric fields for joints/thrusters/sensors modes,
// part shapes and materials, terrain scanners, and the robot-wide brain extras.
#include "editor/editor.h"
#include <algorithm>
#include <cmath>

namespace mech {

namespace {
template <class E> E cycleEnum(E v, int count) { return (E)(((int)v + 1) % count); }
} // namespace

void Editor::togglePartShape(int partId){
    auto* p = _design.findPart(partId);
    if (!p) return;
    // Box -> Circle -> Capsule -> Polygon -> Box, keeping roughly the same size.
    switch (p->shape){
    case DesignPart::Box:
        p->radius = std::max(p->width, p->height) * 0.5;
        p->shape = DesignPart::Circle;
        break;
    case DesignPart::Circle:
        p->width = p->radius * 2.0;
        p->height = std::max(0.05, p->radius * 0.8);
        p->shape = DesignPart::Capsule;
        break;
    case DesignPart::Capsule:
        p->shape = DesignPart::Polygon;
        p->height = std::max(p->height, p->width * 0.6);
        p->makeRegularPolygon(5);
        break;
    case DesignPart::Polygon:
        p->shape = DesignPart::Box;
        p->verts.clear();
        break;
    }
}

void Editor::designAction(const std::string& a){
    if (_simRunner.isRunning()) return;
    BrainConfig& b = _design.brain;
    // Robot-wide (no selection needed).
    if (a=="clockEvolve"){ b.clockEvolve = !b.clockEvolve; return; }
    if (a=="goalCompass"){ b.goalCompass = !b.goalCompass; return; }
    if (a=="energy"){ b.energyEnabled = !b.energyEnabled; return; }

    if (auto* p = _selType==SelType::Part ? _design.findPart(_selId) : nullptr){
        if (a=="shapeCycle") togglePartShape(p->id);
        else if (a=="materialCycle"){
            p->material = cycleEnum(p->material, kPartMaterialCount);
            double density = 0;
            partMaterialValues(p->material, p->friction, p->restitution, density);
        } else if (a=="autoMass"){
            double f, r, density = 1.0;
            if (!partMaterialValues(p->material, f, r, density)) density = 1.0;
            p->mass = std::max(0.05, p->area() * density);
        }
        return;
    }
    if (auto* j = _selType==SelType::Joint ? _design.findJoint(_selId) : nullptr){
        if (a=="jointType"){
            j->type = cycleEnum(j->type, 3);
            if (j->type == DesignJoint::Type::Wheel) {
                // Suspension along world up, B free to spin.
                auto* pa = _design.findPart(j->bodyA);
                j->axisAngle = M_PI / 2 - (pa ? pa->angle : 0.0);
                if (j->control == DesignJoint::Control::Servo) j->control = DesignJoint::Control::Speed;
            } else if (j->type == DesignJoint::Type::Piston) {
                auto* pa = _design.findPart(j->bodyA); auto* pb = _design.findPart(j->bodyB);
                if (pa && pb){ Vec2 d = pb->pos - pa->pos; if (d.length() > 1e-6) j->axisAngle = std::atan2(d.y, d.x) - pa->angle; }
            }
        }
        else if (a=="jointControl"){
            j->control = cycleEnum(j->control, 4);
            // Wheels have no position target; skip Servo.
            if (j->type == DesignJoint::Type::Wheel && j->control == DesignJoint::Control::Servo) j->control = DesignJoint::Control::Spring;
        }
        else if (a=="senseLoad") j->senseLoad = !j->senseLoad;
        return;
    }
    if (auto* t = _selType==SelType::Thruster ? _design.findThruster(_selId) : nullptr){
        if (a=="thrusterMode") t->mode = cycleEnum(t->mode, 2);
        return;
    }
    if (auto* s = _selType==SelType::Sensor ? _design.findSensor(_selId) : nullptr){
        if (a=="senseForce") s->senseForce = !s->senseForce;
        else if (a=="senseSlope") s->senseSlope = !s->senseSlope;
        else if (a=="senseHeight") s->senseHeight = !s->senseHeight;
        else if (a=="senseAccel") s->senseAccel = !s->senseAccel;
        else if (a=="gripCycle") s->grip = cycleEnum(s->grip, 3);
        return;
    }
    if (auto* r = _selType==SelType::RaySensor ? _design.findRaySensor(_selId) : nullptr){
        if (a=="rayHitType") r->senseHitType = !r->senseHitType;
        return;
    }
}

bool Editor::designActionOn(const std::string& a) const {
    const BrainConfig& b = _design.brain;
    if (a=="clockEvolve") return b.clockEvolve;
    if (a=="goalCompass") return b.goalCompass;
    if (a=="energy") return b.energyEnabled;
    if (auto* j = _selType==SelType::Joint ? _design.findJoint(_selId) : nullptr)
        if (a=="senseLoad") return j->senseLoad;
    if (auto* t = _selType==SelType::Thruster ? _design.findThruster(_selId) : nullptr)
        if (a=="thrusterMode") return t->mode == DesignThruster::Mode::Impulse;
    if (auto* s = _selType==SelType::Sensor ? _design.findSensor(_selId) : nullptr){
        if (a=="senseForce") return s->senseForce;
        if (a=="senseSlope") return s->senseSlope;
        if (a=="senseHeight") return s->senseHeight;
        if (a=="senseAccel") return s->senseAccel;
        if (a=="gripCycle") return s->grip != DesignSensor::Grip::None;
    }
    if (auto* r = _selType==SelType::RaySensor ? _design.findRaySensor(_selId) : nullptr)
        if (a=="rayHitType") return r->senseHitType;
    return false;
}

void Editor::applyEditForBrain(const std::string& f, double d){
    BrainConfig& b = _design.brain;
    if (f=="brainClockCount") b.clockCount = std::clamp((int)std::lround(d), 0, 8);
    else if (f=="brainClockHz") b.clockHz = std::clamp(d, 0.01, 20.0);
    else if (f=="brainMemory") b.memoryCells = std::clamp((int)std::lround(d), 0, 16);
    else if (f=="brainEnergyCap") b.energyCapacity = std::max(1.0, d);
    else if (f=="brainEnergyRegen") b.energyRegen = std::max(0.0, d);
    else if (f=="brainThrustEnergy") b.thrusterEnergy = std::max(0.0, d);
}

void Editor::applyEditForScanner(DesignScanner* s, const std::string& f, double d){
    if (f=="scanOffX") s->localOffset.x = d;
    else if (f=="scanOffY") s->localOffset.y = d;
    else if (f=="scanCount") s->count = std::clamp((int)std::lround(d), 1, 32);
    else if (f=="scanSpacing") s->spacing = std::clamp(d, 0.05, 5.0);
    else if (f=="scanAhead") s->startAhead = std::clamp(d, -5.0, 10.0);
    else if (f=="scanRange") s->range = std::clamp(d, 0.1, 20.0);
}

} // namespace mech
