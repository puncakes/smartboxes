// Property-panel actions for the newer design features: generic "act:" buttons
// (toggles and cycles) and numeric fields for joints/thrusters/sensors modes,
// part shapes and materials, terrain scanners, and the robot-wide brain extras.
#include "editor/editor.h"
#include "editor/ui/properties_layout.h"
#include "editor/ui/ui_text.h"
#include "terrain/terrain_generator.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {
template <class E>
E cycleEnum(E v, int count) {
    return (E)(((int)v + 1) % count);
}
}  // namespace

void Editor::showToast(const std::string& msg) {
    _toast = msg;
    _toastTime = glfwGetTime();
}
std::string Editor::toast() const {
    return glfwGetTime() - _toastTime < 2.5 ? _toast : std::string();
}

void Editor::selectPartIds(const std::vector<int>& ids) {
    if (ids.empty()) return;
    if (ids.size() == 1) {
        select(SelType::Part, ids[0]);
        return;
    }
    select(SelType::None, -1);
    _sel.multiIds = ids;
    _sel.type = SelType::MultiPart;
    _sel.id = -1;
}

Vec2 Editor::screenToWorldCursor() {
    double mx, my;
    glfwGetCursorPos(_renderer.window(), &mx, &my);
    return screenToWorld(mx, my);
}

void Editor::togglePartShape(int partId) {
    if (auto* p = _doc.design.findPart(partId)) p->cycleShape();
}

void Editor::designAction(const std::string& a) {
    // Allowed while running (the Train tab shows it with the stats).
    if (a == "saveToTarget") {
        _slots.saveChampionToTarget();
        return;
    }
    if (_slots.sessionAction(a)) return;  // Train-tab session buttons (editor_sessions.cpp)
    if (_testDrive.action(a)) return;  // test drive and its panel (editor_test_drive.cpp), also while driving
    if (_simRunner.isRunning()) return;
    if (_slots.controllerAction(a)) return;  // subsystems, skills, train target (editor_controllers.cpp)
    // Parent editing: "parentOpen:<slot>", "parent:<slot>:<id>", "pickParent:<slot>", "swapAB".
    if (a.rfind("parentOpen:", 0) == 0) {
        const std::string slot = a.substr(11);
        _tools.parentChooser = _tools.parentChooser == slot ? "" : slot;
        _tools.pickParentSlot.clear();
        return;
    }
    if (a.rfind("parent:", 0) == 0) {
        const size_t c = a.find(':', 7);
        if (c != std::string::npos) _tools.setParent(a.substr(7, c - 7), std::atoi(a.c_str() + c + 1));
        return;
    }
    if (a.rfind("pickParent:", 0) == 0) {
        _tools.pickParentSlot = a.substr(11);
        _tools.parentChooser.clear();
        return;
    }
    if (a == "swapAB") {
        if (_sel.type == SelType::Joint && _doc.design.swapJointBodies(_sel.id)) showToast("Swapped parent and child");
        return;
    }
    BrainConfig& b = _doc.design.brain;
    // Robot-wide (no selection needed).
    if (a == "clockEvolve") {
        b.clockEvolve = !b.clockEvolve;
        return;
    }
    if (a == "goalCompass") {
        b.goalCompass = !b.goalCompass;
        return;
    }
    if (a == "energy") {
        b.energyEnabled = !b.energyEnabled;
        return;
    }

    if (auto* p = _sel.type == SelType::Part ? _doc.design.findPart(_sel.id) : nullptr) {
        if (a == "shapeCycle")
            togglePartShape(p->id);
        else if (a == "materialCycle") {
            p->material = cycleEnum(p->material, kPartMaterialCount);
            double density = 0;
            partMaterialValues(p->material, p->friction, p->restitution, density);
        } else if (a == "autoMass") {
            double f, r, density = 1.0;
            if (!partMaterialValues(p->material, f, r, density)) density = 1.0;
            p->mass = std::max(0.05, p->area() * density);
        }
        return;
    }
    if (auto* j = _sel.type == SelType::Joint ? _doc.design.findJoint(_sel.id) : nullptr) {
        if (a == "jointType") {
            j->type = cycleEnum(j->type, 3);
            if (j->type == DesignJoint::Type::Wheel) {
                // Suspension along world up, B free to spin.
                auto* pa = _doc.design.findPart(j->bodyA);
                j->axisAngle = M_PI / 2 - (pa ? pa->angle : 0.0);
                if (j->control == DesignJoint::Control::Servo) j->control = DesignJoint::Control::Speed;
            } else if (j->type == DesignJoint::Type::Piston) {
                auto* pa = _doc.design.findPart(j->bodyA);
                auto* pb = _doc.design.findPart(j->bodyB);
                if (pa && pb) {
                    Vec2 d = pb->pos - pa->pos;
                    if (d.length() > 1e-6) j->axisAngle = std::atan2(d.y, d.x) - pa->angle;
                }
            }
        } else if (a == "jointControl") {
            j->control = cycleEnum(j->control, 4);
            // Wheels have no position target; skip Servo.
            if (j->type == DesignJoint::Type::Wheel && j->control == DesignJoint::Control::Servo)
                j->control = DesignJoint::Control::Spring;
        } else if (a == "senseLoad")
            j->senseLoad = !j->senseLoad;
        return;
    }
    if (auto* t = _sel.type == SelType::Thruster ? _doc.design.findThruster(_sel.id) : nullptr) {
        if (a == "thrusterMode") t->mode = cycleEnum(t->mode, 2);
        return;
    }
    if (auto* s = _sel.type == SelType::Sensor ? _doc.design.findSensor(_sel.id) : nullptr) {
        if (a == "senseForce")
            s->senseForce = !s->senseForce;
        else if (a == "senseSlope")
            s->senseSlope = !s->senseSlope;
        else if (a == "senseHeight")
            s->senseHeight = !s->senseHeight;
        else if (a == "senseAccel")
            s->senseAccel = !s->senseAccel;
        else if (a == "gripCycle")
            s->grip = cycleEnum(s->grip, 3);
        return;
    }
    if (auto* r = _sel.type == SelType::RaySensor ? _doc.design.findRaySensor(_sel.id) : nullptr) {
        if (a == "rayHitType") r->senseHitType = !r->senseHitType;
        return;
    }
}

bool Editor::designActionOn(const std::string& a) const {
    if (bool on = false; _testDrive.actionOn(a, on) || _slots.controllerActionOn(a, on)) return on;
    if (a.rfind("parentOpen:", 0) == 0) return _tools.parentChooser == a.substr(11);
    if (a.rfind("pickParent:", 0) == 0) return _tools.pickParentSlot == a.substr(11);
    if (a.rfind("parent:", 0) == 0) {
        // Highlight the current part in an open chooser.
        const size_t c = a.find(':', 7);
        if (c == std::string::npos) return false;
        const std::string slot = a.substr(7, c - 7);
        int parent, child;
        _tools.selectionParents(parent, child);
        return std::atoi(a.c_str() + c + 1) == (slot == "B" ? child : parent);
    }
    const BrainConfig& b = _doc.design.brain;
    if (a == "clockEvolve") return b.clockEvolve;
    if (a == "goalCompass") return b.goalCompass;
    if (a == "energy") return b.energyEnabled;
    if (auto* j = _sel.type == SelType::Joint ? _doc.design.findJoint(_sel.id) : nullptr)
        if (a == "senseLoad") return j->senseLoad;
    if (auto* t = _sel.type == SelType::Thruster ? _doc.design.findThruster(_sel.id) : nullptr)
        if (a == "thrusterMode") return t->mode == DesignThruster::Mode::Impulse;
    if (auto* s = _sel.type == SelType::Sensor ? _doc.design.findSensor(_sel.id) : nullptr) {
        if (a == "senseForce") return s->senseForce;
        if (a == "senseSlope") return s->senseSlope;
        if (a == "senseHeight") return s->senseHeight;
        if (a == "senseAccel") return s->senseAccel;
        if (a == "gripCycle") return s->grip != DesignSensor::Grip::None;
    }
    if (auto* r = _sel.type == SelType::RaySensor ? _doc.design.findRaySensor(_sel.id) : nullptr)
        if (a == "rayHitType") return r->senseHitType;
    return false;
}

void Editor::applyEditForBrain(const std::string& f, double d) {
    BrainConfig& b = _doc.design.brain;
    if (f == "brainClockCount")
        b.clockCount = std::clamp((int)std::lround(d), 0, 8);
    else if (f == "brainClockHz")
        b.clockHz = std::clamp(d, 0.01, 20.0);
    else if (f == "brainMemory")
        b.memoryCells = std::clamp((int)std::lround(d), 0, 16);
    else if (f == "brainEnergyCap")
        b.energyCapacity = std::max(1.0, d);
    else if (f == "brainEnergyRegen")
        b.energyRegen = std::max(0.0, d);
    else if (f == "brainThrustEnergy")
        b.thrusterEnergy = std::max(0.0, d);
}

void Editor::applyEditForScanner(DesignScanner* s, const std::string& f, double d) {
    if (f == "scanOffX")
        s->localOffset.x = d;
    else if (f == "scanOffY")
        s->localOffset.y = d;
    else if (f == "scanCount")
        s->count = std::clamp((int)std::lround(d), 1, 32);
    else if (f == "scanSpacing")
        s->spacing = std::clamp(d, 0.05, 5.0);
    else if (f == "scanAhead")
        s->startAhead = std::clamp(d, -5.0, 10.0);
    else if (f == "scanRange")
        s->range = std::clamp(d, 0.1, 20.0);
}

// ---------------------------------------------------------------------------
// Numeric property-field edits (properties panel text fields)
// ---------------------------------------------------------------------------

void Editor::applyEditForPart(DesignPart* p, const std::string& f, double d) {
    if (f == "partPosX")
        p->pos.x = d;
    else if (f == "partPosY")
        p->pos.y = d;
    else if (f == "partAngle")
        p->angle = d;
    else if (f == "partMass") {
        if (d < 0.05) d = 0.05;
        p->mass = d;
    } else if (f == "partFriction") {
        p->friction = std::clamp(d, 0.0, 1.5);
        p->material = PartMaterial::Custom;
    } else if (f == "partRestitution") {
        p->restitution = std::clamp(d, 0.0, 1.0);
        p->material = PartMaterial::Custom;
    } else if (f == "partWidth" || f == "partHeight") {
        if (d < 0.05) d = 0.05;
        double& dim = f == "partWidth" ? p->width : p->height;
        if (p->shape == DesignPart::Polygon && dim > 1e-9)  // scale the corners with the bounds
            for (auto& v : p->verts) (f == "partWidth" ? v.x : v.y) *= d / dim;
        dim = d;
        if (p->shape == DesignPart::Capsule) p->width = std::max(p->width, p->height);
    } else if (f == "partSides")
        p->makeRegularPolygon((int)std::lround(d));
    else if (f == "partRadius") {
        if (d < 0.05) d = 0.05;
        p->radius = d;
    }
    if (f == "partPosX" || f == "partPosY" || f == "partAngle") {
        for (auto& j : _doc.design.joints) {
            if (j.bodyA == p->id || j.bodyB == p->id)
                refreshJointLocals(j, _doc.design.findPart(j.bodyA), _doc.design.findPart(j.bodyB));
        }
    }
}
void Editor::applyEditForJoint(DesignJoint* j, const std::string& f, double d) {
    if (f == "jointAx")
        j->anchor.x = d;
    else if (f == "jointAy")
        j->anchor.y = d;
    else if (f == "jointMaxForce")
        j->maxForce = std::max(0.0, d);
    else if (f == "jointMaxSpeed")
        j->maxMotorSpeed = std::max(0.0, d);
    else if (f == "jointLowerDeg")
        j->lowerAngle = std::clamp(d, -170.0, 170.0) * M_PI / 180.0;
    else if (f == "jointUpperDeg")
        j->upperAngle = std::clamp(d, -170.0, 170.0) * M_PI / 180.0;
    else if (f == "jointServoGain")
        j->servoGain = std::clamp(d, 0.0, 200.0);
    else if (f == "jointSpringHz")
        j->springHz = std::clamp(d, 0.0, 60.0);
    else if (f == "jointSpringDamping")
        j->springDamping = std::clamp(d, 0.0, 10.0);
    else if (f == "jointAxisDeg")
        j->axisAngle = d * M_PI / 180.0;
    else if (f == "jointLowerT")
        j->lowerTranslation = std::clamp(d, -5.0, 5.0);
    else if (f == "jointUpperT")
        j->upperTranslation = std::clamp(d, -5.0, 5.0);
    else if (f == "jointBreakForce")
        j->breakForce = std::max(0.0, d);
    if (f == "jointAx" || f == "jointAy")
        refreshJointLocals(*j, _doc.design.findPart(j->bodyA), _doc.design.findPart(j->bodyB));
}
void Editor::applyEditForThruster(DesignThruster* t, const std::string& f, double d) {
    if (f == "thrusterOffX")
        t->localOffset.x = d;
    else if (f == "thrusterOffY")
        t->localOffset.y = d;
    else if (f == "thrusterDirX")
        t->localDirection.x = d;
    else if (f == "thrusterDirY")
        t->localDirection.y = d;
    else if (f == "thrusterMaxForce")
        t->maxForce = std::max(0.0, d);
    else if (f == "thrusterImpulse")
        t->impulse = std::clamp(d, 0.0, 500.0);
    else if (f == "thrusterCooldown")
        t->cooldown = std::clamp(d, 0.05, 60.0);
    else if (f == "thrusterGimbalDeg")
        t->gimbalRange = std::clamp(d, 0.0, 180.0) * M_PI / 180.0;
    if (f == "thrusterDirX" || f == "thrusterDirY") {
        double len = std::sqrt(t->localDirection.x * t->localDirection.x + t->localDirection.y * t->localDirection.y);
        if (len > 1e-6) {
            t->localDirection.x /= len;
            t->localDirection.y /= len;
        }
    }
    syncLiveThruster(t->id);
}
void Editor::applyEditForSensor(DesignSensor* s, const std::string& f, double d) {
    if (f == "sensorOffX")
        s->localOffset.x = d;
    else if (f == "sensorOffY")
        s->localOffset.y = d;
    else if (f == "sensorRadius") {
        if (d < 0.05) d = 0.05;
        s->radius = d;
    } else if (f == "sensorGripMinF")
        s->gripMinFriction = std::clamp(d, 0.0, 3.0);
    else if (f == "sensorGripMaxF")
        s->gripMaxFriction = std::clamp(d, 0.0, 3.0);
    else if (f == "sensorGripMaxForce")
        s->gripMaxForce = std::max(0.0, d);
}

void Editor::applyEditForRaySensor(DesignRaySensor* s, const std::string& f, double d) {
    if (f == "rayOffX")
        s->localOffset.x = d;
    else if (f == "rayOffY")
        s->localOffset.y = d;
    else if (f == "rayAngleDeg")
        s->angle = d * M_PI / 180.0;
    else if (f == "rayFovDeg")
        s->fov = std::clamp(d, 0.0, 360.0) * M_PI / 180.0;
    else if (f == "rayCount")
        s->count = std::clamp((int)std::lround(d), 1, 64);
    else if (f == "rayRange")
        s->range = std::clamp(d, 0.1, 50.0);
}

void Editor::syncLiveThruster(int designThrusterId) {
    if (!_simRunner.isRunning()) return;
    // Find design thruster index
    int designIdx = -1;
    for (size_t i = 0; i < _doc.design.thrusters.size(); ++i)
        if (_doc.design.thrusters[i].id == designThrusterId) {
            designIdx = (int)i;
            break;
        }
    if (designIdx < 0) return;
    auto* dt = _doc.design.findThruster(designThrusterId);
    if (!dt) return;
    auto syncOneRobot = [&](Robot& robot) {
        auto& tIdx = robot.thrusterIndexList();
        if (designIdx >= (int)tIdx.size()) return;
        Thruster* pt = robot.thrusterByIndex(tIdx[designIdx]);
        if (!pt) return;
        pt->localOffset = dt->localOffset;
        pt->localDirection = dt->localDirection;
        pt->maxForce = dt->maxForce;
    };
    for (auto& r : _simRunner.population()) syncOneRobot(r);
}

void Editor::applyEditForGlobal(const std::string& f, double d) {
    if (f == "gravityY") {
        _doc.design.gravity.y = d;
        _simParams.gravityY = d;
        if (_simRunner.isRunning()) _simRunner.setGravity(Vec2(_simRunner.config().gravity.x, d));
    } else if (f == "simPop")
        _simParams.population = std::clamp((int)d, 2, 1000);
    else if (f == "simDuration")
        _simParams.duration = std::clamp(d, 0.5, 30.0);
    else if (f == "simTimeStep") {
        _simParams.timeStep = std::clamp(d, 0.005, 0.1);
        if (_simRunner.isRunning()) _simRunner.setTimeStep(_simParams.timeStep);
    } else if (f == "simMutation")
        _simParams.mutationChance = std::clamp(d, 0.0, 1.0);
    else if (f == "simBreedPct")
        _simParams.percentBreeding = std::clamp(d, 0.0, 1.0);
    else if (f == "simBreedPool")
        _simParams.breedingPoolPct = std::clamp(d, 0.01, 1.0);
    else if (f == "simGenerations")
        _simParams.generations = std::clamp((int)d, 0, 1000);
    else if (f == "simMaxSpeed")
        _simParams.maxMotorSpeed = std::clamp(d, 0.0, 20.0);
    else if (f == "simMaxForce")
        _simParams.maxForce = std::clamp(d, 0.0, 200.0);
    // ES specific
    else if (f == "esLearningRate")
        _simParams.esLearningRate = std::clamp(d, 0.0001, 0.5);
    else if (f == "esSigma")
        _simParams.esSigma = std::clamp(d, 0.001, 0.5);
    else if (f == "esWeightDecay")
        _simParams.esWeightDecay = std::clamp(d, 0.0, 0.1);
    else if (f == "esHiddenSize")
        _simParams.esHiddenSize = std::clamp((int)d, 4, 256);
    // Terrain generator
    else if (f == "terrainSeed" || f == "terrainDifficulty" || f == "terrainLength") {
        if (!_terrainEditor.terrain().generator.enabled) return;
        GeneratorParams gp = _terrainEditor.terrain().generator;
        if (f == "terrainSeed")
            gp.seed = (uint64_t)std::max(0.0, std::round(d));
        else if (f == "terrainDifficulty")
            gp.difficulty = std::max(0.0, d);
        else
            gp.length = std::clamp(d, 2.0, 500.0);
        _terrainEditor.terrain() = generateTerrain(gp);
        _terrainEditor.changed();
    }
}

void Editor::commitPropertyEdit(const std::string& fieldName, const std::string& value, int partId) {
    if (fieldName == "partName") {
        std::string name = trimmed(value);
        if (auto* p = _doc.design.findPart(partId); p && !name.empty()) p->name = name;
        return;
    }
    // Selected controller (subsystem) page: name, skill names, hold time, signals.
    if (fieldName == "subName" || fieldName == "subHold" || fieldName == "subSignals" ||
        fieldName.rfind("skillName:", 0) == 0) {
        _slots.applyEditForSubsystem(fieldName, value);
        return;
    }
    double d = 0;
    if (!evalNumber(value, d)) return;
    if (fieldName.size() > 1 && fieldName[0] == 't' && std::isupper((unsigned char)fieldName[1])) {
        _terrainEditor.applyFieldEdit(fieldName, d);
        return;
    }
    // Train/Terrain tab fields apply regardless of the current selection.
    auto startsWith = [&](const char* p) { return fieldName.rfind(p, 0) == 0; };
    if (fieldName == "gravityY" || startsWith("sim") || startsWith("es") || startsWith("terrain")) {
        applyEditForGlobal(fieldName, d);
        return;
    }
    if (startsWith("brain")) {
        applyEditForBrain(fieldName, d);
        return;
    }
    if (_sel.type == SelType::Part) {
        auto* p = _doc.design.findPart(partId);
        if (!p) return;
        applyEditForPart(p, fieldName, d);
    } else if (_sel.type == SelType::Joint) {
        auto* j = _doc.design.findJoint(partId);
        if (!j) return;
        applyEditForJoint(j, fieldName, d);
    } else if (_sel.type == SelType::Thruster) {
        auto* t = _doc.design.findThruster(partId);
        if (!t) return;
        applyEditForThruster(t, fieldName, d);
    } else if (_sel.type == SelType::Sensor) {
        auto* s = _doc.design.findSensor(partId);
        if (!s) return;
        applyEditForSensor(s, fieldName, d);
    } else if (_sel.type == SelType::RaySensor) {
        auto* s = _doc.design.findRaySensor(partId);
        if (!s) return;
        applyEditForRaySensor(s, fieldName, d);
    } else if (_sel.type == SelType::Scanner) {
        auto* s = _doc.design.findScanner(partId);
        if (!s) return;
        applyEditForScanner(s, fieldName, d);
    } else if (_sel.type == SelType::None) {
        applyEditForGlobal(fieldName, d);
    } else if (_sel.type == SelType::MultiPart) {
        for (int pid : _sel.multiIds) {
            auto* pp = _doc.design.findPart(pid);
            if (!pp) continue;
            if (fieldName == "multiMass") {
                if (d >= 0.05) pp->mass = d;
            } else if (fieldName == "multiFriction")
                pp->friction = std::clamp(d, 0.0, 1.5);
        }
    }
}

}  // namespace mech
