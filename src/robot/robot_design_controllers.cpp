// RobotDesign controllers: subsystems (which items each one drives) and the test-drive defaults.
#include "robot/robot_design.h"
#include <algorithm>

namespace mech {

const char* designItemKindName(DesignItemKind k) {
    switch (k) {
        case DesignItemKind::Part: return "part";
        case DesignItemKind::Joint: return "joint";
        case DesignItemKind::Thruster: return "thruster";
        case DesignItemKind::Sensor: return "sensor";
        case DesignItemKind::RaySensor: return "ray";
        case DesignItemKind::Scanner: return "scanner";
    }
    return "?";
}

bool DesignSubsystem::owns(DesignItemKind k, int itemId) const {
    const auto& l = list(k);
    return std::find(l.begin(), l.end(), itemId) != l.end();
}

DesignSubsystem RobotDesign::makeMainSubsystem() {
    DesignSubsystem m;
    m.id = 0;
    m.name = "main";
    m.scope = DesignSubsystem::Scope::All;
    return m;
}

DesignSubsystem* RobotDesign::findSubsystem(int id) {
    if (id == 0) return &mainSub;
    for (auto& s : subsystems)
        if (s.id == id) return &s;
    return nullptr;
}
const DesignSubsystem* RobotDesign::findSubsystem(int id) const {
    return const_cast<RobotDesign*>(this)->findSubsystem(id);
}

int RobotDesign::subsystemOf(DesignItemKind k, int itemId) const {
    for (auto& s : subsystems)
        if (s.owns(k, itemId)) return s.id;
    return 0;
}

void RobotDesign::assignToSubsystem(DesignItemKind k, int itemId, int subId) {
    for (auto& s : subsystems) {
        auto& l = s.list(k);
        l.erase(std::remove(l.begin(), l.end(), itemId), l.end());
    }
    if (subId == 0) return;
    if (DesignSubsystem* s = findSubsystem(subId)) s->list(k).push_back(itemId);
}

int RobotDesign::addSubsystem(const std::string& nm) {
    DesignSubsystem s;
    s.id = nextSubsystemId++;
    s.name = nm.empty() ? "sub" + std::to_string(s.id) : nm;
    subsystems.push_back(s);
    return s.id;
}

bool RobotDesign::removeSubsystem(int id) {
    auto it = std::find_if(subsystems.begin(), subsystems.end(), [id](auto& s) { return s.id == id; });
    if (it == subsystems.end()) return false;
    subsystems.erase(it);
    testKeys.erase(
        std::remove_if(testKeys.begin(), testKeys.end(), [id](const TestKey& k) { return k.subsystem == id; }),
        testKeys.end());
    testDefaults.erase(std::remove_if(testDefaults.begin(), testDefaults.end(),
                                      [id](const TestDefault& d) { return d.subsystem == id; }),
                       testDefaults.end());
    auto dropPeer = [id](DesignSubsystem& s) {
        s.readPeers.erase(std::remove(s.readPeers.begin(), s.readPeers.end(), id), s.readPeers.end());
    };
    dropPeer(mainSub);
    for (auto& s : subsystems) dropPeer(s);
    return true;
}

const TestDefault* RobotDesign::testDefaultFor(int subsystem) const {
    for (const TestDefault& d : testDefaults)
        if (d.subsystem == subsystem) return &d;
    return nullptr;
}

void RobotDesign::setTestDefault(const TestDefault& d) {
    testDefaults.erase(std::remove_if(testDefaults.begin(), testDefaults.end(),
                                      [&](const TestDefault& o) { return o.subsystem == d.subsystem; }),
                       testDefaults.end());
    if (d.kind != TestDefault::Kind::Auto) testDefaults.push_back(d);
}

void RobotDesign::testSkillRenamed(int subsystem, const std::string& from, const std::string& to) {
    if (from.empty() || from == to) return;
    for (TestKey& k : testKeys)
        if (k.subsystem == subsystem && k.skill == from) k.skill = to;
    for (TestDefault& d : testDefaults)
        if (d.subsystem == subsystem && d.kind == TestDefault::Kind::Skill && d.skill == from) d.skill = to;
}

void RobotDesign::testSkillRemoved(int subsystem, const std::string& name) {
    if (name.empty()) return;
    testKeys.erase(std::remove_if(testKeys.begin(), testKeys.end(),
                                  [&](const TestKey& k) { return k.subsystem == subsystem && k.skill == name; }),
                   testKeys.end());
    testDefaults.erase(std::remove_if(testDefaults.begin(), testDefaults.end(),
                                      [&](const TestDefault& d) {
                                          return d.subsystem == subsystem && d.kind == TestDefault::Kind::Skill &&
                                                 d.skill == name;
                                      }),
                       testDefaults.end());
}

bool RobotDesign::classicController() const {
    return subsystems.empty() && mainSub.mode == DesignSubsystem::Mode::Single &&
           mainSub.scope == DesignSubsystem::Scope::All && mainSub.signalCount == 0 && mainSub.readPeers.empty();
}

std::vector<int> RobotDesign::subsystemIds() const {
    std::vector<int> ids{0};
    for (auto& s : subsystems) ids.push_back(s.id);
    return ids;
}

}  // namespace mech
