// Test drive: the design runs with every network frozen while hotkeys pick
// which skill / network file drives each controller (RobotDesign::testKeys)
// and RobotDesign::testDefaults says what drives it when no key is active.
// Keys and defaults are edited here, from the test panel, while driving.
#include "editor/training/test_drive.h"
#include "robot/part_catalog.h"
#include "editor/editor.h"
#include "robot/robot_brain.h"
#include "training/slot_setup.h"
#include "util/key_names.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <chrono>
#include <filesystem>

namespace mech {

namespace {
// Keys the test drive keeps for itself.
bool reservedKey(int key) {
    return key == GLFW_KEY_R;
}

std::string fileStem(const std::string& p) {
    return std::filesystem::path(p).stem().string();
}

// "<sub>:<rest>" -> sub, rest.
bool splitSub(const std::string& s, int& sub, std::string& rest) {
    const size_t c = s.find(':');
    if (c == std::string::npos) return false;
    sub = std::atoi(s.substr(0, c).c_str());
    rest = s.substr(c + 1);
    return true;
}
}  // namespace

// ---------------------------------------------------------------------------
// Targets, bindings, defaults
// ---------------------------------------------------------------------------

std::vector<TestDrive::Row> TestDrive::rows(int subsystem) const {
    std::vector<Row> rows;
    const DesignSubsystem* s = _design.findSubsystem(subsystem);
    if (!s) return rows;
    const bool switched = s->mode == DesignSubsystem::Mode::Switched;
    auto add = [&](const std::string& label, const std::string& skill, const std::string& net) {
        Row r;
        r.label = label;
        r.target.subsystem = subsystem;
        r.target.skill = skill;
        r.target.network = net;
        for (const TestKey& k : _design.testKeys)
            if (k.sameTarget(r.target)) {
                r.target.key = k.key;
                r.target.hold = k.hold;
            }
        rows.push_back(r);
    };
    add(switched ? "Master decides" : "Own network", "", "");
    if (switched)
        for (const DesignSkill& sk : s->skills) add(sk.name, sk.name, "");
    auto file = [&](const std::string& p) {
        if (p.empty()) return;
        for (const Row& r : rows)
            if (r.target.skill.empty() && r.target.network == p) return;
        add(fileStem(p), "", p);
    };
    for (const TestKey& k : _design.testKeys)
        if (k.subsystem == subsystem && k.skill.empty()) file(k.network);
    if (const TestDefault* d = _design.testDefaultFor(subsystem))
        if (d->kind == TestDefault::Kind::Network) file(d->network);
    if (_capture.active && _capture.key.subsystem == subsystem && _capture.key.skill.empty())
        file(_capture.key.network);  // a file waiting for its key
    return rows;
}

std::string TestDrive::keyLabel(const TestKey& k) const {
    const DesignSubsystem* s = _design.findSubsystem(k.subsystem);
    const std::string what = !k.skill.empty()                                  ? k.skill
                             : !k.network.empty()                              ? fileStem(k.network)
                             : s && s->mode == DesignSubsystem::Mode::Switched ? "master decides"
                                                                               : "own network";
    return (s ? s->name : "?") + ": " + what;
}

std::string TestDrive::defaultLabel(int subsystem) const {
    const DesignSubsystem* s = _design.findSubsystem(subsystem);
    const TestDefault* d = _design.testDefaultFor(subsystem);
    if (!d || d->kind == TestDefault::Kind::Auto)
        return s && s->mode == DesignSubsystem::Mode::Switched ? "Master decides" : "Own network";
    if (d->kind == TestDefault::Kind::Skill) return d->skill;
    if (d->kind == TestDefault::Kind::Network) return fileStem(d->network);
    return "None (idle)";
}

bool TestDrive::capturingKeyFor(const TestKey& target) const {
    return _capture.active && _capture.key.sameTarget(target);
}

void TestDrive::cancelKeyCapture() {
    _capturePrev = _capture;  // lets a click on the same key box toggle the capture off
    _capture = Capture{};
}

bool TestDrive::fileUsable(int subsystem, const std::string& path) {
    const DesignSubsystem* s = _design.findSubsystem(subsystem);
    if (!s || path.empty()) return false;
    std::string err;
    const TrainTarget slot{subsystem, TrainTarget::Role::Single, -1};
    if (loadControllerNetwork(path, trainTargetLayout(_design, slot), &err)) return true;
    _ed.showToast("Not usable on " + s->name + ": " + err);
    return false;
}

// Result of the network file dialogs opened from the test panel.
bool TestDrive::chooseFile(const std::string& spec, const std::string& path) {
    const bool key = spec.rfind("testkey:", 0) == 0, def = spec.rfind("testdefault:", 0) == 0;
    if (!key && !def) return false;
    const int sub = std::atoi(spec.c_str() + (key ? 8 : 12));
    if (!fileUsable(sub, path)) return true;
    if (key) {
        // The next key press binds the file (Esc cancels).
        TestKey k;
        k.subsystem = sub;
        k.network = path;
        for (const TestKey& o : _design.testKeys)
            if (o.sameTarget(k)) k.hold = o.hold;
        _capture = Capture{true, k};
    } else {
        TestDefault d;
        d.subsystem = sub;
        d.kind = TestDefault::Kind::Network;
        d.network = path;
        _design.setTestDefault(d);
        refresh();
    }
    return true;
}

void TestDrive::finishKeyCapture(int key) {
    TestKey k = _capture.key;
    _capture = Capture{};
    k.key = key;
    auto& keys = _design.testKeys;
    // One binding per key, and one key per target of a controller.
    keys.erase(
        std::remove_if(keys.begin(), keys.end(), [&](const TestKey& o) { return o.key == key || o.sameTarget(k); }),
        keys.end());
    keys.push_back(k);
    dropStaleKeys();
    if (!k.network.empty()) refresh();  // a new file has to be loaded
    _ed.showToast("Test key " + keyName(key) + ": " + keyLabel(k) + (k.hold ? " (hold)" : " (latch)"));
}

void TestDrive::removeKey(int key) {
    auto& keys = _design.testKeys;
    keys.erase(std::remove_if(keys.begin(), keys.end(), [&](const TestKey& k) { return k.key == key; }), keys.end());
    dropStaleKeys();
}

// Pressed / latched state of keys that are no longer bound.
void TestDrive::dropStaleKeys() {
    auto bound = [&](int key) {
        return std::any_of(_design.testKeys.begin(), _design.testKeys.end(),
                           [&](const TestKey& k) { return k.key == key; });
    };
    for (auto it = _latched.begin(); it != _latched.end();) it = bound(it->second) ? std::next(it) : _latched.erase(it);
    _held.erase(std::remove_if(_held.begin(), _held.end(), [&](int k) { return !bound(k); }), _held.end());
}

// The networks of a running test drive, after its files changed (no respawn).
void TestDrive::refresh() {
    if (!isDriving()) return;
    if (!_simRunner.refreshTest(isAttempt() ? attemptDesign() : _design)) _ed.showToast(_simRunner.lastError());
}

bool TestDrive::canvasClick(Vec2 world) {
    if (!isAttempt() || _simRunner.attemptResult().finished) return false;
    const LevelData& lv = _simRunner.terrain().level;
    const bool way = lv.assistUses(LevelAssist::Type::Waypoint) > 0;
    const bool strike = lv.assistUses(LevelAssist::Type::AirStrike) > 0;
    if (lv.control == LevelControl::Autonomous || (!way && !strike)) return false;
    // A click is a waypoint unless an air strike is armed (or is the only thing a click can be).
    const LevelAssist::Type type = strike && (_strikeArmed || !way) ? LevelAssist::Type::AirStrike
                                                                    : LevelAssist::Type::Waypoint;
    _strikeArmed = false;
    if (!_simRunner.useAssist(type, world)) _ed.showToast(_simRunner.lastError());
    return true;
}

RobotDesign TestDrive::attemptDesign() const {
    RobotDesign d = _design;
    std::string* ref = slotPathRef(d, _ed.slots().trainTarget());
    if (ref && ref->empty()) *ref = _ed.networkFile();
    return d;
}

// Test-panel buttons: "act:testDrive", "act:testRespawn",
// "act:testKeySet:<sub>:<row>", "act:testKeyHold:<key>", "act:testKeyDel:<key>",
// "act:testKeyFile:<sub>", "act:testDefaultOpen:<sub>",
// "act:testDefault:<sub>:<auto|none|file|row>" (rows as in rows()).
bool TestDrive::action(const std::string& a) {
    auto starts = [&](const char* p) { return a.rfind(p, 0) == 0; };
    if (!starts("test")) return false;
    const bool busy = _simRunner.isRunning() && !isDriving();  // a training run is shown
    if (a == "testDrive") {
        if (isDriving())
            _ed.stopSimulation();
        else if (busy)
            _ed.showToast("Stop the run before starting a test drive");
        else
            start();
        return true;
    }
    if (a == "testAttempt") {
        if (_ed.terrain().level.location) {  // a location is walked, not attempted
            if (busy)
                _ed.showToast("Stop the run before walking the location");
            else
                _ed.shell().playtestLocation(_ed.terrain(), _ed.terrain().name);
            return true;
        }
        if (isDriving())
            _ed.stopSimulation();
        else if (busy)
            _ed.showToast("Stop the run before attempting the level");
        else
            start(true);
        return true;
    }
    if (starts("testAssist:")) {  // "act:testAssist:<recover|extra_time>" (waypoints: click the course)
        LevelAssist::Type type;
        if (!isAttempt() || !levelAssistFromName(a.substr(11), type)) return true;
        if (type == LevelAssist::Type::AirStrike) {  // needs a target: arm it for the next click
            _strikeArmed = !_strikeArmed && _simRunner.assistsLeft(type) > 0;
            _ed.showToast(_strikeArmed ? "Air strike armed: click the target" : "Air strike disarmed");
        } else if (!_simRunner.useAssist(type)) {
            _ed.showToast(_simRunner.lastError());
        }
        return true;
    }
    if (busy) return true;
    if (a == "testRespawn") {
        if (isDriving()) _ed.resetSimulation();
        return true;
    }
    int sub = 0;
    std::string rest;
    if (starts("testKeySet:") && splitSub(a.substr(11), sub, rest)) {
        const auto list = rows(sub);
        const int row = std::atoi(rest.c_str());
        if (row < 0 || row >= (int)list.size()) return true;
        const bool again = _capturePrev.active && _capturePrev.key.sameTarget(list[row].target);
        _capturePrev = Capture{};
        _defaultOpen = -1;
        if (!again) _capture = Capture{true, list[row].target};
        return true;
    }
    if (starts("testKeyHold:")) {
        const int key = std::atoi(a.c_str() + 12);
        for (TestKey& k : _design.testKeys)
            if (k.key == key) k.hold = !k.hold;
        dropStaleKeys();
        _latched.clear();  // a latched key that became a hold key must not stick
        return true;
    }
    if (starts("testKeyDel:")) {
        removeKey(std::atoi(a.c_str() + 11));
        return true;
    }
    if (starts("testKeyFile:")) {
        _defaultOpen = -1;
        _uiManager.showNetworkSlotDialog("testkey:" + a.substr(12), false);
        return true;
    }
    if (starts("testDefaultOpen:")) {
        const int id = std::atoi(a.c_str() + 16);
        _defaultOpen = _defaultOpen == id ? -1 : id;
        return true;
    }
    if (starts("testDefault:") && splitSub(a.substr(12), sub, rest)) {
        _defaultOpen = -1;
        if (!_design.findSubsystem(sub)) return true;
        if (rest == "file") {
            _uiManager.showNetworkSlotDialog("testdefault:" + std::to_string(sub), false);
            return true;
        }
        TestDefault d;
        d.subsystem = sub;
        if (rest == "none")
            d.kind = TestDefault::Kind::None;
        else if (rest != "auto") {
            const auto list = rows(sub);
            const int row = std::atoi(rest.c_str());
            if (row < 1 || row >= (int)list.size()) return true;
            d.kind = list[row].target.skill.empty() ? TestDefault::Kind::Network : TestDefault::Kind::Skill;
            d.skill = list[row].target.skill;
            d.network = list[row].target.network;
        }
        _design.setTestDefault(d);
        if (d.kind == TestDefault::Kind::Network) refresh();
        return true;
    }
    return true;
}

bool TestDrive::actionOn(const std::string& a, bool& on) const {
    auto starts = [&](const char* p) { return a.rfind(p, 0) == 0; };
    if (!starts("test")) return false;
    on = false;
    int sub = 0;
    std::string rest;
    if (a == "testDrive")
        on = isDriving() && !isAttempt();
    else if (a == "testAttempt")
        on = isAttempt();
    else if (starts("testKeySet:") && splitSub(a.substr(11), sub, rest)) {
        // The key box lights up while it waits for a key and while its key drives.
        const auto list = rows(sub);
        const int row = std::atoi(rest.c_str());
        if (row >= 0 && row < (int)list.size())
            on = capturingKeyFor(list[row].target) || (list[row].target.key && keyActive(list[row].target));
    } else if (starts("testKeyHold:")) {
        const int key = std::atoi(a.c_str() + 12);
        for (const TestKey& k : _design.testKeys)
            if (k.key == key) on = k.hold;
    } else if (starts("testDefaultOpen:")) {
        on = _defaultOpen == std::atoi(a.c_str() + 16);
    } else if (starts("testDefault:") && splitSub(a.substr(12), sub, rest)) {
        const TestDefault* d = _design.testDefaultFor(sub);
        const TestDefault::Kind kind = d ? d->kind : TestDefault::Kind::Auto;
        if (rest == "auto")
            on = kind == TestDefault::Kind::Auto;
        else if (rest == "none")
            on = kind == TestDefault::Kind::None;
        else if (rest != "file" && d) {
            const auto list = rows(sub);
            const int row = std::atoi(rest.c_str());
            if (row >= 1 && row < (int)list.size())
                on = (kind == TestDefault::Kind::Skill && list[row].target.skill == d->skill && !d->skill.empty()) ||
                     (kind == TestDefault::Kind::Network && list[row].target.skill.empty() &&
                      list[row].target.network == d->network);
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Running
// ---------------------------------------------------------------------------

bool TestDrive::isDriving() const {
    return _simRunner.isRunning() && _simRunner.isTest();
}

bool TestDrive::isAttempt() const {
    return isDriving() && _simRunner.isAttempt();
}

bool TestDrive::keysAllowed() const {
    return !isAttempt() || _simRunner.terrain().level.control == LevelControl::Piloted;
}

void TestDrive::start(bool attempt, const TerrainDesign* level) {
    if (attempt) {
        // A level with a budget turns away a robot that costs more.
        const int budget = (level ? *level : _ed.terrain()).level.budget, cost = (int)designCost(_design);
        if (budget > 0 && cost > budget) {
            _ed.showToast("Over budget: the robot costs " + std::to_string(cost) + ", this level allows " +
                          std::to_string(budget));
            return;
        }
    }
    _strikeArmed = false;
    _shellLevel = level != nullptr;
    _winNoted = false;
    _ed.slots().backToDesign();
    _uiManager.applyEditBuffer();
    _ed.slots().storeSkillFitness();
    EvolutionConfig cfg = _ed.baseRunConfig();
    cfg.env.procedural = false;  // the course as shown
    _simRunner.setTerrain(level ? *level : _ed.terrain());  // (a running drive: applied when the start stops it)
    if (!_ed.slots().fitMainRunToWorldBudget(cfg)) return;
    if (attempt) {
        uint64_t seed = attemptSeed;
        if (seed == 0) seed = (uint64_t)std::chrono::steady_clock::now().time_since_epoch().count() | 1u;
        _simRunner.startAttempt(attemptDesign(), cfg, seed);
    }
    else
        _simRunner.startTest(_design, cfg);
    _latched.clear();
    _held.clear();
    _capture = Capture{};
    _defaultOpen = -1;
    if (!_simRunner.isRunning()) {
        if (!_simRunner.lastError().empty()) _ed.showToast(_simRunner.lastError());
        return;
    }
    const auto& tpl = _simRunner.brainTemplate();
    if (tpl && !tpl->warnings.empty()) _ed.showToast(tpl->warnings.front());
}

bool TestDrive::onKey(int key, int action) {
    if (!isDriving() || _uiManager.isEditingAny()) return false;
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        // Esc closes the default chooser, then drops the latched keys, then ends the test drive.
        if (_defaultOpen >= 0) {
            _defaultOpen = -1;
            return true;
        }
        if (!_latched.empty()) {
            _latched.clear();
            return true;
        }
        _ed.stopSimulation();
        return true;
    }
    const TestKey* tk = nullptr;
    for (const TestKey& k : _design.testKeys)
        if (k.key == key) tk = &k;
    if (!tk) return false;
    if (action != GLFW_PRESS) return true;  // repeats must not toggle latches
    if (!keysAllowed()) {
        _ed.showToast("This level is not piloted: the robot's networks drive it");
        return true;
    }
    _simRunner.noteAttemptPiloted();  // (nothing outside an attempt)
    if (tk->hold) {
        _held.erase(std::remove(_held.begin(), _held.end(), key), _held.end());
        _held.push_back(key);
    } else {
        auto it = _latched.find(tk->subsystem);
        if (it != _latched.end() && it->second == key)
            _latched.erase(it);  // same key again: release
        else
            _latched[tk->subsystem] = key;
    }
    return true;
}

bool TestDrive::onKeyCapture(int key, int action) {
    if (!_capture.active) return false;
    if (action != GLFW_PRESS) return true;
    if (key == GLFW_KEY_ESCAPE) {
        _capture = Capture{};
        _ed.showToast("Test key not changed");
        return true;
    }
    if (key == GLFW_KEY_BACKSPACE || key == GLFW_KEY_DELETE) {
        // Clear the binding of the target being edited.
        const TestKey want = _capture.key;
        _capture = Capture{};
        auto& keys = _design.testKeys;
        keys.erase(std::remove_if(keys.begin(), keys.end(), [&](const TestKey& o) { return o.sameTarget(want); }),
                   keys.end());
        dropStaleKeys();
        _ed.showToast("Test key removed");
        return true;
    }
    if (reservedKey(key)) {
        _ed.showToast("R respawns the robot; pick another key");
        return true;
    }
    if (!bindableKey(key)) {
        _ed.showToast("Use a letter, digit, arrow, F-key or keypad digit (Esc cancels)");
        return true;
    }
    finishKeyCapture(key);
    return true;
}

// Defaults + key state -> per-controller overrides, every frame before stepping.
void TestDrive::update() {
    // A won playtest of the workshop's own terrain is the level's proof that it can be won.
    if (!isAttempt() || !_simRunner.attemptResult().finished)
        _winNoted = false;
    else if (!_winNoted) {
        _winNoted = true;
        if (!_shellLevel) _ed.terrainEditor().noteWin(_simRunner.attemptResult());
    }
    if (!isDriving()) {
        _held.clear();
        _latched.clear();
        _defaultOpen = -1;
        // Keys are only bound from the test panel (a file key's dialog may still be open).
        if (_capture.active && !_uiManager.isEditingAny()) _capture = Capture{};
        return;
    }
    const auto& tpl = _simRunner.brainTemplate();
    if (!tpl || tpl->classic) return;
    // A hold key counts while it is physically down (polled, so a release
    // while the window lost focus never sticks).
    GLFWwindow* win = _ed.renderer().window();
    const bool typing = _uiManager.isEditingAny();
    _held.erase(std::remove_if(_held.begin(), _held.end(),
                               [&](int key) {
                                   const bool aid =
                                       std::find(debugDown.begin(), debugDown.end(), key) != debugDown.end();
                                   return typing || (!aid && glfwGetKey(win, key) != GLFW_PRESS);
                               }),
                _held.end());

    std::vector<RobotBrain::Override> ovr(tpl->ctrls.size());
    // What a skill / file target means for controller ci (false = cannot be resolved).
    auto resolve = [&](int ci, const std::string& skill, const std::string& network, RobotBrain::Override& o) {
        o = RobotBrain::Override{};
        if (!skill.empty()) {
            const auto& names = tpl->ctrls[ci].skillNames;
            const auto it = std::find(names.begin(), names.end(), skill);
            if (it == names.end()) return false;
            o.skill = (int)(it - names.begin());
        } else if (!network.empty()) {
            o.alt = tpl->alternateIndex(ci, network);
            if (o.alt < 0) return false;
        }
        return true;  // neither: the master / own network decides
    };
    for (const TestDefault& d : _design.testDefaults) {
        const int ci = tpl->ctrlIndex(d.subsystem);
        if (ci < 0) continue;
        RobotBrain::Override o;
        if (d.kind == TestDefault::Kind::None) {
            o.idle = true;
            ovr[ci] = o;
        } else if (d.kind == TestDefault::Kind::Skill && resolve(ci, d.skill, "", o))
            ovr[ci] = o;
        else if (d.kind == TestDefault::Kind::Network && resolve(ci, "", d.network, o))
            ovr[ci] = o;
    }
    auto apply = [&](const TestKey& k) {
        const int ci = tpl->ctrlIndex(k.subsystem);
        RobotBrain::Override o;
        if (ci >= 0 && resolve(ci, k.skill, k.network, o)) ovr[ci] = o;
    };
    auto binding = [&](int key) -> const TestKey* {
        for (const TestKey& k : _design.testKeys)
            if (k.key == key) return &k;
        return nullptr;
    };
    if (!keysAllowed()) {  // an attempt the player may not pilot: defaults only
        _latched.clear();
        _held.clear();
    }
    for (auto it = _latched.begin(); it != _latched.end();) {
        const TestKey* k = binding(it->second);
        if (!k || k->hold || k->subsystem != it->first) {
            it = _latched.erase(it);
            continue;
        }
        apply(*k);
        ++it;
    }
    for (int key : _held)  // later presses win
        if (const TestKey* k = binding(key)) apply(*k);
    _simRunner.setManualOverrides(ovr);
}

bool TestDrive::keyActive(const TestKey& k) const {
    if (!isDriving()) return false;
    if (k.hold) {
        // The last held key of the controller drives it.
        for (auto it = _held.rbegin(); it != _held.rend(); ++it)
            for (const TestKey& o : _design.testKeys)
                if (o.key == *it && o.subsystem == k.subsystem) return o.key == k.key;
        return false;
    }
    for (int key : _held)
        for (const TestKey& o : _design.testKeys)
            if (o.key == key && o.subsystem == k.subsystem) return false;  // a hold key overrides the latch
    auto it = _latched.find(k.subsystem);
    return it != _latched.end() && it->second == k.key;
}

// Who drives a controller right now ("walk (master)", "gait2", "idle", ...);
// *byKey = one of its test keys is in effect.
std::string TestDrive::driverLabel(int subsystem, bool* byKey) const {
    bool key = false;
    for (const TestKey& k : _design.testKeys)
        if (k.subsystem == subsystem && keyActive(k)) key = true;
    if (byKey) *byKey = key;
    const Robot* r = _ed.liveLeader();
    if (!r || !r->controller().active()) return "";
    const BrainTemplate* tpl = r->controller().tpl();
    const int ci = tpl->ctrlIndex(subsystem);
    if (ci < 0) return "";
    const auto& c = tpl->ctrls[ci];
    const RobotBrain::Override o = r->controller().overrideOf(subsystem);
    if (o.idle) return "idle";
    if (o.alt >= 0 && o.alt < (int)c.alternatePaths.size()) return fileStem(c.alternatePaths[o.alt]);
    if (c.switched) {
        const int k = r->controller().activeSkill(subsystem);
        if (k < 0 || k >= (int)c.skillNames.size()) return "idle (no skills)";
        std::string who = c.skillNames[k];
        if (!c.skills[k])
            who += " (untrained)";
        else if (o.skill < 0)
            who += c.masterNet ? " (master)" : " (no master)";
        return who;
    }
    return c.single ? "own network" : "idle (no file)";
}

}  // namespace mech
