// Test drive: the design runs with every network frozen while hotkeys pick
// which skill / network file drives each controller (RobotDesign::testKeys)
// and RobotDesign::testDefaults says what drives it when no key is active.
// Keys and defaults are edited here, from the test panel, while driving.
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include "robot/robot_brain.h"
#include "util/key_names.h"
#include <GLFW/glfw3.h>
#include <algorithm>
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

std::vector<Editor::TestRow> Editor::testRows(int subsystem) const {
    std::vector<TestRow> rows;
    const DesignSubsystem* s = _design.findSubsystem(subsystem);
    if (!s) return rows;
    const bool switched = s->mode == DesignSubsystem::Mode::Switched;
    auto add = [&](const std::string& label, const std::string& skill, const std::string& net) {
        TestRow r;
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
        for (const TestRow& r : rows)
            if (r.target.skill.empty() && r.target.network == p) return;
        add(fileStem(p), "", p);
    };
    for (const TestKey& k : _design.testKeys)
        if (k.subsystem == subsystem && k.skill.empty()) file(k.network);
    if (const TestDefault* d = _design.testDefaultFor(subsystem))
        if (d->kind == TestDefault::Kind::Network) file(d->network);
    if (_testCapture.active && _testCapture.key.subsystem == subsystem && _testCapture.key.skill.empty())
        file(_testCapture.key.network);  // a file waiting for its key
    return rows;
}

std::string Editor::testKeyLabel(const TestKey& k) const {
    const DesignSubsystem* s = _design.findSubsystem(k.subsystem);
    const std::string what = !k.skill.empty()                                  ? k.skill
                             : !k.network.empty()                              ? fileStem(k.network)
                             : s && s->mode == DesignSubsystem::Mode::Switched ? "master decides"
                                                                               : "own network";
    return (s ? s->name : "?") + ": " + what;
}

std::string Editor::testDefaultLabel(int subsystem) const {
    const DesignSubsystem* s = _design.findSubsystem(subsystem);
    const TestDefault* d = _design.testDefaultFor(subsystem);
    if (!d || d->kind == TestDefault::Kind::Auto)
        return s && s->mode == DesignSubsystem::Mode::Switched ? "Master decides" : "Own network";
    if (d->kind == TestDefault::Kind::Skill) return d->skill;
    if (d->kind == TestDefault::Kind::Network) return fileStem(d->network);
    return "None (idle)";
}

bool Editor::capturingTestKeyFor(const TestKey& target) const {
    return _testCapture.active && _testCapture.key.sameTarget(target);
}

void Editor::cancelTestKeyCapture() {
    _testCapturePrev = _testCapture;  // lets a click on the same key box toggle the capture off
    _testCapture = TestCapture{};
}

bool Editor::testFileUsable(int subsystem, const std::string& path) {
    const DesignSubsystem* s = _design.findSubsystem(subsystem);
    if (!s || path.empty()) return false;
    std::string err;
    const TrainTarget slot{subsystem, TrainTarget::Role::Single, -1};
    if (loadControllerNetwork(path, trainTargetLayout(_design, slot), &err)) return true;
    showToast("Not usable on " + s->name + ": " + err);
    return false;
}

// Result of the network file dialogs opened from the test panel.
bool Editor::testDriveSlotFile(const std::string& spec, const std::string& path) {
    const bool key = spec.rfind("testkey:", 0) == 0, def = spec.rfind("testdefault:", 0) == 0;
    if (!key && !def) return false;
    const int sub = std::atoi(spec.c_str() + (key ? 8 : 12));
    if (!testFileUsable(sub, path)) return true;
    if (key) {
        // The next key press binds the file (Esc cancels).
        TestKey k;
        k.subsystem = sub;
        k.network = path;
        for (const TestKey& o : _design.testKeys)
            if (o.sameTarget(k)) k.hold = o.hold;
        _testCapture = TestCapture{true, k};
    } else {
        TestDefault d;
        d.subsystem = sub;
        d.kind = TestDefault::Kind::Network;
        d.network = path;
        _design.setTestDefault(d);
        refreshTestDrive();
    }
    return true;
}

void Editor::finishTestKeyCapture(int key) {
    TestKey k = _testCapture.key;
    _testCapture = TestCapture{};
    k.key = key;
    auto& keys = _design.testKeys;
    // One binding per key, and one key per target of a controller.
    keys.erase(
        std::remove_if(keys.begin(), keys.end(), [&](const TestKey& o) { return o.key == key || o.sameTarget(k); }),
        keys.end());
    keys.push_back(k);
    dropStaleTestKeys();
    if (!k.network.empty()) refreshTestDrive();  // a new file has to be loaded
    showToast("Test key " + keyName(key) + ": " + testKeyLabel(k) + (k.hold ? " (hold)" : " (latch)"));
}

void Editor::removeTestKey(int key) {
    auto& keys = _design.testKeys;
    keys.erase(std::remove_if(keys.begin(), keys.end(), [&](const TestKey& k) { return k.key == key; }), keys.end());
    dropStaleTestKeys();
}

// Pressed / latched state of keys that are no longer bound.
void Editor::dropStaleTestKeys() {
    auto bound = [&](int key) {
        return std::any_of(_design.testKeys.begin(), _design.testKeys.end(),
                           [&](const TestKey& k) { return k.key == key; });
    };
    for (auto it = _testLatched.begin(); it != _testLatched.end();)
        it = bound(it->second) ? std::next(it) : _testLatched.erase(it);
    _testHeld.erase(std::remove_if(_testHeld.begin(), _testHeld.end(), [&](int k) { return !bound(k); }),
                    _testHeld.end());
}

// The networks of a running test drive, after its files changed (no respawn).
void Editor::refreshTestDrive() {
    if (!isTestDriving()) return;
    if (!_simRunner.refreshTest(_design)) showToast(_simRunner.lastError());
}

// Test-panel buttons: "act:testDrive", "act:testRespawn",
// "act:testKeySet:<sub>:<row>", "act:testKeyHold:<key>", "act:testKeyDel:<key>",
// "act:testKeyFile:<sub>", "act:testDefaultOpen:<sub>",
// "act:testDefault:<sub>:<auto|none|file|row>" (rows as in testRows()).
bool Editor::testDriveAction(const std::string& a) {
    auto starts = [&](const char* p) { return a.rfind(p, 0) == 0; };
    if (!starts("test")) return false;
    const bool busy = _simRunner.isRunning() && !isTestDriving();  // a training run is shown
    if (a == "testDrive") {
        if (isTestDriving())
            stopSimulation();
        else if (busy)
            showToast("Stop the run before starting a test drive");
        else
            startTestDrive();
        return true;
    }
    if (busy) return true;
    if (a == "testRespawn") {
        if (isTestDriving()) resetSimulation();
        return true;
    }
    int sub = 0;
    std::string rest;
    if (starts("testKeySet:") && splitSub(a.substr(11), sub, rest)) {
        const auto rows = testRows(sub);
        const int row = std::atoi(rest.c_str());
        if (row < 0 || row >= (int)rows.size()) return true;
        const bool again = _testCapturePrev.active && _testCapturePrev.key.sameTarget(rows[row].target);
        _testCapturePrev = TestCapture{};
        _testDefaultOpen = -1;
        if (!again) _testCapture = TestCapture{true, rows[row].target};
        return true;
    }
    if (starts("testKeyHold:")) {
        const int key = std::atoi(a.c_str() + 12);
        for (TestKey& k : _design.testKeys)
            if (k.key == key) k.hold = !k.hold;
        dropStaleTestKeys();
        _testLatched.clear();  // a latched key that became a hold key must not stick
        return true;
    }
    if (starts("testKeyDel:")) {
        removeTestKey(std::atoi(a.c_str() + 11));
        return true;
    }
    if (starts("testKeyFile:")) {
        _testDefaultOpen = -1;
        _uiManager.showNetworkSlotDialog("testkey:" + a.substr(12), false);
        return true;
    }
    if (starts("testDefaultOpen:")) {
        const int id = std::atoi(a.c_str() + 16);
        _testDefaultOpen = _testDefaultOpen == id ? -1 : id;
        return true;
    }
    if (starts("testDefault:") && splitSub(a.substr(12), sub, rest)) {
        _testDefaultOpen = -1;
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
            const auto rows = testRows(sub);
            const int row = std::atoi(rest.c_str());
            if (row < 1 || row >= (int)rows.size()) return true;
            d.kind = rows[row].target.skill.empty() ? TestDefault::Kind::Network : TestDefault::Kind::Skill;
            d.skill = rows[row].target.skill;
            d.network = rows[row].target.network;
        }
        _design.setTestDefault(d);
        if (d.kind == TestDefault::Kind::Network) refreshTestDrive();
        return true;
    }
    return true;
}

bool Editor::testDriveActionOn(const std::string& a, bool& on) const {
    auto starts = [&](const char* p) { return a.rfind(p, 0) == 0; };
    if (!starts("test")) return false;
    on = false;
    int sub = 0;
    std::string rest;
    if (a == "testDrive")
        on = isTestDriving();
    else if (starts("testKeySet:") && splitSub(a.substr(11), sub, rest)) {
        // The key box lights up while it waits for a key and while its key drives.
        const auto rows = testRows(sub);
        const int row = std::atoi(rest.c_str());
        if (row >= 0 && row < (int)rows.size())
            on = capturingTestKeyFor(rows[row].target) || (rows[row].target.key && testKeyActive(rows[row].target));
    } else if (starts("testKeyHold:")) {
        const int key = std::atoi(a.c_str() + 12);
        for (const TestKey& k : _design.testKeys)
            if (k.key == key) on = k.hold;
    } else if (starts("testDefaultOpen:")) {
        on = _testDefaultOpen == std::atoi(a.c_str() + 16);
    } else if (starts("testDefault:") && splitSub(a.substr(12), sub, rest)) {
        const TestDefault* d = _design.testDefaultFor(sub);
        const TestDefault::Kind kind = d ? d->kind : TestDefault::Kind::Auto;
        if (rest == "auto")
            on = kind == TestDefault::Kind::Auto;
        else if (rest == "none")
            on = kind == TestDefault::Kind::None;
        else if (rest != "file" && d) {
            const auto rows = testRows(sub);
            const int row = std::atoi(rest.c_str());
            if (row >= 1 && row < (int)rows.size())
                on = (kind == TestDefault::Kind::Skill && rows[row].target.skill == d->skill && !d->skill.empty()) ||
                     (kind == TestDefault::Kind::Network && rows[row].target.skill.empty() &&
                      rows[row].target.network == d->network);
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Running
// ---------------------------------------------------------------------------

void Editor::startTestDrive() {
    backToDesign();
    _uiManager.applyEditBuffer();
    storeSkillFitness();
    EvolutionConfig cfg = _simParams.toEvolutionConfig();
    cfg.gravity = Vec2(0, _simParams.gravityY);
    cfg.env.procedural = false;  // the course as shown
    _simRunner.setTerrain(_terrain);
    if (!fitMainRunToWorldBudget(cfg)) return;
    _simRunner.startTest(_design, cfg);
    _testLatched.clear();
    _testHeld.clear();
    _testCapture = TestCapture{};
    _testDefaultOpen = -1;
    if (!_simRunner.isRunning()) {
        if (!_simRunner.lastError().empty()) showToast(_simRunner.lastError());
        return;
    }
    const auto& tpl = _simRunner.brainTemplate();
    if (tpl && !tpl->warnings.empty()) showToast(tpl->warnings.front());
}

bool Editor::testDriveKey(int key, int action) {
    if (!isTestDriving() || _uiManager.isEditingAny()) return false;
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        // Esc closes the default chooser, then drops the latched keys, then ends the test drive.
        if (_testDefaultOpen >= 0) {
            _testDefaultOpen = -1;
            return true;
        }
        if (!_testLatched.empty()) {
            _testLatched.clear();
            return true;
        }
        stopSimulation();
        return true;
    }
    const TestKey* tk = nullptr;
    for (const TestKey& k : _design.testKeys)
        if (k.key == key) tk = &k;
    if (!tk) return false;
    if (action != GLFW_PRESS) return true;  // repeats must not toggle latches
    if (tk->hold) {
        _testHeld.erase(std::remove(_testHeld.begin(), _testHeld.end(), key), _testHeld.end());
        _testHeld.push_back(key);
    } else {
        auto it = _testLatched.find(tk->subsystem);
        if (it != _testLatched.end() && it->second == key)
            _testLatched.erase(it);  // same key again: release
        else
            _testLatched[tk->subsystem] = key;
    }
    return true;
}

bool Editor::onTestKeyCapture(int key, int action) {
    if (!_testCapture.active) return false;
    if (action != GLFW_PRESS) return true;
    if (key == GLFW_KEY_ESCAPE) {
        _testCapture = TestCapture{};
        showToast("Test key not changed");
        return true;
    }
    if (key == GLFW_KEY_BACKSPACE || key == GLFW_KEY_DELETE) {
        // Clear the binding of the target being edited.
        const TestKey want = _testCapture.key;
        _testCapture = TestCapture{};
        auto& keys = _design.testKeys;
        keys.erase(std::remove_if(keys.begin(), keys.end(), [&](const TestKey& o) { return o.sameTarget(want); }),
                   keys.end());
        dropStaleTestKeys();
        showToast("Test key removed");
        return true;
    }
    if (reservedKey(key)) {
        showToast("R respawns the robot; pick another key");
        return true;
    }
    if (!bindableKey(key)) {
        showToast("Use a letter, digit, arrow, F-key or keypad digit (Esc cancels)");
        return true;
    }
    finishTestKeyCapture(key);
    return true;
}

// Defaults + key state -> per-controller overrides, every frame before stepping.
void Editor::updateTestDrive() {
    if (!isTestDriving()) {
        _testHeld.clear();
        _testLatched.clear();
        _testDefaultOpen = -1;
        // Keys are only bound from the test panel (a file key's dialog may still be open).
        if (_testCapture.active && !_uiManager.isEditingAny()) _testCapture = TestCapture{};
        return;
    }
    const auto& tpl = _simRunner.brainTemplate();
    if (!tpl || tpl->classic) return;
    // A hold key counts while it is physically down (polled, so a release
    // while the window lost focus never sticks).
    GLFWwindow* win = _renderer.window();
    const bool typing = _uiManager.isEditingAny();
    _testHeld.erase(std::remove_if(_testHeld.begin(), _testHeld.end(),
                                   [&](int key) {
                                       const bool aid =
                                           std::find(_debugDown.begin(), _debugDown.end(), key) != _debugDown.end();
                                       return typing || (!aid && glfwGetKey(win, key) != GLFW_PRESS);
                                   }),
                    _testHeld.end());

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
    for (auto it = _testLatched.begin(); it != _testLatched.end();) {
        const TestKey* k = binding(it->second);
        if (!k || k->hold || k->subsystem != it->first) {
            it = _testLatched.erase(it);
            continue;
        }
        apply(*k);
        ++it;
    }
    for (int key : _testHeld)  // later presses win
        if (const TestKey* k = binding(key)) apply(*k);
    _simRunner.setManualOverrides(ovr);
}

bool Editor::testKeyActive(const TestKey& k) const {
    if (!isTestDriving()) return false;
    if (k.hold) {
        // The last held key of the controller drives it.
        for (auto it = _testHeld.rbegin(); it != _testHeld.rend(); ++it)
            for (const TestKey& o : _design.testKeys)
                if (o.key == *it && o.subsystem == k.subsystem) return o.key == k.key;
        return false;
    }
    for (int key : _testHeld)
        for (const TestKey& o : _design.testKeys)
            if (o.key == key && o.subsystem == k.subsystem) return false;  // a hold key overrides the latch
    auto it = _testLatched.find(k.subsystem);
    return it != _testLatched.end() && it->second == k.key;
}

// Who drives a controller right now ("walk (master)", "gait2", "idle", ...);
// *byKey = one of its test keys is in effect.
std::string Editor::testDriverLabel(int subsystem, bool* byKey) const {
    bool key = false;
    for (const TestKey& k : _design.testKeys)
        if (k.subsystem == subsystem && testKeyActive(k)) key = true;
    if (byKey) *byKey = key;
    const Robot* r = liveLeader();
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
