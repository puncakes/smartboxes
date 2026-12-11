#pragma once
#include "robot/robot_design.h"
#include <map>
#include <string>
#include <vector>

namespace mech {

class Editor;
class SimulationRunner;
struct TerrainDesign;
class UIManager;

// Test drive: the design runs with every network frozen while hotkeys (RobotDesign::testKeys)
// pick which skill / network file drives each controller; RobotDesign::testDefaults drives it
// otherwise. Keys and defaults are edited from the test panel while driving ("act:test*" buttons).
// Only a test drive sets RobotBrain overrides; training never does.
class TestDrive {
public:
    TestDrive(Editor& editor, RobotDesign& design, SimulationRunner& runner, UIManager& ui)
        : _ed(editor), _design(design), _simRunner(runner), _uiManager(ui) {}

    // attempt: a judged run at the terrain's objectives (SimulationRunner::startAttempt) instead
    // of a free drive. The test keys only work in it when the level's control mode is Piloted.
    // level: the terrain to attempt instead of the workshop's (the game's levels; left unchanged).
    void start(bool attempt = false, const TerrainDesign* level = nullptr);
    bool isDriving() const;
    bool isAttempt() const;
    bool keysAllowed() const;  // false in an attempt at a level that is not piloted
    // The design an attempt runs: as edited, with the network loaded in the editor (File > Load /
    // Save Network) standing in for the train target's slot while that has no file of its own.
    RobotDesign attemptDesign() const;
    // Seed of the next attempt's level variation; 0 = pick one by the clock (--attempt-seed sets it,
    // so screenshots repeat). "Try again" moves on to the next seed either way.
    uint64_t attemptSeed = 0;
    // Left click on the course during an attempt, at the robots' depth: places a waypoint while
    // the level has waypoint assists left. True = the click was an assist (or a refused one).
    bool canvasClick(Vec2 world);
    // Air strike armed ("act:testAssist:air_strike"): the next click on the course drops it. On a level
    // without waypoints a click is an air strike anyway.
    bool strikeArmed() const { return _strikeArmed; }
    void update();  // per frame: defaults + keys -> manual overrides
    void refresh();  // reload the running test's networks (after keys / defaults changed)

    // What a controller's keys can pick, in panel order: row 0 = auto (master decides / own
    // network), then its skills, then its network files. target.key is 0 while the row has no key.
    struct Row {
        std::string label;
        TestKey target;
    };
    std::vector<Row> rows(int subsystem) const;
    std::string keyLabel(const TestKey& k) const;  // "main: walk"
    std::string defaultLabel(int subsystem) const;  // "Master decides", "walk", "None (idle)"
    std::string driverLabel(int subsystem, bool* byKey) const;  // who drives it right now
    bool keyActive(const TestKey& k) const;  // driving right now
    int defaultChooser() const { return _defaultOpen; }  // controller whose list is open (-1)

    // Binding a key: the next key press is captured for the row that asked.
    bool capturingKey() const { return _capture.active; }
    bool capturingKeyFor(const TestKey& target) const;
    void cancelKeyCapture();

    // Keyboard hooks; true = consumed.
    bool onKeyCapture(int key, int action);
    bool onKey(int key, int action);
    // Test panel buttons ("act:test*"); true = handled.
    bool action(const std::string& a);
    bool actionOn(const std::string& a, bool& on) const;
    // Result of the file dialog opened for a key / default; true = the spec was a test-drive one.
    bool chooseFile(const std::string& spec, const std::string& path);
    // After a design edit: drop keys and defaults that point at controllers / skills that are gone.
    void dropStaleKeys();

    std::vector<int> debugDown;  // --screenshot-test: keys pressed by the test aid (stay down)

private:
    bool _strikeArmed = false;
    bool _shellLevel = false;  // the attempt runs on a level of the game shell, not on the workshop's terrain
    bool _winNoted = false;  // this attempt's win was reported to the terrain editor
    Editor& _ed;
    RobotDesign& _design;
    SimulationRunner& _simRunner;
    UIManager& _uiManager;

    struct Capture {
        bool active = false;
        TestKey key;
    };
    Capture _capture;  // waiting for the key to bind (key.key = 0)
    Capture _capturePrev;  // capture cancelled by the current mouse click
    int _defaultOpen = -1;  // controller whose default list is open
    std::map<int, int> _latched;  // controller (subsystem id) -> latched key
    std::vector<int> _held;  // hold keys down, in press order

    bool fileUsable(int subsystem, const std::string& path);  // toasts why not
    void finishKeyCapture(int key);
    void removeKey(int key);
};

}  // namespace mech
