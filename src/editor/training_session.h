#pragma once
// Concurrent training sessions: each evolves one network (a TrainTarget) of a
// design snapshot on its own thread, so several skills can train at once while
// the design keeps being edited.
//
// Threading rules:
//  - A session's runner is touched only by its thread, or by the UI thread
//    while holding lockForUi() (or while the session is in the foreground).
//  - The UI reads progress from snapshot(), a copy refreshed after every step.
//  - The editor views a session by swapping its runner into the main view
//    (SessionManager::focus): the session thread idles meanwhile and the
//    editor steps it on the UI thread like its own run.
#include "sim/simulation_runner.h"
#include "sim/champion_replay.h"
#include "robot/controller_layout.h"
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace mech {

struct SessionSnapshot {
    enum class State { Starting, Running, Paused, Done, Stopped, Error };
    State state = State::Starting;
    std::string error;
    int generation = 0, maxGenerations = 0;
    double genTime = 0.0, duration = 0.0;
    bool playback = false;
    bool hasChampion = false;
    double champion = 0.0;
    int championGeneration = -1;
    int championVersion = 0;
    std::vector<GenStats> history;
    std::string savedPath;      // last file the champion was saved to
    int savedVersion = -1;      // championVersion saved there
};
const char* sessionStateName(SessionSnapshot::State s);

class TrainingSession {
public:
    enum class Speed { Realtime, Fast };

    struct Setup {
        RobotDesign design;
        TrainTarget target;
        EvolutionConfig config;
        TerrainDesign terrain;
        std::string slotPath;               // where "Save best" / auto-save write
        std::unique_ptr<INetwork> seed;     // optional: seed the population
        NetworkFileInfo seedInfo;
        std::unique_ptr<INetwork> playback; // set: watch this network, no evolution
        int worldCap = 8;                   // set by SessionManager::start (from the population)
        std::string summary;                // what it runs with (shown in the window)
    };

    TrainingSession(int id, std::string label, Setup setup, Speed speed);
    // Adopt a runner that is already running (the editor's own run).
    TrainingSession(int id, std::string label, SimulationRunner&& running, std::string slotPath, Speed speed);
    ~TrainingSession();  // stops and joins the thread
    TrainingSession(const TrainingSession&) = delete;
    TrainingSession& operator=(const TrainingSession&) = delete;

    int id() const { return _id; }
    const std::string& label() const { return _label; }
    const TrainTarget& target() const { return _target; }
    const std::string& slotPath() const { return _slotPath; }
    const std::string& designName() const { return _designName; }
    // One line: training parameters and course it runs with (UI thread only).
    const std::string& summary() const { return _summary; }
    void setSummary(std::string s) { _summary = std::move(s); }
    // Population worlds the session was given (more robots per world = slower).
    int worldCap() const { return _worldCap; }

    SessionSnapshot snapshot() const;

    Speed speed() const { return _speed.load(); }
    void setSpeed(Speed s) { _speed = s; _cv.notify_all(); }
    bool paused() const { return _paused.load(); }
    void setPaused(bool p);
    bool autoSave() const { return _autoSave.load(); }
    void setAutoSave(bool on) { _autoSave = on; }
    void stopRun();      // ends the run (champion kept)
    void restart();      // runs again from scratch with the same setup (reloads frozen files)

    // Writes the champion to `path` ("" = the slot file).
    bool saveChampion(const std::string& path, std::string* err);
    // Records that champion `version` was saved to `path` (foreground saves by the editor).
    void markSaved(const std::string& path, int version);
    // The slot's file moved (design saved under a new name). UI thread only.
    void setSlotPath(const std::string& path);

    // UI-thread access to a background session's runner (drawing its preview).
    // Asks the thread to pause between steps, so it is never starved.
    std::unique_lock<std::mutex> lockForUi();
    SimulationRunner& runner() { return _runner; }   // hold lockForUi() (or be in the foreground)
    ChampionReplay& replay() { return _replay; }      // UI thread only

    bool inForeground() const { return _foreground; }

    // Foreground: called by the editor after stepping the session's runner itself.
    void afterForegroundStep(SimulationRunner& fg);

private:
    friend class SessionManager;
    void threadMain(int worldCap);
    void refreshSnapshot(const SimulationRunner& r, SessionSnapshot::State s);   // caller holds _mtx
    void maybeAutoSave(SimulationRunner& r);
    SessionSnapshot::State runState(const SimulationRunner& r) const;

    int _id;
    std::string _label;
    TrainTarget _target;
    std::string _slotPath;
    std::string _designName;
    std::string _summary;
    int _worldCap = 0;
    int _worldsReserved = 0;           // worlds it may create (population + validation + replay)
    std::unique_ptr<Setup> _setup;   // consumed by the thread when it starts the run

    SimulationRunner _runner;
    ChampionReplay _replay;

    mutable std::mutex _mtx;             // guards _runner (and the stepping)
    std::condition_variable _cv;
    std::thread _thread;
    std::atomic<bool> _quit{false};
    std::atomic<bool> _paused{false};
    std::atomic<bool> _autoSave{false};
    std::atomic<int> _uiWaiting{0};
    std::atomic<Speed> _speed{Speed::Fast};
    bool _foreground = false;            // runner swapped into the editor (guarded by _mtx)
    bool _restart = false;               // guarded by _mtx
    bool _started = false;               // the run was started (guarded by _mtx)

    mutable std::mutex _snapMtx;         // guards _snap
    SessionSnapshot _snap;
};

class SessionManager {
public:
    // Box2D allows 128 worlds per process; keep a margin for previews/replays.
    static constexpr int kWorldBudget = 120;
    // Sessions get about this many robots per physics world (robots in one world
    // all spawn on top of each other: the broadphase cost grows with its square),
    // up to kMaxSessionWorlds, within what the budget has left.
    static constexpr int kRobotsPerWorld = 10;
    static constexpr int kMaxSessionWorlds = 32;
    static constexpr int kMaxSessions = 8;

    ~SessionManager();

    // Starts a background session; nullptr (and *err) if there is no room.
    TrainingSession* start(std::string label, TrainingSession::Setup setup,
                           TrainingSession::Speed speed, std::string* err);
    // Moves the editor's running main-view run into a new background session.
    TrainingSession* adopt(std::string label, SimulationRunner& fg, std::string slotPath);
    void remove(int id, SimulationRunner& fg);
    void clear(SimulationRunner& fg);

    TrainingSession* find(int id);
    const std::vector<std::unique_ptr<TrainingSession>>& sessions() const { return _sessions; }
    bool empty() const { return _sessions.empty(); }
    int activeCount() const;   // starting / running / paused

    // Main view: swap the session's runner into `fg` (nullptr = back to the
    // editor's own runner). The seed network always stays with `fg`.
    void focus(TrainingSession* s, SimulationRunner& fg);
    TrainingSession* focused() { return _focused; }
    int focusedId() const { return _focused ? _focused->id() : -1; }


    // Sessions training the same slot as `s` (warn: they overwrite each other).
    bool duplicateTarget(const TrainingSession& s) const;

private:
    std::vector<std::unique_ptr<TrainingSession>> _sessions;
    TrainingSession* _focused = nullptr;
    int _nextId = 1;
};

} // namespace mech
