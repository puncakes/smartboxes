// Concurrent training sessions (see training_session.h for the threading rules).
#include "training/training_session.h"
#include "physics/physics.h"
#include <algorithm>
#include <chrono>

namespace mech {

const char* sessionStateName(SessionSnapshot::State s) {
    switch (s) {
        case SessionSnapshot::State::Starting: return "starting";
        case SessionSnapshot::State::Running: return "running";
        case SessionSnapshot::State::Paused: return "paused";
        case SessionSnapshot::State::Done: return "done";
        case SessionSnapshot::State::Stopped: return "stopped";
        case SessionSnapshot::State::Error: return "error";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// TrainingSession
// ---------------------------------------------------------------------------

TrainingSession::TrainingSession(int id, std::string label, Setup setup, Speed speed)
    : _id(id), _label(std::move(label)), _target(setup.target), _slotPath(setup.slotPath),
      _designName(setup.design.name), _summary(setup.summary), _setup(std::make_unique<Setup>(std::move(setup))) {
    _speed = speed;
    _runner.setQuiet(true);
    const int cap = _setup->worldCap;
    _worldCap = cap;
    {
        SimulationRunner probe;
        probe.setWorldCap(cap);
        _worldsReserved = probe.worldsNeeded(_setup->config) + 1;  // + its replay world
    }
    _thread = std::thread([this, cap] { threadMain(cap); });
}

TrainingSession::TrainingSession(int id, std::string label, SimulationRunner&& running, std::string slotPath,
                                 Speed speed)
    : _id(id), _label(std::move(label)), _slotPath(std::move(slotPath)), _runner(std::move(running)) {
    _speed = speed;
    _target = _runner.trainTarget();
    _designName = _runner.design().name;
    _runner.setQuiet(true);
    _started = true;
    refreshSnapshot(_runner, runState(_runner));
    if (!_runner.isPlayback()) {  // what restart() runs again
        _setup = std::make_unique<Setup>();
        _setup->design = _runner.design();
        _setup->target = _runner.trainTarget();
        _setup->config = _runner.config();
        _setup->terrain = _runner.terrain();
        _setup->slotPath = _slotPath;
    }
    const int cap = _runner.worldCap();
    _worldCap = cap;
    _thread = std::thread([this, cap] { threadMain(cap); });
}

TrainingSession::~TrainingSession() {
    {
        std::lock_guard<std::mutex> lk(_mtx);
        _quit = true;
    }
    _cv.notify_all();
    if (_thread.joinable()) _thread.join();
}

SessionSnapshot TrainingSession::snapshot() const {
    std::lock_guard<std::mutex> lk(_snapMtx);
    return _snap;
}

SessionSnapshot::State TrainingSession::runState(const SimulationRunner& r) const {
    if (r.isRunning()) return _paused ? SessionSnapshot::State::Paused : SessionSnapshot::State::Running;
    if (!_started) return SessionSnapshot::State::Starting;
    if (!r.lastError().empty() && !r.champion()) return SessionSnapshot::State::Error;
    const int maxGen = r.config().generations;
    return (maxGen > 0 && r.generation() >= maxGen) ? SessionSnapshot::State::Done : SessionSnapshot::State::Stopped;
}

void TrainingSession::refreshSnapshot(const SimulationRunner& r, SessionSnapshot::State s) {
    std::lock_guard<std::mutex> lk(_snapMtx);
    _snap.state = s;
    if (s == SessionSnapshot::State::Error) _snap.error = r.lastError();
    _snap.generation = r.generation();
    _snap.maxGenerations = r.config().generations;
    _snap.genTime = r.genTime();
    _snap.duration = r.config().duration;
    _snap.playback = r.isPlayback();
    _snap.hasChampion = r.champion() != nullptr;
    _snap.champion = r.championFitness();
    _snap.championGeneration = r.championGeneration();
    _snap.championVersion = r.championVersion();
    if (_snap.history.size() != r.history().size()) _snap.history = r.history();
}

void TrainingSession::maybeAutoSave(SimulationRunner& r) {
    if (!_autoSave || _slotPath.empty() || !r.champion()) return;
    int saved;
    {
        std::lock_guard<std::mutex> lk(_snapMtx);
        saved = _snap.savedVersion;
    }
    if (saved == r.championVersion()) return;
    std::string err;
    if (r.saveChampion(_slotPath, &err)) {
        std::lock_guard<std::mutex> lk(_snapMtx);
        _snap.savedPath = _slotPath;
        _snap.savedVersion = r.championVersion();
    }
}

void TrainingSession::threadMain(int worldCap) {
    using clock = std::chrono::steady_clock;
    // Each session draws its own random numbers (mutation, sampling).
    rng.seed(0x9E3779B97F4A7C15ULL ^ ((uint64_t)_id * 0xBF58476D1CE4E5B9ULL) ^
             (uint64_t)clock::now().time_since_epoch().count());

    std::unique_lock<std::mutex> lk(_mtx);
    auto startRun = [&] {
        Setup& s = *_setup;
        _runner.setWorldCap(worldCap);
        _runner.setTerrain(s.terrain);
        _runner.setTrainTarget(s.target);
        if (s.seed) _runner.setSeedNetwork(s.seed->clone(), s.seedInfo);
        if (s.playback)
            _runner.startPlayback(s.design, s.config, s.playback->clone());
        else
            _runner.startPopulation(s.design, s.config);
        _started = true;
        refreshSnapshot(_runner, runState(_runner));
    };
    if (_setup && !_started && !_quit) startRun();  // adopted runs are already going

    auto next = clock::now();
    auto lastYield = clock::now();
    int batch = 4;  // Fast: steps per stepBatch() call, adapted below
    while (!_quit) {
        // Idle while paused, finished, or swapped into the editor's main view.
        _cv.wait(lk, [&] {
            return _quit || _restart || (!_foreground && !_paused && _runner.isRunning() && _uiWaiting == 0);
        });
        if (_quit) break;
        if (_restart) {
            _restart = false;
            if (_setup) {
                _runner.stop();
                startRun();
            } else if (_runner.isRunning())
                _runner.reset();
            next = clock::now();
            continue;
        }
        const double dt = _runner.config().timeStep;
        if (_speed == Speed::Fast) {
            // Several steps per parallel pass (fewer fork-joins), sized to ~2 ms
            // so the UI (lockForUi) and pause still get in quickly.
            const auto t0 = clock::now();
            _runner.stepBatch(batch);
            const double ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
            if (ms < 1.0 && batch < 64)
                batch *= 2;
            else if (ms > 4.0 && batch > 1)
                batch /= 2;
        } else {
            _runner.step(dt);
        }
        refreshSnapshot(_runner, runState(_runner));
        maybeAutoSave(_runner);

        const auto now = clock::now();
        if (_speed == Speed::Realtime) {
            next += std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(dt));
            if (next < now - std::chrono::milliseconds(250)) next = now;  // fell behind: don't race
            lk.unlock();
            std::this_thread::sleep_until(next);
            lk.lock();
        } else if (now - lastYield > std::chrono::milliseconds(4)) {
            // Fast: run flat out, but let the UI in now and then.
            lastYield = now;
            next = now;
            lk.unlock();
            std::this_thread::yield();
            lk.lock();
        }
    }
}

void TrainingSession::setPaused(bool p) {
    {
        std::lock_guard<std::mutex> lk(_mtx);
        _paused = p;
        if (!_foreground) refreshSnapshot(_runner, runState(_runner));
    }
    _cv.notify_all();
}

void TrainingSession::stopRun() {
    {
        std::lock_guard<std::mutex> lk(_mtx);
        if (_foreground) return;  // the editor stops its main view itself
        _runner.stop();
        refreshSnapshot(_runner, runState(_runner));
    }
    _cv.notify_all();
}

void TrainingSession::restart() {
    {
        std::lock_guard<std::mutex> lk(_mtx);
        if (_foreground) return;
        _restart = true;
        _paused = false;
        std::lock_guard<std::mutex> sl(_snapMtx);
        _snap.state = SessionSnapshot::State::Starting;
        _snap.history.clear();
        _snap.savedVersion = -1;
    }
    _cv.notify_all();
}

bool TrainingSession::saveChampion(const std::string& path, std::string* err) {
    const std::string p = path.empty() ? _slotPath : path;
    if (p.empty()) {
        if (err) *err = "this slot has no file";
        return false;
    }
    std::lock_guard<std::mutex> lk(_mtx);
    if (_foreground) {
        if (err) *err = "session is in the main view";
        return false;
    }
    if (!_runner.saveChampion(p, err)) return false;
    std::lock_guard<std::mutex> sl(_snapMtx);
    _snap.savedPath = p;
    _snap.savedVersion = _runner.championVersion();
    return true;
}

void TrainingSession::markSaved(const std::string& path, int version) {
    std::lock_guard<std::mutex> sl(_snapMtx);
    _snap.savedPath = path;
    _snap.savedVersion = version;
}

void TrainingSession::setSlotPath(const std::string& path) {
    auto lk = lockForUi();  // maybeAutoSave reads it on the session thread
    _slotPath = path;
}

std::unique_lock<std::mutex> TrainingSession::lockForUi() {
    ++_uiWaiting;
    std::unique_lock<std::mutex> lk(_mtx);
    --_uiWaiting;
    // Wake the thread once the UI is done (it may be waiting for _uiWaiting == 0).
    _cv.notify_all();
    return lk;
}

void TrainingSession::afterForegroundStep(SimulationRunner& fg) {
    refreshSnapshot(fg, runState(fg));
    maybeAutoSave(fg);
}

// ---------------------------------------------------------------------------
// SessionManager
// ---------------------------------------------------------------------------

SessionManager::~SessionManager() {
    // Sessions join their threads; a focused one still has the editor's runner
    // swapped in, but the editor is going away too.
    _focused = nullptr;
    _sessions.clear();
}

TrainingSession* SessionManager::start(std::string label, TrainingSession::Setup setup, TrainingSession::Speed speed,
                                       std::string* err) {
    if (activeCount() >= kMaxSessions) {
        if (err) *err = "at most " + std::to_string(kMaxSessions) + " sessions can train at once";
        return nullptr;
    }
    // Sessions still starting have not built their worlds yet: keep room for them.
    int reserved = 0;
    for (auto& s : _sessions)
        if (s->snapshot().state == SessionSnapshot::State::Starting) reserved += s->_worldsReserved;
    const int free = kWorldBudget - PhysicsWorld::liveCount() - reserved;
    // Population worlds: ~kRobotsPerWorld robots each, shrunk to what is free
    // after its validation worlds and replay world.
    const int pop = std::max(1, setup.config.population);
    const int want = std::clamp((pop + kRobotsPerWorld - 1) / kRobotsPerWorld, 1, kMaxSessionWorlds);
    SimulationRunner probe;
    probe.setWorldCap(want);
    const int extra = probe.worldsNeeded(setup.config) + 1 - std::min(pop, want);  // validation + replay
    const int cap = std::min(want, free - extra);
    if (cap < 1) {
        if (err)
            *err = "no physics worlds left (" + std::to_string(std::max(0, free)) + " free): stop or close a session";
        return nullptr;
    }
    setup.worldCap = cap;
    _sessions.push_back(std::make_unique<TrainingSession>(_nextId++, std::move(label), std::move(setup), speed));
    return _sessions.back().get();
}

TrainingSession* SessionManager::adopt(std::string label, SimulationRunner& fg, std::string slotPath) {
    SimulationRunner moved;
    std::swap(moved, fg);
    fg.swapSeed(moved);  // the loaded seed network stays with the main view
    _sessions.push_back(std::make_unique<TrainingSession>(_nextId++, std::move(label), std::move(moved),
                                                          std::move(slotPath), TrainingSession::Speed::Fast));
    return _sessions.back().get();
}

void SessionManager::focus(TrainingSession* s, SimulationRunner& fg) {
    if (s == _focused) return;
    if (_focused) {
        TrainingSession* old = _focused;
        {
            std::lock_guard<std::mutex> lk(old->_mtx);
            std::swap(old->_runner, fg);
            fg.swapSeed(old->_runner);
            old->_runner.setQuiet(true);
            old->_foreground = false;
            old->refreshSnapshot(old->_runner, old->runState(old->_runner));
        }
        old->_cv.notify_all();
        _focused = nullptr;
    }
    if (s) {
        std::lock_guard<std::mutex> lk(s->_mtx);
        std::swap(s->_runner, fg);
        fg.swapSeed(s->_runner);
        fg.setQuiet(false);
        s->_foreground = true;
        _focused = s;
    }
}

void SessionManager::remove(int id, SimulationRunner& fg) {
    auto it = std::find_if(_sessions.begin(), _sessions.end(), [id](auto& s) { return s->id() == id; });
    if (it == _sessions.end()) return;
    if (it->get() == _focused) focus(nullptr, fg);
    _sessions.erase(it);
}

void SessionManager::clear(SimulationRunner& fg) {
    focus(nullptr, fg);
    _sessions.clear();
}

TrainingSession* SessionManager::find(int id) {
    for (auto& s : _sessions)
        if (s->id() == id) return s.get();
    return nullptr;
}

int SessionManager::activeCount() const {
    int n = 0;
    for (auto& s : _sessions) {
        const auto st = s->snapshot().state;
        if (st == SessionSnapshot::State::Starting || st == SessionSnapshot::State::Running ||
            st == SessionSnapshot::State::Paused)
            ++n;
    }
    return n;
}

bool SessionManager::duplicateTarget(const TrainingSession& s) const {
    if (s.slotPath().empty()) return false;
    for (auto& o : _sessions) {
        if (o.get() == &s || o->slotPath() != s.slotPath()) continue;
        const auto st = o->snapshot().state;
        if (st == SessionSnapshot::State::Running || st == SessionSnapshot::State::Paused ||
            st == SessionSnapshot::State::Starting)
            return true;
    }
    return false;
}

}  // namespace mech
