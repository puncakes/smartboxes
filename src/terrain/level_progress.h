#pragma once

#include "terrain/level_data.h"
#include <cstdint>
#include <vector>

namespace mech {

// Bounding circle of one robot part (item pickups).
struct LevelProbe {
    Vec2 pos;
    double radius = 0.0;
};

// One robot's state in a level: items collected, objectives completed and whether it has won or
// lost. Owned by the Robot and advanced once per physics step from the robot's own bodies only, so
// robots sharing a world (a training population) never see each other's pickups, and batched
// stepping gives the same result as single steps.
class LevelProgress {
public:
    enum class Outcome { Running, Won, Lost };
    // CargoLost: too few crates are left for a Deliver / Protect objective that is needed to win.
    enum class LoseReason { None, Fell, Hazard, Timeout, Destroyed, CargoLost };

    // Start over on `level` (copied; killY = the terrain's) with the chest at chestPos.
    void begin(const LevelData& level, double killY, Vec2 chestPos);
    // False on a plain terrain: nothing is tracked and the outcome stays Running.
    bool active() const { return _active; }
    // One physics step. Does nothing once the outcome is decided.
    void step(double dt, Vec2 chestPos, const std::vector<LevelProbe>& parts);
    // Time ran out (the attempt's duration, for levels without a time limit of their own). That
    // wins a level whose only open objectives are Protect ones.
    void timeOut();

    Outcome outcome() const { return _outcome; }
    LoseReason loseReason() const { return _reason; }
    double time() const { return _time; }  // level time; stops when the outcome is decided

    // Where the robot is sent: the player's waypoint while there is one, else the current
    // objective's zone centre or the nearest item left. Drives the goal compass. False when
    // there is nothing to go to.
    bool hasTarget() const { return _hasWaypoint || _hasTarget; }
    Vec2 target() const { return _hasWaypoint ? _waypoint : _target; }

    // ---- Assists (attempts only: training never calls these) ----
    // Waypoint: overrides target() until a part of the robot comes within kWaypointRadius, the
    // level is decided or it is cleared. It never changes progress().
    void setWaypoint(Vec2 p);
    void clearWaypoint() { _hasWaypoint = false; }
    bool hasWaypoint() const { return _hasWaypoint; }
    Vec2 waypoint() const { return _waypoint; }
    // More time on a level with a time limit.
    void addTime(double seconds) { _extraTime += seconds; }
    double extraTime() const { return _extraTime; }
    // Index (in level().zones) of the checkpoint zone the chest was in last; -1 = none yet.
    int lastCheckpoint() const { return _checkpoint; }
    // [0, 1], never decreases: completed required objectives plus how far along the current one
    // is (closeness to its target, items so far, time served). Items collected / total on a
    // course without objectives. The dense training signal of the "Objective Progress" term.
    double progress() const { return _progress; }

    // ---- Enemies (this robot's own copies) ----
    int enemyCount() const { return (int)_level.enemies.size(); }
    // There (not waiting for an event to show it, not hidden by one) and not destroyed.
    bool enemyAlive(size_t i) const { return i < _enemyHp.size() && _enemyHere[i] && _enemyHp[i] > 0.0; }
    // False while an event has yet to show it (or has hidden it): it is not drawn, not sensed, not shot.
    bool enemyHere(size_t i) const { return i < _enemyHere.size() && _enemyHere[i]; }
    double enemyHp(size_t i) const { return i < _enemyHp.size() ? _enemyHp[i] : 0.0; }
    // Drones move: their patrol starts when they appear.
    // Where it is now: its own motion (a drone's patrol) plus where events have moved it to.
    Vec2 enemyPos(size_t i) const { return _level.enemies[i].posAt(_time - _enemyBorn[i]) + enemyOffset(i); }
    int enemiesDestroyed() const { return _destroyed; }
    double damageDealt() const { return _damageDealt; }  // hit points taken off enemies so far
    double enemyHpTotal() const { return _enemyHpTotal; }
    int nearestEnemy(Vec2 from) const;  // alive; -1 if none
    // A shot from `from` along the unit vector `dir`, reaching at most maxDist (the caller has
    // already cut it at the terrain): distance to the first live enemy on it, or -1. index: which.
    double enemyOnRay(Vec2 from, Vec2 dir, double maxDist, int* index = nullptr) const;
    void damageEnemy(int index, double damage);
    // Enemy fire is resolved by the robot (it owns the parts and can test the line of sight):
    // ready = alive, armed and its cooldown has run out; enemyFired() restarts the cooldown.
    bool enemyReady(size_t i) const;
    void enemyFired(size_t i);
    // The robot's chest was destroyed: the level is lost.
    void robotDestroyed();
    // Air-strike assist: kAirStrikeDamage to every enemy within kAirStrikeRadius. Returns how many.
    int airStrike(Vec2 at);
    bool hasStrike() const { return _strikeTime >= 0.0; }
    Vec2 strikePos() const { return _strikePos; }
    double strikeAge() const { return _time - _strikeTime; }  // level seconds since it hit

    // ---- Props (this robot's own copies; their bodies belong to the Robot) ----
    // The robot mirrors its prop bodies here before every step() (setPropPose) and moves the
    // platforms and doors to propGoal(). Objectives and drawing read the mirrored state.
    int propCount() const { return (int)_level.props.size(); }
    Vec2 propPos(size_t i) const { return _propPos[i]; }
    double propAngle(size_t i) const { return _propAngle[i]; }
    void setPropPose(size_t i, Vec2 pos, double angle);
    // A crate that was shot to pieces or fell out of the level is gone for good.
    bool propAlive(size_t i) const { return i < _propAlive.size() && _propAlive[i]; }
    double propHp(size_t i) const { return i < _propHp.size() ? _propHp[i] : 0.0; }
    void damageProp(size_t i, double damage);  // crates with hit points only
    bool doorOpen(size_t i) const { return i < _doorOpen.size() && _doorOpen[i]; }
    // Where a platform or door belongs right now (a crate: where it is).
    Vec2 propGoal(size_t i) const;
    int cratesAlive() const { return _cratesAlive; }
    int cratesIn(const LevelZone& zone) const;  // live crates whose centre is inside
    bool zonePressed(const LevelZone& zone, Vec2 chestPos) const;  // by the chest or a live crate

    int itemsCollected() const { return _collectedCount; }
    int itemsTotal() const { return (int)_level.items.size(); }
    bool itemCollected(size_t i) const { return i < _collected.size() && _collected[i]; }
    bool itemHere(size_t i) const { return i < _itemHere.size() && _itemHere[i]; }  // see enemyHere

    // ---- Events (terrain/level_events.h) ----
    int eventCount() const { return (int)_level.events.size(); }
    int eventsFired() const { return _eventsFired; }  // events that have fired at least once
    // Presentation actions (camera, dialog, ...) that came due, in order: they change nothing here.
    // Whoever shows this robot plays them; everyone else ignores them.
    struct Cue {
        double time = 0.0;  // level time it came due
        int event = 0, action = 0;  // indices into level().events / its actions
    };
    const std::vector<Cue>& cues() const { return _cues; }
    // ---- A player's character in a location (game/explore.h). A robot's run uses neither, and
    // then everything behaves exactly as without them. ----
    // The character uses the story actor / zone / scenery object `id`: the Interact events about
    // it fire. Returns how many did.
    int interact(LevelAction::Target kind, int id);
    // Story conditions are judged outside (nothing here knows a story): an event that is not
    // allowed does not fire until it is. Every event is allowed until told otherwise.
    void setEventAllowed(size_t i, bool allowed);
    bool objectiveDone(size_t i) const { return i < _done.size() && _done[i]; }
    int requiredDone() const;
    int requiredTotal() const { return _required; }
    const LevelData& level() const { return _level; }

private:
    LevelData _level;
    bool _active = false;
    double _killY = -1e300;
    int _required = 0;
    Outcome _outcome = Outcome::Running;
    LoseReason _reason = LoseReason::None;
    double _time = 0.0;
    std::vector<uint8_t> _collected;  // parallel to _level.items
    int _collectedCount = 0;
    std::vector<uint8_t> _done;  // parallel to _level.objectives
    std::vector<double> _dwell;  // StayInZone: unbroken seconds inside
    bool _hasTarget = false;
    Vec2 _target;
    int _targetKey = -1;  // objective / item the target belongs to
    double _legStart = 1.0;  // distance to the target when it became the target
    double _progress = 0.0;
    bool _hasWaypoint = false;
    Vec2 _waypoint;
    double _extraTime = 0.0;
    int _checkpoint = -1;
    std::vector<double> _enemyHp;  // parallel to _level.enemies; <= 0: destroyed
    std::vector<double> _enemyCool;  // s until it may shoot again
    int _destroyed = 0;
    double _damageDealt = 0.0, _enemyHpTotal = 0.0;
    Vec2 _strikePos;
    double _strikeTime = -1.0;
    std::vector<Vec2> _propPos;  // parallel to _level.props
    std::vector<double> _propAngle;
    std::vector<double> _propHp;  // crates with hit points
    std::vector<uint8_t> _propAlive;
    std::vector<uint8_t> _doorOpen;
    int _cratesAlive = 0;
    // Events. Without any, every enemy and item is "here" from the start and none of the rest is used.
    std::vector<uint8_t> _enemyHere, _itemHere;  // parallel to _level.enemies / items
    std::vector<double> _enemyBorn;  // level time it appeared
    // MoveEnemy: the enemy's base position is shifted from `from` to `to` (offsets from where it was
    // authored) between `start` and `start + seconds`. A function of level time only.
    struct EnemyMove {
        Vec2 from, to;
        double start = 0.0, seconds = 0.0;
    };
    std::vector<EnemyMove> _enemyMove;
    Vec2 enemyOffset(size_t i) const;
    struct EventState {
        int tries = 0;  // firings so far, whether or not their chance came up
        int ran = 0;  // firings that happened
        int seen = 0;  // EventDone: firings of the watched event already answered
        double next = 0.0;  // Every: when it is due
        bool was = false;  // the trigger's condition at the last step (it fires on the change)
    };
    std::vector<EventState> _events;  // parallel to _level.events
    struct Pending {
        double at = 0.0;
        int event = 0, action = 0;
    };
    std::vector<Pending> _pending;  // delayed actions, in the order they were queued
    struct SpawnerState {
        std::vector<int> members;  // indices into _level.enemies / items, in the order they appear
        int next = 0;  // members[next] is the next one to show
        double due = 0.0;  // its own schedule
    };
    std::vector<SpawnerState> _spawners;  // parallel to _level.spawners
    int _eventsFired = 0;
    std::vector<Cue> _cues;
    std::vector<char> _eventBlocked;  // parallel to _level.events once setEventAllowed was called; else empty

    void stepEvents(Vec2 chestPos);
    bool eventCondition(const LevelEvent& e, Vec2 chestPos) const;
    void fireEvent(size_t i);
    void runAction(size_t event, size_t action);
    void showEnemy(size_t i);
    void showItem(size_t i);
    bool spawnFrom(size_t spawner);  // false: it has none left
    int spawnerAlive(size_t spawner) const;

    void win();
    void loseCrate(size_t i);
    void settleProtect();  // decide the Protect objectives that are still open
    bool onlyProtectLeft() const;  // every open required objective is a Protect one (and there is one)
    void clockRanOut();
    int nearestCrate(Vec2 from, const LevelZone& outside) const;  // alive, not inside that zone; -1 if none
    void lose(LoseReason why);
    int nearestItem(Vec2 from) const;  // uncollected; -1 if none
    void updateObjectives(double dt, Vec2 chestPos);
    void updateTarget(Vec2 chestPos);  // target + progress
};

const char* loseReasonName(LevelProgress::LoseReason r);  // "fell", "hazard", "timeout", "destroyed", "cargo"

}  // namespace mech
