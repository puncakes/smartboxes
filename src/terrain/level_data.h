#pragma once

#include "mech_math.h"
#include "terrain/level_shop.h"
#include "terrain/level_talk.h"
#include <cstdint>
#include <string>
#include <vector>

namespace mech {

// ---------------------------------------------------------------------------
// What turns a terrain into a level (or a training course with the same building blocks):
// zones, collectible items, enemies, props and the objectives that use them. Zones, items and
// enemies are not physics: every robot tracks its own LevelProgress against these shapes, so a whole
// population can share one world. Props are physics bodies, one private copy per robot.
// ---------------------------------------------------------------------------

// Axis-aligned box region, tested against a robot's chest.
struct LevelZone {
    // Hazard: entering it loses the level. Switch: pressed while the chest or a crate is inside
    // (it opens the doors that name it). Trigger: nothing by itself; events name it (ZoneEntered).
    // Exit, Interact: for the player's character in a location (game/explore.h); a robot's run
    // ignores them. Exit: a door, used with [E]: `target` says where it leads, `name` is what other
    // doors call it (arriving by "town#gate" puts the character at the exit named "gate").
    // Interact: a spot to use; events wait for it (LevelEvent::When::Interact).
    enum class Kind { Goal, Hazard, Checkpoint, Switch, Trigger, Exit, Interact };
    int id = 0;
    Kind kind = Kind::Goal;
    Vec2 pos;  // centre
    double w = 2.0, h = 2.0;
    std::string name;  // Exit: the door's name; Interact: what the prompt says ("Read the notice")
    // Exit: a story effect that sends the player somewhere (terrain/story_script.h): "goto:LOCATION#DOOR"
    // (or just "LOCATION#DOOR"), "level:ID", "workshop", "shop:ID".
    std::string target;
    bool contains(Vec2 p) const { return std::fabs(p.x - pos.x) <= w * 0.5 && std::fabs(p.y - pos.y) <= h * 0.5; }
};

// Collectible: picked up when any part of the robot comes within `radius`.
struct LevelItem {
    int id = 0;
    Vec2 pos;
    double radius = 0.25;
    // Runtime only (set by expandEvents, never saved): made by that spawner (0 = authored), and
    // not there until an event shows it.
    int spawner = 0;
    bool hidden = false;
};

// Hostile, per robot like items: every robot of a population fights its own copy. Not a physics
// body: shots are ray tests against its circle, and terrain blocks the line of fire both ways.
struct LevelEnemy {
    enum class Kind {
        Target,  // harmless: something to shoot
        Turret,  // fixed; shoots the nearest robot part it can see within range
        Drone  // a turret that flies back and forth: pos.x +- patrol at `speed`
    };
    int id = 0;
    Kind kind = Kind::Target;
    Vec2 pos;  // centre (drone: middle of its patrol)
    double radius = 0.35;
    double hp = 30.0;
    double range = 6.0;  // m: how far it sees and shoots (turret, drone)
    double damage = 4.0;  // per shot, to the part it hits
    double cooldown = 1.5;  // s between shots
    double patrol = 2.0;  // m (drone)
    double speed = 1.5;  // m/s (drone)
    // Reserved: a robot design (with its networks) that will drive this enemy instead of the script.
    std::string robot;
    // Runtime only (set by expandEvents, never saved): see LevelItem.
    int spawner = 0;
    bool hidden = false;
    bool shoots() const { return kind != Kind::Target; }
    Vec2 posAt(double time) const;  // where it is at level time `time` (drones move)
};

// The author's proof that a level can be won: their winning playtest of this very content.
struct LevelProof {
    std::string hash;  // levelContentHash() of the level that was won; "" = never won
    double time = 0.0;  // s
    std::string help;  // attemptHelpName(): "none", "assisted", "piloted"
    bool set() const { return !hash.empty(); }
};

// A physical object of the level: a body in the physics world, unlike everything above. Each robot
// gets its own copy in its private collision group (Body::privateSlot), so a population sharing a
// world never touches another robot's crates. LevelProgress mirrors the copy's pose and hit points.
struct LevelProp {
    enum class Kind {
        Crate,  // loose box: push it, carry it (sticky grip), deliver it; enemies shoot it if it has hp
        Platform,  // moves from pos to pos + travel and back at `speed`, forever
        Door  // closed at pos; slides to pos + travel while its switch zone is pressed
    };
    int id = 0;
    Kind kind = Kind::Crate;
    Vec2 pos;  // centre (platform / door: where it starts, closed)
    double w = 0.6, h = 0.6;
    double mass = 2.0;  // kg (crate)
    double hp = 0.0;  // crate: 0 = cannot be destroyed
    Vec2 travel{0.0, 2.0};  // platform / door: how far it moves
    double speed = 1.0;  // m/s (platform / door)
    int zoneId = 0;  // door: the switch zone that opens it (0 = none: it stays closed)
    bool latch = false;  // door: stays open once it was opened
    bool moves() const { return kind != Kind::Crate; }
    Vec2 posAt(double time) const;  // a platform at level time `time` (everything else: pos)
};

struct LevelObjective {
    enum class Type { ReachZone, CollectItems, Survive, StayInZone, DestroyEnemies, Deliver, Protect };
    Type type = Type::ReachZone;
    int zoneId = 0;  // ReachZone / StayInZone / Deliver
    // CollectItems / DestroyEnemies / Deliver / Protect: how many are needed (0 = all)
    int count = 0;
    double seconds = 5.0;  // Survive: level time to reach; StayInZone: unbroken time inside
    bool optional = false;  // bonus: not needed to win
    // Deliver: that many crates inside the zone at once. Protect: that many crates still intact
    // when everything else is done (or when the clock runs out, if nothing else is asked); a
    // required one loses the level as soon as too few are left.
    bool usesZone() const { return type == Type::ReachZone || type == Type::StayInZone || type == Type::Deliver; }
    bool usesSeconds() const { return type == Type::Survive || type == Type::StayInZone; }
    bool usesCount() const {
        return type == Type::CollectItems || type == Type::DestroyEnemies || type == Type::Deliver ||
               type == Type::Protect;
    }
};

// ---------------------------------------------------------------------------
// Scripted events (terrain/level_events.h): "when X, do these". Nothing is created while a level
// runs: what an event brings in is in the level from the start, hidden, and the event shows it.
// ---------------------------------------------------------------------------

// One thing an event does. Gameplay actions change the run and are part of the level's content;
// presentation actions (camera, dialog, ...) are only recorded as cues for whoever is watching.
struct LevelAction {
    enum class Type {
        Show,  // a hidden enemy / item appears
        Hide,  // an enemy / item goes away (it then counts as neither destroyed nor collected)
        Spawn,  // the next one of a spawner appears
        // Reserved: read, kept and written, not acted on yet.
        OpenDoor,
        Camera,
        Dialog,
        MoveNpc,
        Wait,
        MoveEnemy,  // enemy `target` travels to `pos` in `seconds` (0 = at once); a drone patrols around it
        Talk,  // conversation `target` (LevelData::talks) starts; a robot level plays its first path as timed lines
        Effect,  // story script in `text` (terrain/story_script.h); a robot level ignores it
        Other  // a type this build does not know: `other` keeps its name
    };
    enum class Target { None, Enemy, Item, Spawner, Prop, Zone, Npc, Decor };  // Decor = a scenery object
    Type type = Type::Show;
    double delay = 0.0;  // s after the event fired
    Target kind = Target::None;
    int target = 0;  // id of the element
    std::string text;  // Dialog
    // Camera: where it looks. MoveNpc / MoveEnemy: where it goes (design coordinates; a scenery
    // object moved by MoveNpc: its layer's coordinates).
    Vec2 pos;
    double seconds = 0.0;  // Camera: how long it stays. Moves: travel time. Dialog: how long it is up
    double zoom = 0.0;  // Camera: metres shown above and below the point; 0 = as it was
    std::string other;  // Type::Other: the type name as read
    // Changes the run (the rest is only shown: cues). Anything done to a story actor or to a
    // scenery object is a cue.
    bool gameplay() const {
        if (kind == Target::Npc || kind == Target::Decor) return false;
        return type == Type::Show || type == Type::Hide || type == Type::Spawn || type == Type::OpenDoor ||
               type == Type::MoveEnemy;
    }
    bool hasPoint() const { return type == Type::Camera || type == Type::MoveNpc || type == Type::MoveEnemy; }
};

struct LevelEvent {
    enum class When {
        Start,  // the first step
        Time,  // level time reaches `seconds`
        Every,  // each `seconds`, `repeat` times
        ZoneEntered,  // the chest enters zone `ref`
        ObjectiveDone,  // objective number `ref` (0-based) is completed
        EnemyDestroyed,  // enemy `ref` is destroyed; 0 = no enemy that has appeared is left
        ItemCollected,  // item `ref` is collected; 0 = no item that has appeared is left
        EventDone,  // event `ref` fired
        // The player's character uses the story actor / zone / scenery object `ref` (`refKind` says
        // which). Fires each time (`repeat` is not used); never in a robot's run.
        Interact
    };
    int id = 0;
    std::string name;
    Vec2 pos;  // its marker in the level designer (design coordinates); nothing else uses it
    When when = When::Time;
    int ref = 0;
    LevelAction::Target refKind = LevelAction::Target::None;  // Interact: what `ref` is (Npc, Zone or Decor)
    // Story script (terrain/story_script.h): the event fires only while this holds. Asked of the
    // player's story where there is one (a location); a robot's run ignores it.
    std::string cond;
    double seconds = 3.0;
    int repeat = 1;  // how often it may fire (1..kMaxEventRepeat)
    double chance = 1.0;  // per firing
    std::vector<LevelAction> actions;
    bool usesSeconds() const { return when == When::Time || when == When::Every; }
    bool usesRef() const { return when >= When::ZoneEntered; }
    bool repeats() const { return when != When::Start && when != When::Time && when != When::Interact; }
};

// An area that brings in enemies or items at random places inside it. It runs itself (its own
// schedule), which is all a training course needs; on a level, events may fire it too (Spawn).
struct LevelSpawner {
    enum class Make { Enemy, Item };
    int id = 0;
    Vec2 pos;  // centre of the area
    double w = 4.0, h = 2.0;
    Make make = Make::Enemy;
    LevelEnemy proto;  // what it makes (Make::Enemy): kind and stats; pos / id are not used
    double itemRadius = 0.25;  // Make::Item
    int atStart = 1;  // there from the first step
    double every = 4.0;  // s between further ones; 0 = none
    int alive = 0;  // at most this many of its own around at once; 0 = no limit
    int max = 5;  // in total (1..kMaxSpawnerTotal)
    bool onGround = false;  // each one stands on the surface below its place
};

// A story actor: a character that is only shown. It collides with nothing, is never shot and is not
// part of any robot's level state, so nothing done to it can change a run. Events show, hide and
// walk it, and a dialog line can be its speech bubble (terrain/level_story.h plays that back).
struct LevelNpc {
    int id = 0;
    std::string name;
    Vec2 pos;  // its feet (design coordinates)
    double height = 1.6;
    int tint = 0;  // index into kNpcTintCount colours
    // What it looks like: a character sheet (gfx/characters/<art>, animated: render/character_sprite.h),
    // else a part sprite (gfx/parts/<art>.png); empty = a simple figure. A sheet is drawn at its own
    // size for an actor of kNpcStandardHeight and scaled with the height.
    std::string art;
    int talk = 0;  // the conversation the player gets by using it (LevelData::talks); 0 = none
};
constexpr int kNpcTintCount = 6;
constexpr double kNpcStandardHeight = 1.6;

constexpr int kMaxEventRepeat = 50;
constexpr int kMaxSpawnerTotal = 50;
constexpr int kLevelEventWhenCount = 9;
constexpr int kLevelActionTypeCount = 11;  // without Other
const char* levelEventWhenName(LevelEvent::When w);  // "start", "time", ... (JSON ids)
const char* levelEventWhenLabel(LevelEvent::When w);  // "At the start", "At time", ...
const char* levelActionTypeName(const LevelAction& a);  // "show", "hide", ... (JSON ids)
const char* levelActionTargetName(LevelAction::Target t);  // "", "enemy", "item", "spawner", "prop", "zone"

// Who drives the robot when the level is attempted. Autonomous: its networks only. Assisted: the
// networks drive, the player may spend the level's assists. Piloted: the player also switches
// skills with the test keys.
enum class LevelControl { Autonomous, Piloted, Assisted };

// A lifeline the player can spend during an attempt without taking control of the robot.
struct LevelAssist {
    enum class Type {
        Waypoint,  // click a point: the goal compass points there until a part of the robot touches it
        Recover,  // put the robot back on its feet at the last checkpoint zone it reached (or the spawn)
        ExtraTime,  // kAssistExtraSeconds more on the clock
        AirStrike  // click a point: kAirStrikeDamage to every enemy within kAirStrikeRadius
    };
    Type type = Type::Waypoint;
    int uses = 1;  // per attempt
};
constexpr double kAssistExtraSeconds = 10.0;
constexpr double kWaypointRadius = 0.4;  // m: a robot part this close has reached the waypoint
constexpr double kAirStrikeRadius = 1.5;  // m
constexpr double kAirStrikeDamage = 40.0;
constexpr double kDeliverReach = 1.0;  // m from a crate's edge: the robot is "at" it (Deliver compass)
constexpr double kPropFriction = 0.8;  // crates, platforms, doors
inline bool levelAssistNeedsPoint(LevelAssist::Type t) {  // spent by clicking a point of the course
    return t == LevelAssist::Type::Waypoint || t == LevelAssist::Type::AirStrike;
}

constexpr int kLevelZoneKindCount = 7;
constexpr int kLevelObjectiveTypeCount = 7;
constexpr int kLevelEnemyKindCount = 3;
constexpr int kLevelPropKindCount = 3;
constexpr int kLevelControlCount = 3;
constexpr int kLevelAssistCount = 4;
const char* levelAssistName(LevelAssist::Type t);  // "waypoint", "recover", "extra_time", "air_strike" (JSON ids)
const char* levelAssistLabel(LevelAssist::Type t);  // "Waypoint", "Recover", "+10 s", "Air strike"
// False (out untouched) for an unknown name.
bool levelAssistFromName(const std::string& name, LevelAssist::Type& out);
const char* levelZoneKindName(LevelZone::Kind k);  // "goal", "hazard", "checkpoint", "switch" (JSON ids)
const char* levelPropKindName(LevelProp::Kind k);  // "crate", "platform", "door" (JSON ids)
const char* levelEnemyKindName(LevelEnemy::Kind k);  // "target", "turret", "drone" (JSON ids)
const char* levelObjectiveTypeName(LevelObjective::Type t);  // "reach_zone", "collect", ...
const char* levelControlName(LevelControl c);  // "autonomous", "piloted", "assisted"

struct LevelData {
    std::vector<LevelZone> zones;
    std::vector<LevelItem> items;
    std::vector<LevelEnemy> enemies;
    std::vector<LevelProp> props;
    std::vector<LevelObjective> objectives;
    std::vector<LevelEvent> events;
    std::vector<LevelSpawner> spawners;
    std::vector<LevelNpc> npcs;  // story actors: shown only
    std::vector<LevelTalk> talks;  // conversations (terrain/level_talk.h): shown only
    std::vector<LevelShop> shops;  // a location's shops (terrain/level_shop.h): the story effect "shop:ID" opens one
    const LevelShop* findShop(const std::string& id) const {
        for (const LevelShop& s : shops)
            if (s.id == id) return &s;
        return nullptr;
    }
    // Runtime only, never saved: picks the spawners' places and the events' chances. A training
    // generation shares one, an attempt uses its attempt seed.
    uint64_t eventSeed = 1;
    bool expanded = false;  // expandEvents has run on this copy (a robot's own)
    double timeLimit = 0.0;  // s; 0 = none (the run's duration ends the attempt)
    bool sequential = false;  // objectives have to be completed in list order
    LevelControl control = LevelControl::Autonomous;
    // Attempt settings (saved with the level, i.e. only when it is not empty()).
    std::vector<LevelAssist> assists;  // usable unless control is Autonomous; one entry per type
    double variation = 0.0;  // m: every attempt moves the items and the spawn point by up to this much
    double parTime = 0.0;  // s: finishing within it is part of the mastery star; 0 = none
    // The most a robot may cost (designCost, robot/part_catalog.h) to attempt the level; 0 = no limit.
    int budget = 0;
    std::string brief;  // what the level briefing tells the player
    // A level to be attempted, not a course to train on: the workshop's terrain dialog refuses it
    // (the command line still opens it, for authoring).
    bool attemptOnly = false;
    // A location: a place the player's character walks around in (game/explore.h), not a robot's
    // exam. It has no objectives; its actors, conversations, doors and events are the content.
    bool location = false;
    // The author's winning playtest of exactly this level (see level_check.h): what makes a level
    // in the list "verified".
    LevelProof proof;

    int assistUses(LevelAssist::Type t) const;  // 0 = the level does not offer it
    void setAssistUses(LevelAssist::Type t, int uses);  // 0 removes it
    int bonusCount() const { return (int)objectives.size() - requiredCount(); }

    // Nothing to write or track.
    bool empty() const {
        return zones.empty() && items.empty() && enemies.empty() && props.empty() && objectives.empty() &&
               events.empty() && spawners.empty() && npcs.empty() && talks.empty() && timeLimit <= 0.0;
    }
    const LevelTalk* findTalk(int id) const;
    int talkIndex(int id) const;  // -1 = none
    int nextTalkId() const;
    bool hasEvents() const { return !events.empty() || !spawners.empty(); }
    const LevelNpc* findNpc(int id) const;
    int npcIndex(int id) const;  // -1 = none
    int nextNpcId() const;
    // What happens depends on eventSeed: runs with different seeds cannot be compared.
    bool hasRandomEvents() const;
    const LevelEvent* findEvent(int id) const;
    const LevelSpawner* findSpawner(int id) const;
    int nextEventId() const;
    int nextSpawnerId() const;
    // An authored enemy / item some Show action names: it is not there at the start.
    bool shownByEvent(LevelAction::Target kind, int id) const;
    // "At 3 s", "When zone 2 is entered", ... (the event's row, --check-level).
    std::string describe(const LevelEvent& e) const;
    std::string describe(const LevelAction& a) const;  // "Show enemy 3 after 1 s"
    // An element is gone: drop the actions that named it and the triggers that watched it (ids
    // are reused, a stale one would bind to the next element made).
    void forgetTarget(LevelAction::Target kind, int id);
    // Objective `index` goes; events that waited for it wait for nothing, later ones keep theirs.
    void removeObjective(int index);
    bool hasObjectives() const { return !objectives.empty(); }
    int requiredCount() const;  // objectives that are not optional
    const LevelZone* findZone(int id) const;
    int nextZoneId() const;
    int nextItemId() const;
    int nextEnemyId() const;
    int nextPropId() const;
    int crateCount() const;
    // Crates a Deliver / Protect objective asks for (its count, capped by the crates there are; 0 = all).
    int cratesNeeded(const LevelObjective& o) const;
    // Enemies a Destroy objective asks for (its count, capped by the enemies there are; 0 = all).
    int enemiesNeeded(const LevelObjective& o) const;
    // Items a Collect objective asks for (its count, capped by the items there are; 0 = all).
    int itemsNeeded(const LevelObjective& o) const;
    // "Reach goal zone 1", "Collect 3 items", ... (objective list, HUD).
    std::string describe(const LevelObjective& o) const;

    void mirrorX(double about);

    // JSON members (each line indented two spaces, starting with ",\n") appended to a terrain
    // object; "" when empty(). Keys are prefixed "lv": mini_json lookups are first-match.
    std::string toJsonMembers() const;
    void fromJson(const std::string& terrainJson);
};

}  // namespace mech
