// The Level Designer's right panel (RightTab::Designer; TerrainEditor::Mode picks the page).
// One element selected: its card (fields, pick lists, what refers to it). Otherwise the page of the
// mode at hand: Ground, Gameplay, Story or Settings. Nothing of the robot workshop is shown here.
#include "editor/ui/properties_builder.h"
#include "render/sprite.h"
#include "game/shop.h"
#include "robot/part_catalog.h"
#include "render/character_sprite.h"
#include "render/tileset.h"
#include "terrain/level_check.h"
#include <cctype>

namespace mech {
namespace props {

namespace {
using Sel = TerrainEditor::Sel;
using Mode = TerrainEditor::Mode;
using Options = Builder::Options;

std::string cap(std::string s) {
    if (!s.empty()) s[0] = (char)std::toupper((unsigned char)s[0]);
    return s;
}
std::string num(int v) {
    return std::to_string(v);
}
std::string zoneLabel(const LevelZone& z) {
    return cap(levelZoneKindName(z.kind)) + " zone " + num(z.id);
}
std::string enemyLabel(const LevelEnemy& e) {
    return cap(levelEnemyKindName(e.kind)) + " " + num(e.id);
}
std::string itemLabel(const LevelItem& it) {
    return "Pickup " + num(it.id);
}
std::string propLabel(const LevelProp& p) {
    return cap(levelPropKindName(p.kind)) + " " + num(p.id);
}
std::string talkLabel(const LevelTalk& t) {
    return t.name.empty() ? "Conversation " + num(t.id) : t.name;
}
// "town_house_small" -> "House small 4" (its own name, when it has one).
std::string decorLabel(const SceneDecor& d) {
    if (!d.name.empty()) return d.name;
    const size_t us = d.art.find('_');
    std::string s = us == std::string::npos ? d.art : d.art.substr(us + 1);
    for (char& c : s)
        if (c == '_') c = ' ';
    return cap(s) + " " + num(d.id);
}

const char* kObjectiveLabels[kLevelObjectiveTypeCount] = {
    "Reach a zone", "Collect pickups", "Survive", "Stay in a zone", "Destroy enemies", "Deliver crates",
    "Protect crates",
};
const char* kControlLabels[kLevelControlCount] = {"Autonomous", "Piloted", "Assisted"};
const char* kTintLabels[kNpcTintCount] = {"Blue", "Orange", "Green", "Rose", "Violet", "White"};

// What an event of that trigger may wait for, as the pick list says it.
std::string refLabel(const LevelData& lv, LevelEvent::When when, int id) {
    switch (when) {
        case LevelEvent::When::ZoneEntered:
            if (const LevelZone* z = lv.findZone(id)) return zoneLabel(*z);
            break;
        case LevelEvent::When::ObjectiveDone:
            if (id >= 0 && id < (int)lv.objectives.size()) return num(id + 1) + ". " + lv.describe(lv.objectives[id]);
            break;
        case LevelEvent::When::EnemyDestroyed:
            if (id == 0) return "No enemy is left";
            for (const LevelEnemy& e : lv.enemies)
                if (e.id == id) return enemyLabel(e);
            break;
        case LevelEvent::When::ItemCollected:
            if (id == 0) return "No pickup is left";
            for (const LevelItem& it : lv.items)
                if (it.id == id) return itemLabel(it);
            break;
        case LevelEvent::When::EventDone:
            if (const LevelEvent* e = lv.findEvent(id)) return "Event " + num(e->id) + ": " + lv.describe(*e);
            break;
        default: break;
    }
    return "?";
}

// "When zone 2 is entered -> 3 actions".
std::string eventRow(const LevelData& lv, const LevelEvent& e) {
    return lv.describe(e) + " > " + num((int)e.actions.size()) + (e.actions.size() == 1 ? " action" : " actions");
}
}  // namespace

void Builder::designerPage() {
    const TerrainEditor& te = editor.terrainEditor();
    if (out.isSimRunning) {
        note("A run is on: stop it to go on editing.");
        return;
    }
    if (elementCard()) return;
    if (te.selCount() > 1) {
        crumb(TerrainEditor::modeLabel(te.mode()));
        title(num(te.selCount()) + " elements");
        note("Drag one to move them all");
        note("Arrows nudge (Shift: ten steps)");
        note("Ctrl+C copies, Ctrl+D duplicates");
        curY -= lm.gapS();
        if (te.mode() == Mode::Scenery) {  // pictures: to another layer, mirrored
            Options layers;
            for (const SceneLayer& l : editor.terrain().scenery.layers) layers.push_back({num(l.id), l.name});
            chooserRow("decorLayer", "Layer:", layers, "move to...");
            fullButton("decorFlip", "Mirror");
        }
        deleteButton("levelDelete", "Delete them  [Del]");
        curY -= lm.gapXL();
        return;
    }
    switch (te.mode()) {
        case Mode::Ground: groundPage(); break;
        case Mode::Gameplay: gameplayPage(); break;
        case Mode::Scenery: sceneryPage(); break;
        case Mode::Story: storyPage(); break;
        default: settingsPage(); break;
    }
}

// ---------------------------------------------------------------------------
// One selected element
// ---------------------------------------------------------------------------

bool Builder::elementCard() {
    const TerrainDesign& t = editor.terrain();
    const LevelData& lv = t.level;
    const TerrainEditor& te = editor.terrainEditor();
    const int a = te.selA(), b = te.selB();
    const auto in = [&](size_t n) { return a >= 0 && a < (int)n; };
    // The events that show, hide, move or wait for an element: a click goes to the event.
    const auto eventsAbout = [&](LevelAction::Target kind, int id) {
        bool any = false;
        for (size_t i = 0; i < lv.events.size(); ++i) {
            const LevelEvent& e = lv.events[i];
            bool about = (kind == LevelAction::Target::Zone && e.when == LevelEvent::When::ZoneEntered && e.ref == id) ||
                         (kind == LevelAction::Target::Enemy && e.when == LevelEvent::When::EnemyDestroyed && e.ref == id) ||
                         (kind == LevelAction::Target::Item && e.when == LevelEvent::When::ItemCollected && e.ref == id);
            for (const LevelAction& ac : e.actions) about = about || (ac.kind == kind && ac.target == id);
            if (!about) continue;
            if (!any) {
                curY -= lm.gapXS();
                subhead("Events about it");
                curY -= lm.gapL();
            }
            any = true;
            fullButton("sel:t" + num((int)i), eventRow(lv, e));
        }
    };
    const auto enemyStats = [&](const LevelEnemy& e) {
        fieldRow(e, "tEnemyR");
        fieldRow(e, "tEnemyHp");
        if (e.shoots()) {
            fieldRow(e, "tEnemyRange");
            fieldRow(e, "tEnemyDamage");
            fieldRow(e, "tEnemyCooldown");
        }
        if (e.kind == LevelEnemy::Kind::Drone) {
            fieldRow(e, "tEnemyPatrol");
            fieldRow(e, "tEnemySpeed");
        }
    };
    const Options enemyKinds = {{"0", "Target"}, {"1", "Turret"}, {"2", "Drone"}};
    bool removable = true;

    switch (te.selType()) {
        case Sel::Vertex: {
            if (!in(t.surfaces.size()) || b < 0 || b >= (int)t.surfaces[a].points.size()) return false;
            const Vec2& p = t.surfaces[a].points[b];
            crumb("Ground > Surface " + num(a));
            title("Vertex " + num(b));
            fieldRow("tVertX", "X:", formatFixed(p.x, 2));
            fieldRow("tVertY", "Y:", formatFixed(p.y, 2));
            fieldRow(t.surfaces[a], "tSurfFriction");
            note("Double-click: the whole surface");
            note("Shift+click the line: a new vertex");
            break;
        }
        case Sel::Obstacle: {
            if (!in(t.obstacles.size())) return false;
            const TerrainObstacle& o = t.obstacles[a];
            crumb("Ground > Obstacle");
            title("Obstacle " + num(a));
            fieldRow(o, "tObsX");
            fieldRow(o, "tObsY");
            fieldRow(o, "tObsW");
            fieldRow(o, "tObsH");
            fieldRow(o, "tObsAngle");
            fieldRow(o, "tObsFriction");
            break;
        }
        case Sel::Spawn:
            crumb("Ground > Marker");
            title("Spawn point");
            fieldRow(t, "tSpawnX");
            note("Where the robot starts. Drag it");
            note("along the ground.");
            removable = false;
            break;
        case Sel::Finish:
            if (!t.hasFinish()) return false;
            crumb("Ground > Marker");
            title("Finish line");
            fieldRow(t, "tFinishX");
            note("The end of a plain course. A level");
            note("is won by its objectives instead.");
            break;
        case Sel::Zone: {
            if (!in(lv.zones.size())) return false;
            const LevelZone& z = lv.zones[a];
            const bool trigger = z.kind == LevelZone::Kind::Trigger;
            const bool exit = z.kind == LevelZone::Kind::Exit, spot = z.kind == LevelZone::Kind::Interact;
            crumb(trigger ? "Story > Trigger zone" : exit ? "Story > Door" : spot ? "Story > Spot" : "Gameplay > Zone");
            title(exit ? "Door '" + z.name + "'" : spot ? "Spot: " + z.name : zoneLabel(z));
            if (trigger) {
                note("Does nothing by itself: an event");
                note("fires when the robot enters it.");
            } else if (exit) {
                fieldRow("tZoneName", "Name:", z.name);
                fieldRow("tZoneTarget", "Leads to:", z.target);
                note("The player stands in it and");
                note("presses [E]. Examples:");
                note("  town#gate   (a door of 'town')");
                note("  level:campaign/01_first_steps");
                note("  workshop      shop:parts");
                if (z.target.empty()) note("! Leads nowhere yet");
            } else if (spot) {
                fieldRow("tZoneName", "Prompt:", z.name);
                note("The player stands in it and");
                note("presses [E]: the events that");
                note("wait for it fire.");
                for (size_t i = 0; i < lv.events.size(); ++i)
                    if (lv.events[i].when == LevelEvent::When::Interact &&
                        lv.events[i].refKind == LevelAction::Target::Zone && lv.events[i].ref == z.id)
                        fullButton("sel:t" + num((int)i), "Event " + num(lv.events[i].id) + ": what it does");
            } else
                chooserRow("zoneKind", "Kind:",
                           {{"0", "Goal"}, {"1", "Hazard"}, {"2", "Checkpoint"}, {"3", "Switch"}});
            fieldRow(z, "tZoneX");
            fieldRow(z, "tZoneY");
            fieldRow(z, "tZoneW");
            fieldRow(z, "tZoneH");
            for (size_t i = 0; i < lv.objectives.size(); ++i)
                if (lv.objectives[i].usesZone() && lv.objectives[i].zoneId == z.id)
                    note("Objective " + num((int)i + 1) + ": " + lv.describe(lv.objectives[i]));
            eventsAbout(LevelAction::Target::Zone, z.id);
            break;
        }
        case Sel::Item: {
            if (!in(lv.items.size())) return false;
            const LevelItem& it = lv.items[a];
            crumb("Gameplay > Pickup");
            title(itemLabel(it));
            fieldRow(it, "tItemX");
            fieldRow(it, "tItemY");
            fieldRow(it, "tItemR");
            if (lv.shownByEvent(LevelAction::Target::Item, it.id)) note("Not there at the start (an event shows it)");
            eventsAbout(LevelAction::Target::Item, it.id);
            break;
        }
        case Sel::Enemy: {
            if (!in(lv.enemies.size())) return false;
            const LevelEnemy& e = lv.enemies[a];
            crumb("Gameplay > Enemy");
            title(enemyLabel(e));
            chooserRow("enemyKind", "Kind:", enemyKinds);
            fieldRow(e, "tEnemyX");
            fieldRow(e, "tEnemyY");
            enemyStats(e);
            if (lv.shownByEvent(LevelAction::Target::Enemy, e.id)) note("Not there at the start (an event shows it)");
            eventsAbout(LevelAction::Target::Enemy, e.id);
            break;
        }
        case Sel::Prop: {
            if (!in(lv.props.size())) return false;
            const LevelProp& p = lv.props[a];
            crumb("Gameplay > Object");
            title(propLabel(p));
            chooserRow("propKind", "Kind:", {{"0", "Crate"}, {"1", "Moving platform"}, {"2", "Door"}});
            fieldRow(p, "tPropX");
            fieldRow(p, "tPropY");
            fieldRow(p, "tPropW");
            fieldRow(p, "tPropH");
            if (p.kind == LevelProp::Kind::Crate) {
                fieldRow(p, "tPropMass");
                fieldRow(p, "tPropHp");
            } else {
                fieldRow(p, "tPropDx");
                fieldRow(p, "tPropDy");
                fieldRow(p, "tPropSpeed");
            }
            if (p.kind == LevelProp::Kind::Door) {
                Options zones = {{"0", "None"}};
                for (const LevelZone& z : lv.zones)
                    if (z.kind == LevelZone::Kind::Switch) zones.push_back({num(z.id), zoneLabel(z)});
                chooserRow("propZone", "Switch:", zones, "pick one");
                if (zones.size() == 1) note("Place a switch zone first");
                fullButton("propLatch", p.latch ? "Once open: stays open" : "Once open: closes again");
            }
            break;
        }
        case Sel::Spawner: {
            // A spawner: when and how many, then what it makes (the enemy rows, for its template).
            if (!in(lv.spawners.size())) return false;
            const LevelSpawner& s = lv.spawners[a];
            const bool item = s.make == LevelSpawner::Make::Item;
            crumb("Gameplay > Spawner");
            title("Spawner " + num(s.id));
            Options makes = enemyKinds;
            makes.push_back({num(kLevelEnemyKindCount), "Collectible"});
            chooserRow("spawnerKind", "Makes:", makes);
            fieldRow(s, "tSpnStart");
            fieldRow(s, "tSpnEvery");
            fieldRow(s, "tSpnAlive");
            fieldRow(s, "tSpnMax");
            fullButton("spawnerGround", s.onGround ? "Place: on the ground" : "Place: anywhere in the area");
            fieldRow(s, "tSpnX");
            fieldRow(s, "tSpnY");
            fieldRow(s, "tSpnW");
            fieldRow(s, "tSpnH");
            if (item)
                fieldRow(s, "tSpnItemR");
            else
                enemyStats(s.proto);
            note("New places every generation / attempt");
            eventsAbout(LevelAction::Target::Spawner, s.id);
            break;
        }
        case Sel::Event: {
            // An event: when it fires, then what it does, one block per action.
            if (!in(lv.events.size())) return false;
            const LevelEvent& e = lv.events[a];
            crumb("Story > Event");
            title("Event " + num(e.id));
            Options when;
            for (int k = 0; k < kLevelEventWhenCount; ++k) when.push_back({num(k), levelEventWhenLabel((LevelEvent::When)k)});
            chooserRow("eventWhen", "When:", when);
            if (e.when == LevelEvent::When::Interact) {  // what the player uses: an actor, a zone, scenery
                Options used;
                for (const LevelNpc& c : lv.npcs) used.push_back({"n" + num(c.id), c.name.empty() ? "Actor " + num(c.id) : c.name});
                for (const LevelZone& z : lv.zones) used.push_back({"z" + num(z.id), zoneLabel(z)});
                for (const SceneDecor& sd : t.scenery.decor) used.push_back({"d" + num(sd.id), decorLabel(sd)});
                chooserRow("eventUse", "Uses:", used, "pick one");
                note("Fires in a location, where the");
                note("player walks; never for a robot");
            } else if (e.usesRef()) {
                Options refs;
                for (int id : te.eventRefChoices()) refs.push_back({num(id), refLabel(lv, e.when, id)});
                chooserRow("eventRef", "Waits for:", refs, "pick one");
            }
            fieldRow("tEvIf", "Only if:", e.cond);
            if (e.usesSeconds()) fieldRow(e, "tEvSeconds");
            if (e.repeats()) fieldRow(e, "tEvRepeat");
            fieldRow(e, "tEvChance");
            curY -= lm.gapXS();
            subheadRule(e.actions.empty() ? "Does nothing yet" : "Does, in order");
            for (size_t i = 0; i < e.actions.size(); ++i) {
                const LevelAction& ac = e.actions[i];
                const std::string n = num((int)i);
                out.statics.push_back(StaticText{num((int)i + 1) + ". " + lv.describe(ac), out.px + lm.wPct(12), curY,
                                                 lm.fontSmall(), Theme::SelectionTitle});
                curY -= lm.gapL();
                Options actors, enemies, shown, spawners, scenery;
                for (const LevelNpc& c : lv.npcs) actors.push_back({"n" + num(c.id), c.name});
                for (const SceneDecor& d : t.scenery.decor) scenery.push_back({"d" + num(d.id), decorLabel(d)});
                for (const LevelEnemy& x : lv.enemies) enemies.push_back({"e" + num(x.id), enemyLabel(x)});
                for (const LevelSpawner& s : lv.spawners) spawners.push_back({"w" + num(s.id), "Spawner " + num(s.id)});
                switch (ac.type) {
                    case LevelAction::Type::Show:
                    case LevelAction::Type::Hide:
                        chooserRow("actDoes." + n, "Does:", {{"show", "Show"}, {"hide", "Hide"}});
                        shown = enemies;
                        for (const LevelItem& it : lv.items) shown.push_back({"i" + num(it.id), itemLabel(it)});
                        shown.insert(shown.end(), actors.begin(), actors.end());
                        shown.insert(shown.end(), scenery.begin(), scenery.end());
                        chooserRow("actTarget." + n, "What:", shown);
                        break;
                    case LevelAction::Type::Spawn: chooserRow("actTarget." + n, "Spawner:", spawners); break;
                    case LevelAction::Type::Dialog: {
                        fieldRow("tActText:" + n, "Text:", ac.text);
                        Options who = {{"-", "No one"}};
                        who.insert(who.end(), actors.begin(), actors.end());
                        chooserRow("actTarget." + n, "Speaker:", who);
                        break;
                    }
                    case LevelAction::Type::MoveNpc: {  // a story actor, or a scenery object
                        Options movers = actors;
                        movers.insert(movers.end(), scenery.begin(), scenery.end());
                        chooserRow("actTarget." + n, "Moves:", movers);
                        break;
                    }
                    case LevelAction::Type::MoveEnemy: chooserRow("actTarget." + n, "Enemy:", enemies); break;
                    case LevelAction::Type::Talk: {
                        Options talks;
                        for (const LevelTalk& tk : lv.talks) talks.push_back({"t" + num(tk.id), talkLabel(tk)});
                        chooserRow("actTarget." + n, "Starts:", talks);
                        if (lv.findTalk(ac.target)) fullButton("talkEdit:" + num(ac.target), "Edit Conversation...");
                        break;
                    }
                    case LevelAction::Type::Effect: fieldRow("tActDo:" + n, "Does:", ac.text); break;
                    default: break;
                }
                if (ac.hasPoint()) {
                    fieldRow("tActX:" + n, "Point X:", formatFixed(ac.pos.x, 2));
                    fieldRow("tActY:" + n, "Point Y:", formatFixed(ac.pos.y, 2));
                }
                if (ac.hasPoint() || ac.type == LevelAction::Type::Dialog)
                    fieldRow("tActSeconds:" + n,
                             ac.type == LevelAction::Type::Camera ? "Stays (s):" : ac.hasPoint() ? "Takes (s):" : "Shown (s):",
                             formatFixed(ac.seconds, 1));
                if (ac.type == LevelAction::Type::Camera) fieldRow("tActZoom:" + n, "Zoom (m):", formatFixed(ac.zoom, 1));
                fieldRow("tActDelay:" + n, "After (s):", formatFixed(ac.delay, 1));
                buttonPair("actDel:" + n, "Remove", i > 0 ? "actUp:" + n : std::string(), "Move up");
                curY -= lm.gapS();
            }
            chooserRow("addAction", "",
                       {{"dialog", "Dialog line"},
                        {"camera", "Camera move"},
                        {"moveNpc", "Move a story actor"},
                        {"show", "Show an element"},
                        {"hide", "Hide an element"},
                        {"spawn", "Fire a spawner"},
                        {"talk", "Start a conversation"},
                        {"effect", "Story effect"},
                        {"moveDecor", "Move scenery"},
                        {"moveEnemy", "Move an enemy"}},
                       "Add action...");
            note("Or drag its violet knob onto an");
            note("enemy, pickup, actor or spawner");
            curY -= lm.gapXS();
            fieldRow(e, "tEvX");
            fieldRow(e, "tEvY");
            for (size_t i = 0; i < lv.events.size(); ++i)  // chains: what fires after it
                if (lv.events[i].when == LevelEvent::When::EventDone && lv.events[i].ref == e.id)
                    fullButton("sel:t" + num((int)i), "Then: event " + num(lv.events[i].id));
            break;
        }
        case Sel::Npc: {
            if (!in(lv.npcs.size())) return false;
            const LevelNpc& c = lv.npcs[a];
            crumb("Story > Actor");
            title(c.name.empty() ? "Story actor " + num(c.id) : c.name);
            fieldRow("tNpcName", "Name:", c.name);
            Options tints;
            for (int k = 0; k < kNpcTintCount; ++k) tints.push_back({num(k), kTintLabels[k]});
            {
                Options looks = {{"-", "Simple figure"}};
                for (const std::string& n : characterNames()) looks.push_back({n, characterLabel(n)});
                chooserRow("npcArt", "Looks:", looks);
            }
            if (!characterExists(c.art)) chooserRow("npcTint", "Colour:", tints);
            fieldRow(c, "tNpcX");
            fieldRow(c, "tNpcY");
            fieldRow(c, "tNpcH");
            {
                Options uses = {{"0", "Nothing"}};
                for (const LevelTalk& tk : lv.talks) uses.push_back({num(tk.id), talkLabel(tk)});
                uses.push_back({"-1", "New conversation..."});
                chooserRow("npcTalk", "When used:", uses);
                if (lv.findTalk(c.talk)) fullButton("talkEdit:" + num(c.talk), "Edit Conversation...");
            }
            note("Shown only: it never changes a run.");
            if (lv.shownByEvent(LevelAction::Target::Npc, c.id)) note("Not there at the start (an event shows it)");
            eventsAbout(LevelAction::Target::Npc, c.id);
            break;
        }
        case Sel::Decor: {
            const Scenery& sc = t.scenery;
            if (!in(sc.decor.size())) return false;
            const SceneDecor& d = sc.decor[a];
            const SceneLayer* layer = sc.findLayer(d.layer);
            crumb("Scenery > " + (layer ? layer->name : std::string("?")));
            title(decorLabel(d));
            fieldRow("tDecName", "Name:", d.name);
            Options layers;
            for (const SceneLayer& l : sc.layers) layers.push_back({num(l.id), l.name});
            chooserRow("decorLayer", "Layer:", layers);
            fieldRow("tDecX", "X:", formatFixed(d.pos.x, 2));
            fieldRow("tDecY", "Y:", formatFixed(d.pos.y, 2));
            fieldRow("tDecScale", "Scale:", formatFixed(d.scale, 2));
            fieldRow("tDecAngle", "Angle (deg):", formatFixed(d.angle * 180.0 / M_PI, 1));
            fullButton("decorFlip", d.flip ? "Mirrored: yes" : "Mirrored: no");
            buttonPair("decorBack", "Send back  [", "decorFront", "Bring front  ]");
            if (sceneryFile(d.art).empty()) note("! gfx/scenery/" + d.art + ".png is missing");
            if (lv.shownByEvent(LevelAction::Target::Decor, d.id)) note("Not there at the start (an event shows it)");
            eventsAbout(LevelAction::Target::Decor, d.id);
            break;
        }
        default: return false;
    }
    if (removable) {
        curY -= lm.gapS();
        deleteButton("levelDelete", "Delete  [Del]");
        curY -= lm.gapXL();
    }
    return true;
}

// ---------------------------------------------------------------------------
// Mode pages (nothing selected)
// ---------------------------------------------------------------------------

void Builder::groundPage() {
    const TerrainDesign& t = editor.terrain();
    title("Ground");
    note(num((int)t.surfaces.size()) + " surfaces, " + num((int)t.obstacles.size()) + " obstacles" +
         (t.generator.enabled ? " (generated)" : ""));
    if (section("gen", "Generator")) {
        generatorSection();
        if (t.generator.enabled) note("A hand edit switches it off");
    }
    curY -= lm.gapXS();
    if (section("biome", "Biome: " + tilesetLabel(t.tileset))) biomeSection();
    curY -= lm.gapXS();
    if (section("course", "Start, finish, fall line")) markersSection();
    curY -= lm.gapXS();
    const double snap = editor.terrainEditor().snapStep();
    fullButton("terrainSnapCycle", snap > 0.0 ? "Snap: " + formatFixed(snap, 2) + " m" : std::string("Snap: off"));
    if (section("groundHelp", "How to")) {
        note("Surface: click its points, Enter ends");
        note("Drag vertices, obstacles, markers");
        note("Shift+click a line: a new vertex");
        note("Double-click a vertex: its surface");
        note("Drag empty space: select a box");
        note("Ctrl+C / V / D, arrows, Del");
    }
}

// The draw layers, from the furthest back to the nearest; the active one shows its settings.
void Builder::sceneryPage() {
    const Scenery& sc = editor.terrain().scenery;
    const TerrainEditor& te = editor.terrainEditor();
    title("Scenery");
    note(num((int)sc.decor.size()) + (sc.decor.size() == 1 ? " picture on " : " pictures on ") + num((int)sc.layers.size()) +
         (sc.layers.size() == 1 ? " layer" : " layers"));
    if (sc.layers.empty()) {
        note("Pictures stand on draw layers,");
        note("from the far distance to the front.");
        fullButton("layerAdd", "Add the standard layers");
        note("(placing a picture adds them too)");
        return;
    }
    Options slots;
    for (int k = 0; k < kSceneSlotCount; ++k) slots.push_back({num(k), sceneSlotLabel((SceneLayer::Slot)k)});
    subheadRule("Layers, back to front");
    for (int slot = 0; slot < kSceneSlotCount; ++slot)
        for (const SceneLayer& l : sc.layers) {
            if ((int)l.slot != slot) continue;
            const std::string id = num(l.id);
            int count = 0;
            for (const SceneDecor& d : sc.decor) count += d.layer == l.id;
            fullButton("layerPick:" + id, l.name + " (" + num(count) + ")" + (te.layerHidden(l.id) ? "  hidden" : "") +
                                              (te.layerLocked(l.id) ? "  locked" : ""));
            if (te.activeLayer() != l.id) continue;
            fieldRow("tLayName:" + id, "Name:", l.name);
            chooserRow("layerSlot." + id, "Drawn:", slots);
            if (l.usesParallax()) fieldRow("tLayParallax:" + id, "Parallax:", formatFixed(l.parallax, 2));
            fieldRow("tLayShade:" + id, "Shade:", formatFixed(l.shade, 2));
            fieldRow("tLayOpacity:" + id, "Opacity:", formatFixed(l.opacity, 2));
            buttonPair("layerHide:" + id, te.layerHidden(l.id) ? "Hidden" : "Hide", "layerLock:" + id,
                       te.layerLocked(l.id) ? "Locked" : "Lock");
            buttonPair("layerUp:" + id, "Further back", "layerDown:" + id, "Further front");
            deleteButton("layerDel:" + id, "Delete layer");
            curY -= lm.gapS();
        }
    fullButton("layerAdd", "Add Layer");
    curY -= lm.gapXS();
    if (section("sceneryHelp", "How to")) {
        note("Pick a picture (left), click to place");
        note("It goes onto the active layer");
        note("Corners resize, the knob turns");
        note("[ and ]: behind / in front");
        note("Ctrl+C / V / D, arrows, Del");
        note("A look only: nothing collides");
    }
}

void Builder::objectiveList() {
    const LevelData& lv = editor.terrain().level;
    Options types, zones;
    for (int k = 0; k < kLevelObjectiveTypeCount; ++k) types.push_back({num(k), kObjectiveLabels[k]});
    for (const LevelZone& z : lv.zones)
        if (z.kind != LevelZone::Kind::Hazard) zones.push_back({num(z.id), zoneLabel(z)});
    for (size_t i = 0; i < lv.objectives.size(); ++i) {
        const LevelObjective& o = lv.objectives[i];
        const std::string n = num((int)i);
        out.statics.push_back(StaticText{num((int)i + 1) + ". " + lv.describe(o) + (o.optional ? " (bonus)" : ""),
                                         out.px + lm.wPct(12), curY, lm.fontSmall(), Theme::SelectionTitle});
        curY -= lm.gapL();
        chooserRow("objType." + n, "Asks:", types);
        if (o.usesZone()) chooserRow("objZone." + n, "Zone:", zones, "pick a zone");
        if (o.usesCount()) fieldRow("tObjCount:" + n, "Needed:", o.count > 0 ? num(o.count) : std::string("all"));
        if (o.usesSeconds()) fieldRow("tObjSeconds:" + n, "Seconds:", formatFixed(o.seconds, 1));
        buttonPair("objOptional:" + n, o.optional ? "Bonus" : "Required", "objDel:" + n, "Remove");
        if (i > 0) fullButton("objUp:" + n, "Move up");
        curY -= lm.gapS();
    }
    if (lv.objectives.empty()) note("None: nothing to win or lose yet");
    fullButton("addObjective", "Add Objective");
    if (lv.objectives.size() > 1) fullButton("levelSequential", lv.sequential ? "Order: as listed" : "Order: any");
    fieldRow(lv, "tLevelTime");
}

void Builder::gameplayPage() {
    const TerrainDesign& t = editor.terrain();
    const LevelData& lv = t.level;
    title("Gameplay");
    note("Zones " + num((int)lv.zones.size()) + "  Pickups " + num((int)lv.items.size()) + "  Enemies " +
         num((int)lv.enemies.size()));
    note("Objects " + num((int)lv.props.size()) + "  Spawners " + num((int)lv.spawners.size()));
    if (section("objectives", "Objectives", (int)lv.objectives.size())) objectiveList();
    curY -= lm.gapXS();
    if (section("attempt", "Attempt rules")) {
        Options control;
        for (int k = 0; k < kLevelControlCount; ++k) control.push_back({num(k), kControlLabels[k]});
        chooserRow("control", "Control:", control);
        if (lv.control != LevelControl::Autonomous) {
            fieldRow(lv, "tAssistWaypoint");
            fieldRow(lv, "tAssistRecover");
            fieldRow(lv, "tAssistTime");
            if (!lv.enemies.empty() || lv.assistUses(LevelAssist::Type::AirStrike) > 0) fieldRow(lv, "tAssistStrike");
        }
        fieldRow(lv, "tLevelPar");
        fieldRow(lv, "tLevelBudget");
        fieldRow(lv, "tLevelVariation");
    }
    curY -= lm.gapXS();
    if (section("check", "Check")) levelCheck();
}

// What would stop the level from being won, and whether its author has won it as it stands.
void Builder::levelCheck() {
    const TerrainDesign& t = editor.terrain();
    const LevelData& lv = t.level;
    const std::vector<LevelProblem> problems = checkLevel(t);
    for (const LevelProblem& p : problems) note((p.blocks ? "! " : "- ") + p.text);
    if (problems.empty()) note(lv.empty() ? "Nothing to check yet" : "No problems found");
    if (lv.location) {
        actButton("testAttempt", "Walk it  [F5]");
    } else if (lv.requiredCount() > 0) {
        actButton("testAttempt", "Playtest  [F5]");
        const std::string how = lv.proof.help == "none" ? "unaided" : lv.proof.help;
        note(levelVerified(t)  ? "Verified: won in " + formatFixed(lv.proof.time, 1) + " s, " + how
             : lv.proof.set() ? "Changed since your win: retest"
                              : "Not verified: win a playtest");
    }
}

void Builder::storyPage() {
    const LevelData& lv = editor.terrain().level;
    title("Story");
    if (!editor.terrainEditor().offersEvents()) {
        note("Scripting is for levels: a training");
        note("course runs without a story.");
        chooserRow("levelUse", "Use:", {{"level", "Level"}, {"course", "Level or course"}, {"location", "Location"}});
        if (lv.events.empty() && lv.npcs.empty()) return;
        curY -= lm.gapXS();
    }
    if (section("actors", "Actors", (int)lv.npcs.size())) {
        for (size_t i = 0; i < lv.npcs.size(); ++i)
            fullButton("sel:n" + num((int)i), lv.npcs[i].name.empty() ? "Actor " + num(lv.npcs[i].id) : lv.npcs[i].name);
        if (lv.npcs.empty()) note("None: place a Story Actor (left)");
    }
    curY -= lm.gapXS();
    if (section("events", "Events", (int)lv.events.size())) {
        for (size_t i = 0; i < lv.events.size(); ++i) fullButton("sel:t" + num((int)i), eventRow(lv, lv.events[i]));
        if (lv.events.empty()) note("None: place a Timer or a When...");
    }
    curY -= lm.gapXS();
    if (section("talks", "Conversations", (int)lv.talks.size())) {
        for (const LevelTalk& tk : lv.talks)
            fullButton("talkEdit:" + num(tk.id), talkLabel(tk) + " (" + num((int)tk.nodes.size()) + ")");
        fullButton("talkNew", "New Conversation");
    }
    if (lv.location) {
        curY -= lm.gapXS();
        if (section("shops", "Shops", (int)lv.shops.size())) {
            // What a shelf can hold (read once: the robot packs are large files).
            static const Options goods = [] {
                Options out;
                for (const CatalogEntry& e : partCatalog()) out.push_back({"part:" + e.id, "Part: " + e.label});
                for (const std::string& pack : shopPackNames()) {
                    out.push_back({"robot:" + pack, "Robot: " + pack});
                    for (const std::string& skill : shopPackSkills(pack))
                        out.push_back({"skill:" + pack + ":" + skill, "Skill: " + skill + " (" + pack + ")"});
                }
                return out;
            }();
            for (size_t i = 0; i < lv.shops.size(); ++i) {
                const LevelShop& s = lv.shops[i];
                const std::string n = num((int)i);
                fieldRow("tShopId:" + n, "Id:", s.id);
                fieldRow("tShopName:" + n, "Name:", s.name);
                const std::vector<ShopItem> stock = parseShopStock(s.stock);
                for (size_t k = 0; k < stock.size(); ++k) {
                    const ShopItem& item = stock[k];
                    const std::string what = item.kind == ShopItem::Kind::Part    ? "Part: " + item.id
                                             : item.kind == ShopItem::Kind::Robot ? "Robot: " + item.id
                                                                                  : "Skill: " + item.skill + " (" + item.id + ")";
                    note(what);
                    fieldRow("tShopPrice:" + n + "." + num((int)k), "  Price:", item.price >= 0 ? num(item.price) : "default");
                    fullButton("shopDrop:" + n + "." + num((int)k), "Remove " + what);
                }
                chooserRow("shopItem." + n, "", goods, "Add an item...");
                note("Opened by the effect shop:" + s.id);
                fullButton("shopDel:" + n, "Delete Shop '" + s.id + "'");
                curY -= lm.gapS();
            }
            fullButton("shopAdd", "New Shop");
        }
    }
    curY -= lm.gapXS();
    int triggers = 0;
    for (const LevelZone& z : lv.zones) triggers += z.kind == LevelZone::Kind::Trigger;
    if (section("triggers", "Trigger zones", triggers)) {
        for (size_t i = 0; i < lv.zones.size(); ++i)
            if (lv.zones[i].kind == LevelZone::Kind::Trigger) fullButton("sel:z" + num((int)i), zoneLabel(lv.zones[i]));
        if (triggers == 0) note("None: place a Trigger Zone");
    }
    curY -= lm.gapXS();
    if (section("storyHelp", "How to")) {
        note("An event is 'when ..., do ...'");
        note("Select one: pick what fires it,");
        note("then add what it does");
        note("Violet arrows: what it acts on");
        note("Dashed: what it waits for");
        note("Violet ring: not there at the start");
    }
}

void Builder::settingsPage() {
    const TerrainDesign& t = editor.terrain();
    const LevelData& lv = t.level;
    title(t.name);
    fieldRow("tLevelName", "Name:", t.name);
    fieldRow("tLevelBrief", "Briefing:", lv.brief);
    chooserRow("levelUse", "Use:", {{"level", "Level"}, {"course", "Level or course"}, {"location", "Location"}});
    if (lv.location) {
        note("A place to walk around in: no");
        note("robot, nothing to win. [F5] walks it.");
    }
    curY -= lm.gapXS();
    if (section("check", "Check")) levelCheck();
    curY -= lm.gapXS();
    if (section("levelFile", "File")) {
        fullButton("saveUserLevel", "Save to My Levels");
        buttonPair("levelSaveAs", "Save As...", "levelNew", "New Level");
        fullButton("terrainEditToggle", "Back to the workshop  [Tab]");
    }
}

}  // namespace props
}  // namespace mech
