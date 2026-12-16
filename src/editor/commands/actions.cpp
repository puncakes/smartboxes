#include "editor/commands/actions.h"
#include "render/sprite.h"
#include "editor/editor.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {

template <class E>
E cycleEnum(E v, int count) {
    return (E)(((int)v + 1) % count);
}

// ---- The selected item, if it is of that kind ----
DesignPart* selectedPart(Editor& e) {
    return e.selection().is(SelType::Part) ? e.design().findPart(e.selection().id) : nullptr;
}
DesignJoint* selectedJoint(Editor& e) {
    return e.selection().is(SelType::Joint) ? e.design().findJoint(e.selection().id) : nullptr;
}
const DesignJoint* selectedJoint(const Editor& e) {
    return e.selection().is(SelType::Joint) ? e.design().findJoint(e.selection().id) : nullptr;
}
DesignThruster* selectedThruster(Editor& e) {
    return e.selection().is(SelType::Thruster) ? e.design().findThruster(e.selection().id) : nullptr;
}
const DesignThruster* selectedThruster(const Editor& e) {
    return e.selection().is(SelType::Thruster) ? e.design().findThruster(e.selection().id) : nullptr;
}
DesignSensor* selectedSensor(Editor& e) {
    return e.selection().is(SelType::Sensor) ? e.design().findSensor(e.selection().id) : nullptr;
}
const DesignSensor* selectedSensor(const Editor& e) {
    return e.selection().is(SelType::Sensor) ? e.design().findSensor(e.selection().id) : nullptr;
}
DesignRaySensor* selectedRaySensor(Editor& e) {
    return e.selection().is(SelType::RaySensor) ? e.design().findRaySensor(e.selection().id) : nullptr;
}
const DesignRaySensor* selectedRaySensor(const Editor& e) {
    return e.selection().is(SelType::RaySensor) ? e.design().findRaySensor(e.selection().id) : nullptr;
}

// ---- Actions that take more than a line ----

// Next material preset; friction and restitution follow it.
void cycleMaterial(DesignPart& p) {
    p.material = cycleEnum(p.material, kPartMaterialCount);
    double density = 0;
    partMaterialValues(p.material, p.friction, p.restitution, density);
}

// Next sprite of gfx/parts (after the last one: none, the flat shape).
void cycleArt(DesignPart& p) {
    const std::vector<std::string> names = spriteNames();
    const auto it = std::find(names.begin(), names.end(), p.art);
    if (p.art.empty())
        p.art = names.empty() ? "" : names.front();
    else
        p.art = it == names.end() || it + 1 == names.end() ? "" : *(it + 1);
}

// Mass = area x the material's density (1 for a custom material).
void setMassFromMaterial(DesignPart& p) {
    double f, r, density = 1.0;
    if (!partMaterialValues(p.material, f, r, density)) density = 1.0;
    p.mass = std::max(0.05, p.area() * density);
}

// Hinge -> Piston -> Wheel. A new piston slides along A -> B; a wheel's suspension travels along
// world up, and a wheel has no position target, so Servo control falls back to Speed.
void cycleJointType(const RobotDesign& design, DesignJoint& j) {
    j.type = cycleEnum(j.type, 3);
    const DesignPart* pa = design.findPart(j.bodyA);
    if (j.type == DesignJoint::Type::Wheel) {
        j.axisAngle = M_PI / 2 - (pa ? pa->angle : 0.0);
        if (j.control == DesignJoint::Control::Servo) j.control = DesignJoint::Control::Speed;
    } else if (j.type == DesignJoint::Type::Piston) {
        const DesignPart* pb = design.findPart(j.bodyB);
        if (pa && pb) {
            Vec2 d = pb->pos - pa->pos;
            if (d.length() > 1e-6) j.axisAngle = std::atan2(d.y, d.x) - pa->angle;
        }
    }
}

// Speed -> Servo -> Spring -> Passive (wheels skip Servo).
void cycleJointControl(DesignJoint& j) {
    j.control = cycleEnum(j.control, 4);
    if (j.type == DesignJoint::Type::Wheel && j.control == DesignJoint::Control::Servo)
        j.control = DesignJoint::Control::Spring;
}

void toggleParentChooser(Editor& e, const std::string& slot) {
    e.tools().parentChooser = e.tools().parentChooser == slot ? "" : slot;
    e.tools().pickParentSlot.clear();
}

// "act:parent:<slot>:<part id>": a row of an open parent chooser.
void setParentFromArg(Editor& e, const std::string& arg) {
    const size_t c = arg.find(':');
    if (c != std::string::npos) e.tools().setParent(arg.substr(0, c), std::atoi(arg.c_str() + c + 1));
}
bool isCurrentParent(const Editor& e, const std::string& arg) {
    const size_t c = arg.find(':');
    if (c == std::string::npos) return false;
    int parent, child;
    e.tools().selectionParents(parent, child);
    return std::atoi(arg.c_str() + c + 1) == (arg.substr(0, c) == "B" ? child : parent);
}

void cycleTerrainType(Editor& e) {
    const TerrainDesign& t = e.terrain();
    const int cur = t.generator.enabled ? (int)t.generator.type : (int)TerrainGenType::Flat;
    e.terrainEditor().setType((TerrainGenType)((cur + 1) % kTerrainGenTypeCount));
}

// ---------------------------------------------------------------------------
// Pick lists of the level designer: name, what is chosen now, choosing a value, tooltip.
// `index`: the number after the name's dot (objType.2 -> 2), -1 without one.
// ---------------------------------------------------------------------------
struct ChooserSpec {
    const char* name;
    std::string (*get)(const Editor&, int index);
    void (*set)(Editor&, int index, const std::string& value);
    const char* help;
};

using TSel = TerrainEditor::Sel;

template <class T>
const T* selectedOf(const Editor& e, TSel type, const std::vector<T>& list) {
    const TerrainEditor& te = e.terrainEditor();
    return te.selType() == type && te.selA() >= 0 && te.selA() < (int)list.size() ? &list[te.selA()] : nullptr;
}
const LevelAction* selectedAction(const Editor& e, int index) {
    const LevelEvent* ev = selectedOf(e, TSel::Event, e.terrain().level.events);
    return ev && index >= 0 && index < (int)ev->actions.size() ? &ev->actions[index] : nullptr;
}
const LevelObjective* objectiveAt(const Editor& e, int index) {
    const auto& obs = e.terrain().level.objectives;
    return index >= 0 && index < (int)obs.size() ? &obs[index] : nullptr;
}
std::string num(int v) {
    return std::to_string(v);
}

const ChooserSpec kChoosers[] = {
    {"zoneKind",
     [](const Editor& e, int) {
         const LevelZone* z = selectedOf(e, TSel::Zone, e.terrain().level.zones);
         return z ? num((int)z->kind) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setZoneKind((LevelZone::Kind)std::atoi(v.c_str())); },
     "Kind of the selected zone: goal (green) and checkpoint (blue) are places objectives send the robot to; hazard "
     "(red) loses the level as soon as the chest enters it; switch (orange) opens the doors that name it while the "
     "robot's chest or a crate is inside."},
    {"enemyKind",
     [](const Editor& e, int) {
         const LevelEnemy* x = selectedOf(e, TSel::Enemy, e.terrain().level.enemies);
         return x ? num((int)x->kind) : std::string();
     },
     [](Editor& e, int, const std::string& v) {
         e.terrainEditor().setEnemyKind((LevelEnemy::Kind)std::atoi(v.c_str()));
     },
     "Kind of the selected enemy. Target: harmless, something to shoot. Turret: stands still and shoots the nearest "
     "robot part it can see within its range. Drone: a turret that flies back and forth."},
    {"propKind",
     [](const Editor& e, int) {
         const LevelProp* p = selectedOf(e, TSel::Prop, e.terrain().level.props);
         return p ? num((int)p->kind) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setPropKind((LevelProp::Kind)std::atoi(v.c_str())); },
     "Kind of the selected object. Crate: a loose box to push, carry (sticky grip) or deliver. Platform: moves to "
     "the outlined place and back, forever. Door: blocks the way until its switch zone is pressed."},
    {"propZone",
     [](const Editor& e, int) {
         const LevelProp* p = selectedOf(e, TSel::Prop, e.terrain().level.props);
         return p ? num(p->zoneId) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setPropZone(std::atoi(v.c_str())); },
     "The switch zone that opens this door (a thin line joins them). The door is open while the robot's chest or a "
     "crate is inside that zone. None = it never opens."},
    {"spawnerKind",
     [](const Editor& e, int) {
         const LevelSpawner* s = selectedOf(e, TSel::Spawner, e.terrain().level.spawners);
         return !s ? std::string() : num(s->make == LevelSpawner::Make::Item ? kLevelEnemyKindCount : (int)s->proto.kind);
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setSpawnerKind(std::atoi(v.c_str())); },
     "What this spawner brings in: targets, turrets, drones or collectibles. Each one appears at a random place "
     "inside the area."},
    {"eventWhen",
     [](const Editor& e, int) {
         const LevelEvent* ev = selectedOf(e, TSel::Event, e.terrain().level.events);
         return ev ? num((int)ev->when) : std::string();
     },
     [](Editor& e, int, const std::string& v) {
         e.terrainEditor().setEventWhen((LevelEvent::When)std::atoi(v.c_str()));
     },
     "What makes this event fire: the start, a level time, every so often, the robot entering a zone, an objective "
     "being done, an enemy destroyed, an item collected, or another event firing."},
    {"eventRef",
     [](const Editor& e, int) {
         const LevelEvent* ev = selectedOf(e, TSel::Event, e.terrain().level.events);
         return ev ? num(ev->ref) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setEventRef(std::atoi(v.c_str())); },
     "Which zone, objective, enemy, item or event this one waits for (a dashed line joins them). For enemies and "
     "items the first choice is 'none left'."},
    {"actDoes",
     [](const Editor& e, int i) {
         const LevelAction* a = selectedAction(e, i);
         return !a ? std::string() : a->type == LevelAction::Type::Hide ? std::string("hide") : std::string("show");
     },
     [](Editor& e, int i, const std::string& v) {
         e.terrainEditor().setActionType(i, v == "hide" ? LevelAction::Type::Hide : LevelAction::Type::Show);
     },
     "Show: the element is not there at the start and appears when the event fires. Hide: it is there and goes away "
     "(it then counts as neither destroyed nor collected)."},
    {"actTarget",
     [](const Editor& e, int i) {
         const LevelAction* a = selectedAction(e, i);
         if (!a) return std::string();
         if (a->type == LevelAction::Type::Talk) return "t" + num(a->target);
         const char k = a->kind == LevelAction::Target::Enemy     ? 'e'
                        : a->kind == LevelAction::Target::Item    ? 'i'
                        : a->kind == LevelAction::Target::Npc     ? 'n'
                        : a->kind == LevelAction::Target::Spawner ? 'w'
                        : a->kind == LevelAction::Target::Decor   ? 'd'
                                                                  : '-';
         return k == '-' ? std::string("-") : std::string(1, k) + num(a->target);
     },
     [](Editor& e, int i, const std::string& v) {
         if (!v.empty()) e.terrainEditor().setActionTarget(i, v[0], std::atoi(v.c_str() + 1));
     },
     "What this action is about: the enemy, pickup or story actor it shows, hides or moves, the spawner it fires, "
     "or who says a line of dialog (a small speech bubble marks the actor, and its name goes in front of the text; "
     "no one = a plain text box)."},
    {"shopItem", [](const Editor&, int) { return std::string(); },
     [](Editor& e, int shop, const std::string& v) {
         e.terrainEditor().addShopItem(shop, v);
         e.terrainEditor().closeChooser();
     },
     "Put something on this shop's shelf: a part of the catalog (it stays locked in the Parts Library until the "
     "player buys it), a shipped robot (the player gets a copy with its trained networks) or one trained skill of "
     "a shipped robot (added to a robot of the player's that has the same body)."},
    {"addAction", [](const Editor&, int) { return std::string(); },
     [](Editor& e, int, const std::string& v) {
         e.terrainEditor().addAction(v);
         e.terrainEditor().closeChooser();
     },
     "Add something this event does when it fires. Dialog, camera and story-actor moves are only shown and never "
     "change what happens; showing, hiding, spawning and moving an enemy change the level (they happen in training "
     "too, and a verified level has to be won again). Dragging the event's violet knob onto an element adds an "
     "action too."},
    {"objType",
     [](const Editor& e, int i) {
         const LevelObjective* o = objectiveAt(e, i);
         return o ? num((int)o->type) : std::string();
     },
     [](Editor& e, int i, const std::string& v) {
         e.terrainEditor().setObjectiveType(i, (LevelObjective::Type)std::atoi(v.c_str()));
     },
     "What this objective asks for: reach a zone, collect pickups, survive for a time, stay in a zone, destroy "
     "enemies, deliver crates to a zone, or keep crates intact."},
    {"objZone",
     [](const Editor& e, int i) {
         const LevelObjective* o = objectiveAt(e, i);
         return o ? num(o->zoneId) : std::string();
     },
     [](Editor& e, int i, const std::string& v) { e.terrainEditor().setObjectiveZone(i, std::atoi(v.c_str())); },
     "The zone this objective is about: any goal, checkpoint or switch zone of the level."},
    {"control", [](const Editor& e, int) { return num((int)e.terrain().level.control); },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setControl((LevelControl)std::atoi(v.c_str())); },
     "Who drives the robot when this level is attempted. Autonomous: its trained networks only. Assisted: the "
     "networks drive and the player may spend the assists set below (waypoints, recover, extra time) without taking "
     "control. Piloted: the player also switches trained skills with the test keys. Any help costs the 'unaided' "
     "star."},
    {"npcTint",
     [](const Editor& e, int) {
         const LevelNpc* c = selectedOf(e, TSel::Npc, e.terrain().level.npcs);
         return c ? num(c->tint) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setNpcTint(std::atoi(v.c_str())); },
     "The colour this story actor is drawn in, to tell actors apart."},
    {"npcArt",
     [](const Editor& e, int) {
         const LevelNpc* c = selectedOf(e, TSel::Npc, e.terrain().level.npcs);
         return c ? (c->art.empty() ? std::string("-") : c->art) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setNpcArt(v == "-" ? "" : v); },
     "Who this is: one of the animated characters of gfx/characters (it idles, walks when an event moves it and "
     "gestures while it speaks), or a simple figure in a colour of your choice. Shown only."},
    {"npcTalk",
     [](const Editor& e, int) {
         const LevelNpc* c = selectedOf(e, TSel::Npc, e.terrain().level.npcs);
         return c ? num(c->talk) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setNpcTalk(std::atoi(v.c_str())); },
     "What the player gets by walking up to this actor and using it [E]: one of the level's conversations, or "
     "nothing. 'New conversation' makes one and opens the dialog editor. In a robot level nobody walks up to "
     "actors: start a conversation there with an event's Talk action."},
    {"eventUse",
     [](const Editor& e, int) {
         const LevelEvent* ev = selectedOf(e, TSel::Event, e.terrain().level.events);
         if (!ev || ev->ref <= 0) return std::string();
         const char k = ev->refKind == LevelAction::Target::Npc     ? 'n'
                        : ev->refKind == LevelAction::Target::Zone  ? 'z'
                        : ev->refKind == LevelAction::Target::Decor ? 'd'
                                                                    : '-';
         return k == '-' ? std::string() : std::string(1, k) + num(ev->ref);
     },
     [](Editor& e, int, const std::string& v) {
         if (!v.empty()) e.terrainEditor().setEventUse(v[0], std::atoi(v.c_str() + 1));
     },
     "What the player has to use [E] for this event to fire: a story actor, a zone to stand in, or a scenery "
     "object (a door, a notice board). It fires every time; give it a condition to limit that."},
    // Scenery: `index` of layerSlot is the layer's id.
    {"layerSlot",
     [](const Editor& e, int id) {
         const SceneLayer* l = e.terrain().scenery.findLayer(id);
         return l ? num((int)l->slot) : std::string();
     },
     [](Editor& e, int id, const std::string& v) {
         e.terrainEditor().setLayerSlot(id, (SceneLayer::Slot)std::clamp(std::atoi(v.c_str()), 0, kSceneSlotCount - 1));
     },
     "Where the layer is drawn. Backdrop: behind the ground, following the camera slowly (its parallax). Behind the "
     "walkway: on the walkway's far edge, where buildings and trees stand. With the actors: at the robot's depth, "
     "drawn before it. Front edge: over the robot, on the near edge. Foreground: over everything, sweeping past "
     "faster than the ground. The pictures stay where they are on the canvas."},
    {"decorLayer",
     [](const Editor& e, int) {
         const SceneDecor* d = selectedOf(e, TSel::Decor, e.terrain().scenery.decor);
         return d ? num(d->layer) : std::string();
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setDecorLayer(std::atoi(v.c_str())); },
     "The layer the selected pictures are on. They stay where they are on the canvas; what changes is what they are "
     "drawn behind and in front of, and how they move with the camera."},
    {"levelUse",
     [](const Editor& e, int) {
         const LevelData& lv = e.terrain().level;
         return std::string(lv.location ? "location" : lv.attemptOnly ? "level" : "course");
     },
     [](Editor& e, int, const std::string& v) { e.terrainEditor().setLevelUse(v); },
     "Level: the file is an exam. The workshop's Load Terrain refuses it, so it can not be used as a training "
     "course; it is attempted from Play Levels, and the Story mode can script it. Level or course: it can be both, "
     "without scripting. Location: a place the player's character walks around in (a town, a trail): no robot, "
     "no objectives; its actors, conversations, doors and events are what it is for. Playtest [F5] walks it."},
};

// "objType.2" -> its table row and 2 (-1 without an index).
const ChooserSpec* findChooser(const std::string& id, int& index) {
    const size_t dot = id.find('.');
    const std::string name = id.substr(0, dot);
    index = dot == std::string::npos ? -1 : std::atoi(id.c_str() + dot + 1);
    for (const ChooserSpec& c : kChoosers)
        if (name == c.name) return &c;
    return nullptr;
}

// "pickSet:<id>:<value>" without the prefix.
void chooserSet(Editor& e, const std::string& arg) {
    const size_t c = arg.find(':');
    if (c == std::string::npos) return;
    int index = -1;
    const ChooserSpec* spec = findChooser(arg.substr(0, c), index);
    if (!spec) return;
    spec->set(e, index, arg.substr(c + 1));
    if (e.terrainEditor().chooser() == arg.substr(0, c)) e.terrainEditor().closeChooser();
}
bool chooserIsSet(const Editor& e, const std::string& arg) {
    const size_t c = arg.find(':');
    return c != std::string::npos && chooserValue(e, arg.substr(0, c)) == arg.substr(c + 1);
}

// ---------------------------------------------------------------------------
// The table: id, is-prefix, click, shows-as-on, tooltip.
// ---------------------------------------------------------------------------
const ActionSpec kActions[] = {
    // ---- Level designer: pick lists, lists of elements ----
    {"pick:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().toggleChooser(arg); },
     [](const Editor& e, const std::string& arg) { return e.terrainEditor().chooser() == arg; }, nullptr},
    {"pickSet:", true, chooserSet, chooserIsSet, "Choose this."},
    {"sel:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().selectTag(arg, true); }, nullptr,
     "Select it and bring it into view (its mode opens with it)."},
    // ---- Level designer: scenery layers (the argument is the layer's id) and pictures ----
    {"layerPick:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().setActiveLayer(std::atoi(arg.c_str())); },
     [](const Editor& e, const std::string& arg) { return e.terrainEditor().activeLayer() == std::atoi(arg.c_str()); },
     "Make this the active layer: pictures placed from the palette go onto it, and its settings open here. The list "
     "runs from the furthest back (top) to the nearest."},
    {"layerAdd", false, [](Editor& e, const std::string&) { e.terrainEditor().addLayer(); }, nullptr,
     "Add a draw layer after the active one (the first click makes the five standard layers: far background, "
     "background, behind, front, foreground)."},
    {"layerDel:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().removeLayer(std::atoi(arg.c_str())); },
     nullptr, "Delete this layer and every picture on it. Undo with Ctrl+Z."},
    {"layerUp:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().moveLayer(std::atoi(arg.c_str()), -1); },
     nullptr, "Draw this layer earlier: behind the layer before it (layers of one kind are drawn in list order)."},
    {"layerDown:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().moveLayer(std::atoi(arg.c_str()), 1); },
     nullptr, "Draw this layer later: in front of the layer after it."},
    {"layerHide:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().toggleLayerHidden(std::atoi(arg.c_str())); },
     [](const Editor& e, const std::string& arg) { return e.terrainEditor().layerHidden(std::atoi(arg.c_str())); },
     "Hide this layer while designing (to reach what is behind it). Only here: the game always draws it."},
    {"layerLock:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().toggleLayerLocked(std::atoi(arg.c_str())); },
     [](const Editor& e, const std::string& arg) { return e.terrainEditor().layerLocked(std::atoi(arg.c_str())); },
     "Lock this layer: it is drawn, but clicks go through it to what is behind."},
    {"decorFlip", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleDecorFlip(); }, nullptr,
     "Mirror the selected pictures left to right."},
    {"decorBack", false, [](Editor& e, const std::string&) { e.terrainEditor().orderDecor(-1); }, nullptr,
     "Draw this picture behind the one before it on its layer ([ key)."},
    {"decorFront", false, [](Editor& e, const std::string&) { e.terrainEditor().orderDecor(1); }, nullptr,
     "Draw this picture in front of the next one on its layer (] key)."},
    // ---- Level designer: conversations (the argument is the conversation's id) ----
    {"shopAdd", false, [](Editor& e, const std::string&) { e.terrainEditor().addShop(); }, nullptr,
     "A new shop for this location. It has no place of its own: whatever applies the effect shop:ID opens it (a "
     "conversation line's Does, an event's Story effect, a door that leads to shop:ID)."},
    {"shopDel:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().removeShop(std::atoi(arg.c_str())); },
     nullptr, "Delete this shop. Undo with Ctrl+Z."},
    {"shopDrop:", true,
     [](Editor& e, const std::string& arg) {
         const size_t dot = arg.find('.');
         e.terrainEditor().removeShopItem(std::atoi(arg.c_str()), dot == std::string::npos ? -1 : std::atoi(arg.c_str() + dot + 1));
     },
     nullptr, "Take this item off the shelf."},
    {"talkNew", false,
     [](Editor& e, const std::string&) { e.terrainEditor().editTalk(e.terrainEditor().addTalk()); }, nullptr,
     "A new conversation, opened in the dialog editor. Start it from a story actor (its 'When used') or from an "
     "event (a Talk action)."},
    {"talkEdit:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().editTalk(std::atoi(arg.c_str())); },
     nullptr, "Open this conversation in the dialog editor: its lines, replies, conditions and effects."},
    {"levelDelete", false, [](Editor& e, const std::string&) { e.terrainEditor().deleteSelected(); }, nullptr,
     "Remove what is selected from the level (Del key). Objectives and events that named it let go of it. Undo with "
     "Ctrl+Z."},
    {"levelSaveAs", false, [](Editor& e, const std::string&) { e.ui().showTerrainSaveDialog(); }, nullptr,
     "Save the level to a file of your choice (to share it, or to keep working copies). 'Save to My Levels' is what "
     "puts it in the game's level list."},
    {"levelNew", false, [](Editor& e, const std::string&) { e.terrainEditor().newLevel(); }, nullptr,
     "Start a new, empty level and open it in the Level Designer. Ctrl+Z brings the terrain you had back."},
    // ---- Robot (nothing selected) ----
    {"selfCollisionToggle", false,
     [](Editor& e, const std::string&) { e.design().selfCollision = !e.design().selfCollision; },
     [](const Editor& e, const std::string&) { return e.design().selfCollision; },
     "When on, a robot's own parts collide with each other (parts joined directly by a joint still don't). Off lets "
     "limbs overlap freely."},
    {"act:clockEvolve", false,
     [](Editor& e, const std::string&) { e.design().brain.clockEvolve = !e.design().brain.clockEvolve; },
     [](const Editor& e, const std::string&) { return e.design().brain.clockEvolve; },
     "Evolved: adds a network output that speeds the clocks up or down (0.5x to 2x). Fixed: clocks always run at Clock "
     "Hz."},
    {"act:goalCompass", false,
     [](Editor& e, const std::string&) { e.design().brain.goalCompass = !e.design().brain.goalCompass; },
     [](const Editor& e, const std::string&) { return e.design().brain.goalCompass; },
     "Adds 3 inputs: direction to the terrain's finish line (sin, cos in the chest frame) and distance to it. Points "
     "forward when there is no finish."},
    {"act:enemyCompass", false,
     [](Editor& e, const std::string&) { e.design().brain.enemyCompass = !e.design().brain.enemyCompass; },
     [](const Editor& e, const std::string&) { return e.design().brain.enemyCompass; },
     "Adds 3 inputs: direction to the nearest enemy still alive (sin, cos in the chest frame) and its distance (1 = "
     "20 m or more). All quiet (0, 0, 1) when there is none. Train with courses that have enemies (generator "
     "'enemies')."},
    {"act:energy", false,
     [](Editor& e, const std::string&) { e.design().brain.energyEnabled = !e.design().brain.energyEnabled; },
     [](const Editor& e, const std::string&) { return e.design().brain.energyEnabled; },
     "Gives the robot a battery: motors, thrusters and jumps use energy, it regenerates slowly, and actuators stop "
     "when it is empty. Adds an 'energy' input."},
    // ---- Part ----
    {"toggleShape", false, [](Editor& e, const std::string&) { e.togglePartShape(e.selection().id); }, nullptr,
     nullptr},
    {"act:shapeCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) e.togglePartShape(p->id);
     },
     nullptr,
     "Switch the part's shape: Box -> Circle -> Capsule -> Polygon. The size is converted so the part stays about as "
     "big."},
    {"act:artCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) cycleArt(*p);
     },
     nullptr,
     "The picture this part is drawn with: steps through the sprites in gfx/parts, then back to none (the plain "
     "shape). It is stretched over the part's box and changes nothing about the physics. Catalog parts come with "
     "theirs."},
    {"act:materialCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) cycleMaterial(*p);
     },
     nullptr,
     "Material preset: sets friction and bounciness (Rubber grips and bounces, Ice slides, Metal is dense). Editing "
     "either value makes it Custom."},
    {"act:autoMass", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) setMassFromMaterial(*p);
     },
     nullptr, "Set the mass from the part's area times the material's density (Custom uses 1 kg/m^2)."},
    // ---- Joint ----
    {"jointMotorToggle", false,
     [](Editor& e, const std::string&) {
         if (auto* j = e.design().findJoint(e.selection().id)) j->motorEnabled = !j->motorEnabled;
     },
     [](const Editor& e, const std::string&) {
         auto* j = e.design().findJoint(e.selection().id);
         return j && j->motorEnabled;
     },
     "Turn the motor on or off. Off = the joint swings freely (its network output still exists but does nothing). On "
     "wheels in Spring mode: whether the network drives the wheel."},
    {"jointLimitToggle", false,
     [](Editor& e, const std::string&) {
         if (auto* j = e.design().findJoint(e.selection().id)) j->limitEnabled = !j->limitEnabled;
     },
     [](const Editor& e, const std::string&) {
         auto* j = e.design().findJoint(e.selection().id);
         return j && j->limitEnabled;
     },
     "Restrict how far the joint can rotate (hinge) or slide (piston), relative to the pose in the editor."},
    {"act:jointType", false,
     [](Editor& e, const std::string&) {
         if (auto* j = selectedJoint(e)) cycleJointType(e.design(), *j);
     },
     nullptr,
     "Hinge: rotates around the anchor. Piston: the child slides along an axis without rotating. Wheel: the child "
     "spins freely on a sprung suspension."},
    {"act:jointControl", false,
     [](Editor& e, const std::string&) {
         if (auto* j = selectedJoint(e)) cycleJointControl(*j);
     },
     nullptr,
     "What the network output does. Speed: motor speed. Servo: target position within the limits. Spring: shifts a "
     "spring's rest position. Passive: nothing (spring only, no output)."},
    {"act:senseLoad", false,
     [](Editor& e, const std::string&) {
         if (auto* j = selectedJoint(e)) j->senseLoad = !j->senseLoad;
     },
     [](const Editor& e, const std::string&) {
         auto* j = selectedJoint(e);
         return j && j->senseLoad;
     },
     "Adds an input with the motor's current torque/force as a fraction of its maximum, so the robot can feel weight "
     "on a leg."},
    {"act:swapAB", false,
     [](Editor& e, const std::string&) {
         if (e.selection().is(SelType::Joint) && e.design().swapJointBodies(e.selection().id))
             e.showToast("Swapped parent and child");
     },
     nullptr, "Swap parent and child. Limits and the slide axis are converted so the joint behaves the same."},
    // ---- Thruster ----
    {"act:thrusterMode", false,
     [](Editor& e, const std::string&) {
         if (auto* t = selectedThruster(e)) t->mode = cycleEnum(t->mode, 3);
     },
     [](const Editor& e, const std::string&) {
         auto* t = selectedThruster(e);
         return t && t->fires();
     },
     "Continuous: the network sets the thrust each step. Jump (impulse): a positive output fires one kick, then waits "
     "for the cooldown. Gun: a positive output fires one shot along the nozzle at the first enemy in its line, then "
     "waits for the cooldown."},
    // ---- Contact sensor ----
    {"act:senseForce", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseForce = !s->senseForce;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseForce;
     },
     "Adds an input: how hard the parent part presses on the ground, relative to the robot's weight (0..1)."},
    {"act:senseSlope", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseSlope = !s->senseSlope;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseSlope;
     },
     "Adds an input: tilt of the ground the parent part touches (positive = rising ahead)."},
    {"act:senseHeight", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseHeight = !s->senseHeight;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseHeight;
     },
     "Adds an input: the parent part's height above the terrain (1 = nothing within range below)."},
    {"act:senseAccel", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseAccel = !s->senseAccel;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseAccel;
     },
     "Adds 2 inputs: the parent part's acceleration (x, y) in the chest frame - an accelerometer for impacts and "
     "falls."},
    {"act:gripCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->grip = cycleEnum(s->grip, 3);
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->grip != DesignSensor::Grip::None;
     },
     "Grip actuator on the parent part (adds an output). Variable friction: the network sets how grippy it is. Sticky: "
     "it welds to the ground while touching and the output is positive."},
    // ---- Ray sensor ----
    {"rayWorldToggle", false,
     [](Editor& e, const std::string&) {
         if (auto* s = e.design().findRaySensor(e.selection().id)) s->worldAligned = !s->worldAligned;
     },
     [](const Editor& e, const std::string&) {
         auto* s = e.design().findRaySensor(e.selection().id);
         return s && s->worldAligned;
     },
     "Gimballed: the fan keeps its angle in the world (stays level as the part tilts). Body: the fan rotates with the "
     "part."},
    {"act:rayHitType", false,
     [](Editor& e, const std::string&) {
         if (auto* r = selectedRaySensor(e)) r->senseHitType = !r->senseHitType;
     },
     [](const Editor& e, const std::string&) {
         auto* r = selectedRaySensor(e);
         return r && r->senseHitType;
     },
     "Adds 2 inputs per ray: whether the hit is an obstacle, and whether it is past the finish line."},
    {"act:rayEnemy", false,
     [](Editor& e, const std::string&) {
         if (auto* r = selectedRaySensor(e)) r->senseEnemy = !r->senseEnemy;
     },
     [](const Editor& e, const std::string&) {
         auto* r = selectedRaySensor(e);
         return r && r->senseEnemy;
     },
     "The rays also stop at enemies (not only at terrain), and each ray gets one more input: the hit is an enemy."},
    // ---- Parent of the selected joint / attachment (slots "A", "B", "host") ----
    {"act:parentOpen:A", false, [](Editor& e, const std::string&) { toggleParentChooser(e, "A"); },
     [](const Editor& e, const std::string&) { return e.tools().parentChooser == "A"; },
     "Parent (body A) of this joint. Hinge angles, slide axes and limits are measured relative to it. Click to choose "
     "another part."},
    {"act:parentOpen:B", false, [](Editor& e, const std::string&) { toggleParentChooser(e, "B"); },
     [](const Editor& e, const std::string&) { return e.tools().parentChooser == "B"; },
     "Child (body B) of this joint: the part that moves relative to the parent. Click to choose another part from a "
     "list or on the canvas."},
    {"act:parentOpen:", true, [](Editor& e, const std::string& arg) { toggleParentChooser(e, arg); },
     [](const Editor& e, const std::string& arg) { return e.tools().parentChooser == arg; },
     "Part this item is attached to; it moves with that part. Click to choose another part (the item stays where it is "
     "in the world)."},
    {"act:pickParent:", true,
     [](Editor& e, const std::string& arg) {
         e.tools().pickParentSlot = arg;
         e.tools().parentChooser.clear();
     },
     [](const Editor& e, const std::string& arg) { return e.tools().pickParentSlot == arg; },
     "Click a part in the canvas to use it (Esc cancels)."},
    {"act:parent:", true, setParentFromArg, isCurrentParent,
     "Use this part. The item keeps its world position and direction."},
    {"delete", true, [](Editor& e, const std::string&) { e.deleteSelected(); }, nullptr,
     "Remove it from the design (Del key). Deleting a part also removes everything attached to it. Undo with Ctrl+Z."},
    // ---- Train tab ----
    {"strategyToggle", false,
     [](Editor& e, const std::string&) {
         EvoStrategyType& s = e.training().strategy;
         s = s == EvoStrategyType::NEAT ? EvoStrategyType::OpenAI_ES : EvoStrategyType::NEAT;
     },
     [](const Editor& e, const std::string&) { return e.training().strategy == EvoStrategyType::OpenAI_ES; },
     "Evolution algorithm. NEAT evolves network weights and structure. OpenAI-ES tunes a fixed-size network with "
     "gradient estimates from noise."},
    {"elitismToggle", false,
     [](Editor& e, const std::string&) { e.training().neat.elitism = !e.training().neat.elitism; },
     [](const Editor& e, const std::string&) { return e.training().neat.elitism; },
     "Copy the best robots unchanged into the next generation, so the best result is never lost."},
    {"esMirroredToggle", false,
     [](Editor& e, const std::string&) { e.training().es.mirroredSampling = !e.training().es.mirroredSampling; },
     [](const Editor& e, const std::string&) { return e.training().es.mirroredSampling; },
     "OpenAI-ES: test each noise sample with + and - sign (mirrored sampling). Reduces noise in the gradient "
     "estimate."},
    {"esAdamToggle", false, [](Editor& e, const std::string&) { e.training().es.useAdam = !e.training().es.useAdam; },
     [](const Editor& e, const std::string&) { return e.training().es.useAdam; },
     "OpenAI-ES: use the Adam optimizer for updates instead of plain gradient steps."},
    {"esRankNormToggle", false,
     [](Editor& e, const std::string&) { e.training().es.rankNormalization = !e.training().es.rankNormalization; },
     [](const Editor& e, const std::string&) { return e.training().es.rankNormalization; },
     "OpenAI-ES: use fitness ranks instead of raw values when estimating the gradient. More robust to outliers."},
    {"esRankTiesToggle", false,
     [](Editor& e, const std::string&) { e.training().es.tieAwareRanks = !e.training().es.tieAwareRanks; },
     [](const Editor& e, const std::string&) { return e.training().es.tieAwareRanks; },
     "OpenAI-ES, with RankNorm: robots with the same fitness share one rank. Without it their order is arbitrary, "
     "so a generation in which many robots score alike (all fall, all stand still) moves the network at random."},
    {"esObsNormToggle", false,
     [](Editor& e, const std::string&) { e.training().es.obsNormalization = !e.training().es.obsNormalization; },
     [](const Editor& e, const std::string&) { return e.training().es.obsNormalization; },
     "OpenAI-ES: scale every network input by its running mean and spread, measured over what the robots sense "
     "while training and saved with the network. Helps when inputs differ a lot in size. Training that continues "
     "a saved network follows that network: with it if it was trained so, without if not."},
    {"openFitness", false, [](Editor& e, const std::string&) { e.ui().showFitnessEditor(); }, nullptr,
     "Open the fitness editor: choose what 'good' means for evolution (distance, speed, staying upright, ...)."},
    {"clearSeed", false, [](Editor& e, const std::string&) { e.clearNetwork(); }, nullptr,
     "Forget the loaded network, so the next Run starts from random networks."},
    // ---- Terrain tab ----
    {"terrainTypeCycle", false, [](Editor& e, const std::string&) { cycleTerrainType(e); }, nullptr,
     "Cycle the generated terrain type (flat, hills, stairs, gaps, rubble, slope, mixed)."},
    {"terrainNewSeed", false, [](Editor& e, const std::string&) { e.terrainEditor().newSeed(); }, nullptr,
     "Generate a new random variation of the current terrain type."},
    {"terrainRandomToggle", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleRandomize(); },
     [](const Editor& e, const std::string&) { return e.terrainEditor().randomize(); },
     "Training on a new random terrain every generation, so robots learn to handle terrain in general. The champion is "
     "judged on fixed validation terrains."},
    {"terrainEditToggle", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleEditMode(); },
     [](const Editor& e, const std::string&) { return e.terrainEditor().editMode(); },
     "Open or leave the Level Designer (Tab): the canvas edits the terrain instead of the robot. Its modes (Ground, "
     "Gameplay, Story, Settings) each show their own palette on the left, whose elements are placed with a click "
     "and then dragged, resized and turned by their handles."},
    {"addObstacle", false, [](Editor& e, const std::string&) { e.terrainEditor().addObstacle(); }, nullptr,
     "Add a box obstacle to the terrain. This switches the terrain to hand-edited."},
    {"terrainSnapCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleSnap(); }, nullptr,
     "Grid snapping in terrain edit mode: what is dragged, placed or nudged with the arrow keys lands on multiples of "
     "this step (rotation: 15 degree steps). Click for the next step, or off. Holding Alt flips it for one drag."},
    {"addFinish", false, [](Editor& e, const std::string&) { e.terrainEditor().addFinish(); }, nullptr,
     "Add a finish line, used by Course Progress / Finish Bonus fitness, the goal compass and ray hit types."},
    {"terrainGoalToggle", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleGeneratorGoal(); },
     [](const Editor& e, const std::string&) { return e.terrain().generator.goalZone; },
     "Put a goal zone at the end of the generated course, with a 'reach it' objective. With items and 'new seed each "
     "gen' this makes training courses that are different every generation."},
    // ---- Terrain tab: level elements ----
    {"addZone", false, [](Editor& e, const std::string&) { e.terrainEditor().addZone(LevelZone::Kind::Goal); },
     nullptr,
     "Add a zone at the middle of the view: a box a robot's chest can be inside. Goal and checkpoint zones are "
     "targets of objectives; a hazard zone loses the level on entry. Drag it in the canvas, size it with the fields."},
    {"addItem", false, [](Editor& e, const std::string&) { e.terrainEditor().addItem(); }, nullptr,
     "Add a collectible item at the middle of the view. Any part of the robot touching it picks it up; every robot "
     "of a training population collects its own."},
    {"addEnemy", false, [](Editor& e, const std::string&) { e.terrainEditor().addEnemy(LevelEnemy::Kind::Target); },
     nullptr,
     "Add an enemy at the middle of the view (a harmless target; its Kind button makes it a turret or a drone). "
     "Robots destroy enemies with guns; every robot of a training population fights its own copy."},
    {"enemyKindCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleEnemyKind(); }, nullptr,
     "Kind of the selected enemy. Target: harmless, something to shoot. Turret: stands still and shoots the nearest "
     "robot part it can see within its range. Drone: a turret that flies back and forth."},
    {"zoneKindCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleZoneKind(); }, nullptr,
     "Kind of the selected zone: goal (green) and checkpoint (blue) are places objectives send the robot to; hazard "
     "(red) loses the level as soon as the chest enters it; switch (orange) opens the doors that name it while the "
     "robot's chest or a crate is inside."},
    {"addProp", false, [](Editor& e, const std::string&) { e.terrainEditor().addProp(LevelProp::Kind::Crate); },
     nullptr,
     "Add a crate at the middle of the view (its Kind button makes it a moving platform or a door). These are real "
     "objects: the robot pushes, rides and is blocked by them. Every robot of a training population gets its own."},
    {"propKindCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cyclePropKind(); }, nullptr,
     "Kind of the selected object. Crate: a loose box to push, carry (sticky grip) or deliver. Platform: moves to "
     "the outlined place and back, forever. Door: blocks the way until its switch zone is pressed."},
    {"propZoneCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cyclePropZone(); }, nullptr,
     "The switch zone that opens this door (a thin line joins them). The door is open while the robot's chest or a "
     "crate is inside that zone. None = it never opens."},
    {"propLatch", false, [](Editor& e, const std::string&) { e.terrainEditor().togglePropLatch(); }, nullptr,
     "Stays open: once the switch was pressed the door never closes again. Otherwise it closes when the switch is "
     "released, so something (a crate) has to hold it down."},
    // ---- Terrain tab: spawners and events ----
    {"spawnerKindCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleSpawnerKind(); }, nullptr,
     "What this spawner brings in: targets, turrets, drones or collectibles. Each one appears at a random place "
     "inside the area."},
    {"spawnerGround", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleSpawnerGround(); },
     [](const Editor& e, const std::string&) {
         const auto& te = e.terrainEditor();
         const auto& sp = e.terrain().level.spawners;
         return te.selType() == TerrainEditor::Sel::Spawner && te.selA() >= 0 && te.selA() < (int)sp.size() &&
                sp[te.selA()].onGround;
     },
     "On the ground: each one stands on the surface below its random place (only the area's width matters). "
     "Anywhere: it hangs wherever it lands inside the area."},
    {"eventWhenCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleEventWhen(); }, nullptr,
     "What makes this event fire: the start, a level time, every so often, the robot entering a zone, an objective "
     "being done, an enemy destroyed, an item collected, or another event firing."},
    {"eventRefCycle", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleEventRef(); }, nullptr,
     "Which zone, objective, enemy, item or event this one waits for (a dashed line joins them). Click for the "
     "next. For enemies and items the first choice is 'none left'."},
    {"actType:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().cycleActionType(std::atoi(arg.c_str())); }, nullptr,
     "What the event does, in order. Click to switch an enemy or item between appearing (it is then not there at "
     "the start) and going away. New actions: drag the event's violet knob onto an enemy, item or spawner."},
    {"actUp:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().moveActionUp(std::atoi(arg.c_str())); },
     nullptr, "Move this action one place up the list."},
    {"actDel:", true, [](Editor& e, const std::string& arg) { e.terrainEditor().removeAction(std::atoi(arg.c_str())); },
     nullptr, "Remove this action from the event."},
    {"addDialog", false, [](Editor& e, const std::string&) { e.terrainEditor().addCueAction(); }, nullptr,
     "Add a line of dialog: a text box shown to whoever watches the attempt when the event fires. It never changes "
     "what happens in the level, and training ignores it."},
    {"addCameraMove", false, [](Editor& e, const std::string&) { e.terrainEditor().addCameraAction(); }, nullptr,
     "Add a camera move: when the event fires, the view glides to a point, stays for a while and glides back to the "
     "robot. The level keeps running, and the player can cut it short with Enter. The point starts at the middle "
     "of the view: drag its violet diamond."},
    {"addActorMove", false, [](Editor& e, const std::string&) { e.terrainEditor().addMoveAction(false); }, nullptr,
     "Add a move of a story actor: it walks to a point in the given time. Story actors are only shown, so this "
     "never changes what happens in the level. Drag the violet diamond to where it should go."},
    {"addEnemyMove", false, [](Editor& e, const std::string&) { e.terrainEditor().addMoveAction(true); }, nullptr,
     "Add a move of an enemy: it travels to a point in the given time (a drone goes on patrolling around it). "
     "Unlike camera and actor moves this changes the level: it happens in training too, and a verified level has to "
     "be won again."},
    {"actTarget:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().cycleActionTarget(std::atoi(arg.c_str())); }, nullptr,
     "Move: the next story actor (or enemy) this action is about. Dialog: who says the line; a small speech bubble "
     "marks the actor, and its name goes in front of the text. None = a plain text box."},
    {"npcTint", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleNpcTint(); }, nullptr,
     "The colour this story actor is drawn in, to tell actors apart."},
    {"addObjective", false, [](Editor& e, const std::string&) { e.terrainEditor().addObjective(); }, nullptr,
     "Add an objective: collect the items, destroy the enemies, reach a zone, survive for a time, or stay in a zone. A robot wins once "
     "every required objective is done. Objectives also drive the 'Objective Progress' fitness term and the goal "
     "compass."},
    {"objType:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().cycleObjectiveType(std::atoi(arg.c_str())); }, nullptr,
     "What this objective asks for. Click to change: reach a zone, collect items, survive, stay in a zone."},
    {"objZone:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().cycleObjectiveZone(std::atoi(arg.c_str())); }, nullptr,
     "The zone this objective is about. Click for the next goal or checkpoint zone."},
    {"objOptional:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().toggleObjectiveOptional(std::atoi(arg.c_str())); },
     [](const Editor& e, const std::string& arg) {
         const auto& obs = e.terrain().level.objectives;
         const int i = std::atoi(arg.c_str());
         return i >= 0 && i < (int)obs.size() && obs[i].optional;
     },
     "Required objectives must all be done to win. A bonus objective is tracked and shown but not needed."},
    {"objDel:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().removeObjective(std::atoi(arg.c_str())); }, nullptr,
     "Remove this objective."},
    {"objUp:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().moveObjectiveUp(std::atoi(arg.c_str())); }, nullptr,
     "Move this objective one place up the list. The order is what the HUD shows, where the goal compass points "
     "first, and, with Order: as listed, the order they have to be done in."},
    {"levelSequential", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleSequential(); },
     [](const Editor& e, const std::string&) { return e.terrain().level.sequential; },
     "In order: objectives count only once every required one above them is done. Any order: they can be completed "
     "as they come."},
    {"act:biome:", true,
     [](Editor& e, const std::string& arg) { e.terrainEditor().setTileset(arg == "none" ? std::string() : arg); },
     [](const Editor& e, const std::string& arg) { return e.terrain().tileset == (arg == "none" ? std::string() : arg); },
     "The look of this terrain: its ground textures, sky and backdrop. It changes nothing about how the terrain "
     "plays, and a verified level stays verified. None draws flat colours."},
    {"levelAttemptOnly", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleAttemptOnly(); },
     [](const Editor& e, const std::string&) { return e.terrain().level.attemptOnly; },
     "Level (attempt only): the file is an exam. The workshop's Load Terrain refuses it, so it can not be used as a "
     "training course; it is attempted from Play Levels. Level or course: it can be both."},
    {"saveUserLevel", false, [](Editor& e, const std::string&) { e.shell().saveUserLevel(e.terrain()); }, nullptr,
     "Save this terrain into the profile's levels folder, named after it. It then shows under 'My levels' in Play "
     "Levels. Needs at least one required objective."},
    {"levelControl", false, [](Editor& e, const std::string&) { e.terrainEditor().cycleControl(); }, nullptr,
     "Who drives the robot when this level is attempted. Autonomous: its trained networks only. Assisted: the "
     "networks drive and the player may spend the assists set below (waypoints, recover, extra time) without taking "
     "control. Piloted: the player also switches trained skills with the test keys. Any help costs the 'unaided' "
     "star."},
};

}  // namespace

const ActionSpec* findAction(const std::string& id, std::string* arg) {
    for (const ActionSpec& a : kActions)
        if (!a.prefix && id == a.id) {
            if (arg) arg->clear();
            return &a;
        }
    for (const ActionSpec& a : kActions) {
        const std::string prefix = a.id;
        if (a.prefix && id.compare(0, prefix.size(), prefix) == 0) {
            if (arg) *arg = id.substr(prefix.size());
            return &a;
        }
    }
    return nullptr;
}

bool actionAllowedWhileRunning(const std::string& id) {
    return id.rfind("act:ses:", 0) == 0 || id == "act:skills" || id == "act:saveToTarget" ||
           id.rfind("act:test", 0) == 0;  // the test panel edits keys while driving
}

bool runAction(Editor& editor, const std::string& id) {
    const bool running = editor.isSimRunning();
    if (running && !actionAllowedWhileRunning(id)) return false;
    const bool isAct = id.rfind("act:", 0) == 0;
    if (isAct) {
        // Areas with their own dispatch come first.
        const std::string a = id.substr(4);
        if (a == "saveToTarget") {
            editor.slots().saveChampionToTarget();
            return true;
        }
        if (editor.slots().sessionAction(a)) return true;
        if (editor.testDrive().action(a)) return true;
        if (running) return true;
        if (editor.slots().controllerAction(a)) return true;
    }
    std::string arg;
    if (const ActionSpec* spec = findAction(id, &arg)) {
        spec->run(editor, arg);
        return true;
    }
    return isAct;  // an "act:" button always takes the click
}

bool actionIsOn(const Editor& editor, const std::string& id) {
    if (id.rfind("act:", 0) == 0) {
        const std::string a = id.substr(4);
        bool on = false;
        if (editor.testDrive().actionOn(a, on) || editor.slots().controllerActionOn(a, on)) return on;
    }
    std::string arg;
    const ActionSpec* spec = findAction(id, &arg);
    return spec && spec->isOn && spec->isOn(editor, arg);
}

const char* actionHelp(const std::string& id) {
    if (id.rfind("pick:", 0) == 0) {  // a pick list's button: the list's own tooltip
        int index = -1;
        const ChooserSpec* c = findChooser(id.substr(5), index);
        return c ? c->help : nullptr;
    }
    const ActionSpec* spec = findAction(id);
    return spec ? spec->help : nullptr;
}

std::string chooserValue(const Editor& editor, const std::string& id) {
    int index = -1;
    const ChooserSpec* c = findChooser(id, index);
    return c ? c->get(editor, index) : std::string();
}

bool chooserOpen(const Editor& editor, const std::string& id) {
    return editor.terrainEditor().chooser() == id;
}

}  // namespace mech
