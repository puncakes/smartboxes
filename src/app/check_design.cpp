// --check-design: a design's network channels and controllers (stderr) and its re-saved JSON (stdout).
#include "app/modes.h"
#include "evolution/fitness_config.h"
#include "robot/controller_layout.h"
#include "robot/input_layout.h"
#include "robot/robot_brain.h"
#include "robot/robot_design.h"
#include "robot/part_catalog.h"
#include "render/sprite.h"
#include "render/character_sprite.h"
#include "render/tileset.h"
#include "util/key_names.h"
#include "terrain/level_check.h"
#include "game/story_save.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>

namespace mech {

namespace {

// Every controller's layouts and the state of its network files.
void printControllers(const RobotDesign& d) {
    auto fileState = [](const std::string& path, const ControllerLayout& L) -> std::string {
        if (path.empty()) return "(no file)";
        if (!networkFileExists(path)) return path + "  (not trained yet)";
        std::string err;
        if (!loadControllerNetwork(path, L, &err)) return path + "  INVALID: " + err;
        return path + "  ok";
    };
    auto printLayout = [](const char* what, const ControllerLayout& L) {
        char hex[16];
        std::snprintf(hex, sizeof hex, "%08x", (unsigned)L.hash());
        std::cerr << "  " << what << ": " << L.inputCount() << " inputs, " << L.outputCount() << " outputs (network "
                  << L.networkInputs() << "/" << L.networkOutputs() << "), layout " << hex << "\n";
        for (auto& n : L.inNames) std::cerr << "    in  " << n << "\n";
        for (auto& n : L.outNames) std::cerr << "    out " << n << "\n";
    };
    for (int id : d.subsystemIds()) {
        const DesignSubsystem& s = *d.findSubsystem(id);
        const bool sw = s.mode == DesignSubsystem::Mode::Switched;
        std::cerr << "controller " << s.name << " (id " << id << ", " << (sw ? "switched" : "single") << ", scope "
                  << (s.scope == DesignSubsystem::Scope::All ? "all" : "own") << ")\n";
        const ControllerLayout drv = buildControllerLayout(d, id, ControllerRole::Driver);
        printLayout(sw ? "skills" : "network", drv);
        if (!sw) {
            std::cerr << "  file " << fileState(s.network, drv) << "\n";
            continue;
        }
        const ControllerLayout mst = buildControllerLayout(d, id, ControllerRole::Master);
        printLayout("master", mst);
        std::cerr << "  master file " << fileState(s.master, mst) << "\n";
        for (auto& sk : s.skills) std::cerr << "  skill '" << sk.name << "' " << fileState(sk.network, drv) << "\n";
    }
    for (const TestKey& k : d.testKeys) {
        const DesignSubsystem* s = d.findSubsystem(k.subsystem);
        std::cerr << "test key " << keyName(k.key) << " -> " << (s ? s->name : "?") << " "
                  << (k.isAuto()        ? std::string("auto")
                      : k.skill.empty() ? "file " + k.network
                                        : "skill '" + k.skill + "'")
                  << (k.hold ? " (hold)" : " (latch)");
        if (!k.skill.empty() && s &&
            std::none_of(s->skills.begin(), s->skills.end(), [&](const DesignSkill& sk) { return sk.name == k.skill; }))
            std::cerr << "  UNKNOWN SKILL";
        if (k.skill.empty() && !k.network.empty() && s) {
            const ControllerLayout drv = buildControllerLayout(d, k.subsystem, ControllerRole::Driver);
            std::cerr << "  " << fileState(k.network, drv);
        }
        std::cerr << "\n";
    }
    for (const TestDefault& td : d.testDefaults) {
        const DesignSubsystem* s = d.findSubsystem(td.subsystem);
        std::cerr << "test default " << (s ? s->name : "?") << " -> ";
        if (td.kind == TestDefault::Kind::None)
            std::cerr << "none (idle)";
        else if (td.kind == TestDefault::Kind::Skill) {
            std::cerr << "skill '" << td.skill << "'";
            if (s && std::none_of(s->skills.begin(), s->skills.end(),
                                  [&](const DesignSkill& sk) { return sk.name == td.skill; }))
                std::cerr << "  UNKNOWN SKILL";
        } else if (s) {
            std::cerr << "file " << td.network << "  "
                      << fileState(td.network, buildControllerLayout(d, td.subsystem, ControllerRole::Driver));
        }
        std::cerr << "\n";
    }
    std::cerr << "train targets:";
    for (auto& t : allTrainTargets(d)) std::cerr << " " << trainTargetLabel(d, t);
    std::cerr << "\n";
}

// Fitness terms that name a part the design does not have (they are measured on the chest).
void checkFitnessParts(const RobotDesign& d, const std::string& json, const std::string& where) {
    FitnessConfig f;
    if (json.empty() || !f.fromJson(json)) return;
    for (const FitnessTerm& t : f.terms)
        if (t.part >= 0 && fitnessTermInfo(t.type).perPart() && !d.findPart(t.part))
            std::cerr << "remark: " << where << " fitness: " << fitnessTermInfo(t.type).name << " measures part #"
                      << t.part << ", which the design does not have (measured on the chest)\n";
}

}  // namespace

int checkDesign(const std::string& path) {
    RobotDesign d;
    DesignLinks links;
    if (!d.loadFromFile(path, &links)) return 1;
    if (!links.fitnessJson.empty()) std::cerr << "fitness (embedded) " << links.fitnessJson;
    if (!links.terrain.empty()) std::cerr << "link terrain " << links.terrain << "\n";
    if (!links.terrainGen.empty()) std::cerr << "link terrain-gen " << links.terrainGen << "\n";
    if (!links.network.empty()) std::cerr << "link network " << links.network << "\n";
    const auto in = buildInputLayout(d);
    const auto out = buildOutputLayout(d);
    std::cerr << "inputs " << in.size() << " (network " << std::max(4, d.inputCountNeeded()) << ")\n";
    for (auto& c : in) std::cerr << "  in  " << c.name << "\n";
    std::cerr << "outputs " << out.size() << " (network " << std::max(1, d.outputCountNeeded()) << ")\n";
    for (auto& c : out) std::cerr << "  out " << c.name << "\n";
    if (!d.classicController()) printControllers(d);
    checkFitnessParts(d, links.fitnessJson, "design");
    for (int id : d.subsystemIds())
        for (const DesignSkill& sk : d.findSubsystem(id)->skills)
            checkFitnessParts(d, sk.fitnessJson, "skill '" + sk.name + "'");
    std::cerr << "cost " << (int)designCost(d) << "\n";
    std::cout << d.toJsonString();
    return 0;
}

int playTalk(const std::string& levelFile, int talkId, const std::string& choices, const std::string& storyEffects) {
    TerrainDesign t;
    std::string err;
    if (!t.loadFromFile(levelFile, &err)) {
        std::cerr << "Could not read " << levelFile << ": " << err << "\n";
        return 2;
    }
    const LevelTalk* talk = talkId > 0 ? t.level.findTalk(talkId) : t.level.talks.empty() ? nullptr : &t.level.talks[0];
    if (!talk) {
        std::cerr << "No such conversation in " << levelFile << "\n";
        return 2;
    }
    StorySave story;  // a scratch story: nothing is written
    story.applyAll(storyEffects);
    std::vector<std::string> picks = splitStoryList(choices);
    StoryRequest request;
    TalkRunner run;
    run.start(*talk, [&](const std::string& cond) { return storyHolds(cond, story); },
              [&](const std::string& effect) { story.apply(effect, &request); });
    int lines = 0;
    size_t pick = 0;
    while (run.active() && lines < 200) {
        const TalkNode& n = *run.line();
        const LevelNpc* who = n.speaker > 0 ? t.level.findNpc(n.speaker) : nullptr;
        const std::string name = n.speaker == kTalkPlayer ? "You" : who && !who->name.empty() ? who->name : "-";
        if (!n.text.empty()) std::cout << name << ": " << n.text << "\n";
        ++lines;
        if (run.choices().empty()) {
            run.advance();
            continue;
        }
        for (size_t k = 0; k < run.choices().size(); ++k)
            std::cout << "  " << k + 1 << ") " << n.choices[run.choices()[k]].text << "\n";
        const int k = std::clamp(pick < picks.size() ? std::atoi(picks[pick].c_str()) : 1, 1, (int)run.choices().size());
        ++pick;
        std::cout << "  > " << k << "\n";
        run.choose(k - 1);
    }
    std::cout << "Talk: ended lines=" << lines << "\n";
    if (request.kind != StoryRequest::Kind::None)
        std::cout << "Request: "
                  << (request.kind == StoryRequest::Kind::Shop    ? "shop"
                      : request.kind == StoryRequest::Kind::Level ? "level"
                      : request.kind == StoryRequest::Kind::Goto  ? "goto"
                                                                  : "workshop")
                  << (request.arg.empty() ? "" : " " + request.arg) << (request.door.empty() ? "" : "#" + request.door) << "\n";
    std::cout << "Story: " << story.summary() << "\n";
    return 0;
}

// --check-art: the pictures the Level Designer can place.
int checkArt() {
    bool bad = false;
    const std::vector<std::string> names = sceneryNames();
    for (const std::string& name : names) {
        double w = 0.0, h = 0.0;
        const bool ok = scenerySize(name, w, h);
        char line[160];
        std::snprintf(line, sizeof line, "scenery | %s | %dx%d px | %.2f x %.2f m", name.c_str(),
                      (int)std::lround(w * kSceneryPxPerMetre), (int)std::lround(h * kSceneryPxPerMetre), w, h);
        std::cout << line << "\n";
        if (!ok) {
            std::cout << "problem: " << name << ": not a readable PNG\n";
            bad = true;
        }
        if (name.find('_') == std::string::npos)
            std::cout << "remark: " << name << ": no category (name it <category>_<what>), listed under Other\n";
    }
    if (names.empty()) std::cout << "remark: no scenery pictures (no gfx/scenery/*.png next to the binary)\n";
    // Character sheets: the picture, its descriptor and the animations the game asks for.
    const std::vector<std::string> sheets = characterNames();
    for (const std::string& name : sheets) {
        CharacterSheet s;
        std::string err;
        if (!readCharacterSheet(name, s, &err)) {
            std::cout << "character | " << name << "\nproblem: " << name << ": " << err << "\n";
            bad = true;
            continue;
        }
        char tall[32];
        std::snprintf(tall, sizeof tall, "%.2f", s.frameH / s.pxPerMetre);
        std::cout << "character | " << name << " | " << s.label << " | " << s.w << "x" << s.h << " px | frame " << s.frameW
                  << "x" << s.frameH << " (" << tall << " m) |";
        for (const CharacterAnim& a : s.anims) std::cout << " " << a.name << ":" << a.count;
        std::cout << "\n";
        for (const char* need : {"idle", "walk", "run", "jump", "fall", "talk"}) {
            bool has = false;
            for (const CharacterAnim& a : s.anims) has = has || a.name == need;
            if (!has) std::cout << "remark: " << name << ": no '" << need << "' animation (idle is shown instead)\n";
        }
    }
    if (!characterExists("player"))
        std::cout << "remark: no gfx/characters/player (the player's character is drawn as a plain figure)\n";
    return bad ? 1 : 0;
}

}  // namespace mech

namespace mech {

int checkLevelFile(const std::string& path) {
    TerrainDesign t;
    std::string err;
    if (!t.loadFromFile(path, &err)) {
        std::cerr << "Could not read " << path << ": " << err << "\n";
        return 2;
    }
    bool blocked = false;
    std::cout << "Level: " << t.name << "\n";
    for (const LevelSpawner& s : t.level.spawners)
        std::cout << "spawner: " << s.id << " | "
                  << (s.make == LevelSpawner::Make::Enemy ? levelEnemyKindName(s.proto.kind) : "item") << " | area "
                  << s.w << "x" << s.h << " at " << s.pos.x << "," << s.pos.y << " | start " << s.atStart << " | every "
                  << s.every << " s | alive " << s.alive << " | max " << s.max << (s.onGround ? " | on ground" : "")
                  << "\n";
    for (const LevelNpc& c : t.level.npcs)
        std::cout << "actor: " << c.id << " | " << (c.name.empty() ? "-" : c.name) << " | at " << c.pos.x << "," << c.pos.y
                  << "\n";
    for (const LevelEvent& e : t.level.events) {
        std::cout << "event: " << e.id << " | " << t.level.describe(e) << " |";
        for (size_t k = 0; k < e.actions.size(); ++k)
            std::cout << (k ? "; " : " ") << t.level.describe(e.actions[k]);
        std::cout << "\n";
    }
    for (const LevelProblem& p : checkLevel(t)) {
        std::cout << (p.blocks ? "problem: " : "remark: ") << p.text << "\n";
        blocked = blocked || p.blocks;
    }
    // Scenery is a look: what is wrong with it never stops a level being won.
    if (!t.scenery.layers.empty() || !t.scenery.decor.empty()) {
        std::cout << "scenery: " << t.scenery.decor.size() << " pictures on " << t.scenery.layers.size() << " layers\n";
        std::vector<std::string> missing;
        for (const SceneDecor& d : t.scenery.decor) {
            if (!t.scenery.findLayer(d.layer)) std::cout << "remark: scenery " << d.id << " is on a layer that is not there\n";
            if (sceneryFile(d.art).empty() && std::find(missing.begin(), missing.end(), d.art) == missing.end())
                missing.push_back(d.art);
        }
        for (const std::string& art : missing) std::cout << "remark: no picture gfx/scenery/" << art << ".png\n";
    }
    if (t.level.location) {  // walked by the player's character: nothing to win, nothing to prove
        std::cout << "location: yes\n";
        return blocked ? 1 : 0;
    }
    if (t.level.requiredCount() == 0 && t.level.empty()) {
        std::cout << "problem: not a level (no objectives)\n";
        blocked = true;
    }
    const LevelProof& proof = t.level.proof;
    if (levelVerified(t))
        std::cout << "verified: yes time=" << proof.time << " help=" << proof.help << "\n";
    else
        std::cout << "verified: " << (proof.set() ? "stale" : "no") << "\n";
    return blocked ? 1 : 0;
}

}  // namespace mech

namespace mech {

int checkCatalog() {
    const std::vector<CatalogEntry>& catalog = partCatalog();
    bool bad = catalog.empty();
    if (catalog.empty()) std::cout << "problem: no catalog (no parts/*.json next to the binary)\n";
    for (const CatalogEntry& e : catalog) {
        const RobotDesign& f = e.fragment;
        std::cout << e.id << " | " << e.category << " | " << e.label << " | " << (e.root() ? "root" : "mounted")
                  << (e.orientAway ? " away" : "") << " | cost " << (int)e.cost << " | parts "
                  << f.parts.size() - (e.root() ? 0 : 1) << " joints " << f.joints.size() << " thrusters "
                  << f.thrusters.size() << " sensors " << f.sensors.size() + f.raySensors.size() + f.scanners.size()
                  << " outputs " << f.outputCountNeeded() << "\n";
        if (!e.problem.empty()) {
            std::cout << "problem: " << e.id << ": " << e.problem << "\n";
            bad = true;
        }
        if (e.about.empty()) std::cout << "remark: " << e.id << ": no catAbout line\n";
        for (const DesignPart& p : f.parts) {
            if (p.id == e.hostId) continue;
            if (p.art.empty())
                std::cout << "remark: " << e.id << ": part " << p.name << " has no art\n";
            else if (spriteFile(p.art).empty()) {
                std::cout << "problem: " << e.id << ": art '" << p.art << "' has no gfx/parts/" << p.art << ".png\n";
                bad = true;
            }
        }
        for (const DesignJoint& j : f.joints)
            if (!f.findPart(j.bodyA) || !f.findPart(j.bodyB)) {
                std::cout << "problem: " << e.id << ": joint " << j.id << " names a part that is not there\n";
                bad = true;
            }
    }
    return bad ? 1 : 0;
}

int checkBiomes() {
    bool bad = false;
    int listed = 0;
    for (const std::string& name : tilesetNames()) {
        if (name.empty()) continue;
        std::vector<std::string> problems;
        std::cout << describeTileset(name, problems) << "\n";
        for (const std::string& p : problems) std::cout << "problem: " << name << ": " << p << "\n";
        bad = bad || !problems.empty();
        ++listed;
    }
    if (listed == 0) {
        std::cout << "problem: no tilesets (no gfx/*_tileset.png next to the binary)\n";
        bad = true;
    }
    return bad ? 1 : 0;
}

}  // namespace mech
