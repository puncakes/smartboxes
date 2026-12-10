// Training sessions in the editor: starting background runs for controller
// slots, viewing them in the main window, and the commands of the Skills &
// Sessions window (ui_skill_trainer.cpp). Threading lives in training_session.*.
#include "editor/editor.h"
#include "robot/robot_brain.h"
#include "terrain/terrain_generator.h"
#include "evolution/evolution_config.h"
#include <algorithm>
#include <filesystem>
#include <functional>
#include <iostream>
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"

namespace mech {

namespace {

// The design field holding a slot's network path (null if the slot is gone).
std::string* slotPathRef(RobotDesign& d, const TrainTarget& t) {
    DesignSubsystem* s = d.findSubsystem(t.subsystem);
    if (!s) return nullptr;
    if (t.role == TrainTarget::Role::Single) return &s->network;
    if (t.role == TrainTarget::Role::Master) return &s->master;
    return (t.skill >= 0 && t.skill < (int)s->skills.size()) ? &s->skills[t.skill].network : nullptr;
}

DesignSkill* skillOf(RobotDesign& d, const TrainTarget& t) {
    if (t.role != TrainTarget::Role::Skill) return nullptr;
    DesignSubsystem* s = d.findSubsystem(t.subsystem);
    return (s && t.skill >= 0 && t.skill < (int)s->skills.size()) ? &s->skills[t.skill] : nullptr;
}
const DesignSkill* skillOf(const RobotDesign& d, const TrainTarget& t) {
    return skillOf(const_cast<RobotDesign&>(d), t);
}

// A slot's own course / training settings: a skill's, or its subsystem's for
// the single / master network (null if the slot is gone).
SlotSetup* slotSetupRef(RobotDesign& d, const TrainTarget& t) {
    if (t.role == TrainTarget::Role::Skill) {
        DesignSkill* sk = skillOf(d, t);
        return sk ? &sk->setup : nullptr;
    }
    DesignSubsystem* s = d.findSubsystem(t.subsystem);
    return s ? &s->ctrlSetup : nullptr;
}
const SlotSetup* slotSetupRef(const RobotDesign& d, const TrainTarget& t) {
    return slotSetupRef(const_cast<RobotDesign&>(d), t);
}

// The same course run the other way: a generated terrain is generated again
// mirrored (dir=left toggled), any other one is mirrored about its spawn.
void flipTerrainInPlace(TerrainDesign& t) {
    if (t.generator.enabled) {
        t.generator.mirror = !t.generator.mirror;
        const std::string keepName = t.name;
        t.regenerate();
        t.name = keepName;
    } else {
        t.mirrorX(t.spawnX);
    }
}

std::string courseDirection(const TerrainDesign& t) {
    if (!t.hasFinish()) return "open ground";
    return t.finishX < t.spawnX ? "runs left" : "runs right";
}

// Direction a fitness function rewards: +1 right, -1 left, 0 neither / both.
int fitnessDirection(const FitnessConfig& f) {
    bool right = false, left = false;
    for (auto& t : f.terms) {
        if (!t.enabled || t.weight <= 0) continue;
        if (t.type == FitnessTermType::MoveRight) right = true;
        if (t.type == FitnessTermType::MoveLeft) left = true;
    }
    return right == left ? 0 : (right ? 1 : -1);
}

std::string sessionLabel(const RobotDesign& d, const TrainTarget& t, bool watch) {
    return std::string(watch ? "watch " : "") + trainTargetLabel(d, t);
}

}  // namespace

// ---------------------------------------------------------------------------
// What a slot trains with
// ---------------------------------------------------------------------------

FitnessConfig Editor::slotFitness(const TrainTarget& slot) const {
    // The skill being edited in the Train tab: its latest edits.
    if (_skillFitnessActive && slot == _trainTarget) return _simParams.fitness;
    if (const DesignSkill* sk = skillOf(_design, slot); sk && !sk->fitnessJson.empty()) {
        FitnessConfig f;
        if (f.fromJson(sk->fitnessJson)) return f;
    }
    return designFitness();
}

TerrainDesign Editor::slotTerrain(const TrainTarget& slot, std::string* desc) const {
    const SlotSetup* st = slotSetupRef(_design, slot);
    const bool flip = st && st->terrainFlip;
    std::string d;
    // Cached: the Skills & Sessions window asks every frame.
    auto cached = [&](const std::string& key, auto&& make) -> const TerrainDesign* {
        auto it = _slotTerrainCache.find(key);
        if (it == _slotTerrainCache.end()) {
            TerrainDesign t;
            if (!make(t)) return nullptr;
            it = _slotTerrainCache.emplace(key, std::move(t)).first;
        }
        return &it->second;
    };
    const TerrainDesign* found = nullptr;
    if (st && !st->terrain.empty()) {
        const std::string name = std::filesystem::path(st->terrain).filename().string();
        found = cached(std::string(flip ? "fileflip:" : "file:") + st->terrain, [&](TerrainDesign& t) {
            std::string err;
            if (!t.loadFromFile(st->terrain, &err)) return false;
            if (flip) flipTerrainInPlace(t);
            return true;
        });
        d = found ? name : "missing " + name + ", using the design's";
    } else if (st && !st->terrainGen.empty()) {
        GeneratorParams gp;
        if (parseGeneratorSpec(st->terrainGen, gp)) {
            gp.mirror = gp.mirror != flip;
            found = cached("gen:" + formatGeneratorSpec(gp), [&](TerrainDesign& t) {
                t = generateTerrain(gp);
                return true;
            });
            d = st->terrainGen;
        } else {
            d = "bad generator spec, using the design's";
        }
    }
    if (!found) {
        if (d.empty()) d = "design terrain (" + _terrain.name + ")";
        if (!flip) {
            if (desc) *desc = d;
            return _terrain;
        }
        // The design's terrain, mirrored for this slot only.
        if (_terrain.generator.enabled) {
            GeneratorParams gp = _terrain.generator;
            gp.mirror = !gp.mirror;
            found = cached("design:" + formatGeneratorSpec(gp), [&](TerrainDesign& t) {
                t = _terrain;
                flipTerrainInPlace(t);
                return true;
            });
        } else {
            if (desc) *desc = d + ", flipped";
            TerrainDesign t = _terrain;  // hand-edited terrain: not cached (it may change any time)
            flipTerrainInPlace(t);
            return t;
        }
    }
    if (desc) *desc = flip ? d + ", flipped" : d;
    return *found;
}

EvolutionConfig Editor::slotConfig(const TrainTarget& slot) const {
    EvolutionConfig c = _simParams.toEvolutionConfig();
    c.gravity = Vec2(0, _simParams.gravityY);
    c.env.procedural = _terrainRandomize;
    const SlotSetup* st = slotSetupRef(_design, slot);
    if (st && !st->trainingJson.empty()) {
        c.population = _simParams.population;  // undo the ES even bump before overriding
        trainingParamsFromJson(st->trainingJson, c);
        if (c.strategy == EvoStrategyType::OpenAI_ES && c.es.mirroredSampling && c.population % 2 == 1) c.population++;
    }
    c.fitness = slotFitness(slot);
    // "New seed each generation" needs a generated course: the slot's own, else the design's.
    const bool wantRandom = c.env.procedural;
    c.env.procedural = false;
    if (wantRandom) {
        GeneratorParams gp;
        bool gen = false;
        if (st && !st->terrain.empty())
            gen = false;
        else if (st && !st->terrainGen.empty())
            gen = parseGeneratorSpec(st->terrainGen, gp);
        else if (_terrain.generator.enabled) {
            gp = _terrain.generator;
            gen = true;
        }
        if (gen) {
            if (st && st->terrainFlip) gp.mirror = !gp.mirror;
            c.env.procedural = true;
            c.env.gen = gp;
            c.env.seed = gp.seed;
        }
    }
    return c;
}

bool Editor::slotCanRandomize(const TrainTarget& slot) const {
    const SlotSetup* st = slotSetupRef(_design, slot);
    if (st && !st->terrain.empty()) return false;
    if (st && !st->terrainGen.empty()) return true;
    return _terrain.generator.enabled;
}

std::string Editor::slotSetupSummary(const EvolutionConfig& c, const TerrainDesign& t) {
    std::string s = std::string(strategyName(c.strategy)) + "  pop " + std::to_string(c.population) + "  " +
                    (c.generations > 0 ? std::to_string(c.generations) + " gens" : std::string("no gen limit")) + "  " +
                    formatFixed(c.duration, 1) + " s  step " + formatFixed(c.timeStep, 3) + "  g " +
                    formatFixed(c.gravity.y, 2);
    s += "   course: " + (t.name.empty() ? std::string("terrain") : t.name) + ", " + courseDirection(t);
    if (c.env.procedural) s += ", new seed each gen";
    return s;
}

int Editor::slotDirectionMismatch(const TrainTarget& slot) const {
    const int want = fitnessDirection(slotFitness(slot));
    if (want == 0) return 0;
    const TerrainDesign t = slotTerrain(slot);
    if (!t.hasFinish()) return 0;  // open ground: either way works
    const int course = t.finishX < t.spawnX ? -1 : 1;
    return want != course ? want : 0;
}

const NetworkFileInfo* Editor::slotFileInfo(const std::string& path) const {
    if (path.empty() || !networkFileExists(path)) return nullptr;
    std::error_code ec;
    const auto mtime = std::filesystem::last_write_time(path, ec);
    auto it = _fileInfoCache.find(path);
    if (it == _fileInfoCache.end() || it->second.first != mtime) {
        NetworkFileInfo info;
        if (!mech::loadNetwork(path, &info)) return nullptr;
        it = _fileInfoCache.insert_or_assign(path, std::make_pair(mtime, info)).first;
    }
    return &it->second.second;
}

// ---------------------------------------------------------------------------
// Starting and viewing sessions
// ---------------------------------------------------------------------------

TrainingSession* Editor::startSession(const TrainTarget& slot, bool watch) {
    std::string err;
    if (!validTrainTarget(_design, slot, &err)) {
        showToast(err);
        return nullptr;
    }
    _uiManager.applyEditBuffer();
    storeSkillFitness();
    const ControllerLayout layout = trainTargetLayout(_design, slot);
    std::string path = slotFile(slot);

    TrainingSession::Setup s;
    if (watch) {
        if (path.empty() || !networkFileExists(path)) {
            showToast("Nothing to watch: " + trainTargetLabel(_design, slot) + " is not trained");
            return nullptr;
        }
        s.playback = loadControllerNetwork(path, layout, &err);
        if (!s.playback) {
            showToast(err);
            return nullptr;
        }
    } else if (path.empty()) {
        // First training of this slot: give it a file next to the design.
        path = defaultSlotPath(_design, getFilename(), slot);
        if (std::string* ref = slotPathRef(_design, slot)) *ref = path;
    } else if (networkFileExists(path)) {
        // Continue from the saved network (seeds the population, like --load-network).
        if (auto net = loadControllerNetwork(path, layout, &err)) {
            NetworkFileInfo info;
            if (mech::loadNetwork(path, &info)) {
                s.seed = std::move(net);
                s.seedInfo = info;
            }
        } else {
            showToast("Starting fresh: " + err);
        }
    }

    s.design = _design;
    s.target = slot;
    s.slotPath = path;
    s.config = slotConfig(slot);
    s.terrain = slotTerrain(slot);
    s.summary = slotSetupSummary(s.config, s.terrain);
    const int pop = s.config.population;

    TrainingSession* ts =
        _sessions.start(sessionLabel(_design, slot, watch), std::move(s),
                        watch ? TrainingSession::Speed::Realtime : TrainingSession::Speed::Fast, &err);
    if (!ts) {
        showToast("Cannot start: " + err);
        return nullptr;
    }
    const int perWorld = (pop + ts->worldCap() - 1) / std::max(1, ts->worldCap());
    if (!watch && _design.selfCollision && perWorld > kMaxCollisionSlots)
        showToast("Few physics worlds left: " + std::to_string(perWorld - kMaxCollisionSlots) +
                  " robots per world train without self-collision. Close a session or lower the population.");
    else if (!watch && _sessions.duplicateTarget(*ts))
        showToast(trainTargetLabel(_design, slot) + " is already training in another session: they share its file");
    else
        showToast(std::string(watch ? "Watching " : "Training ") + trainTargetLabel(_design, slot) +
                  " in the background");
    return ts;
}

void Editor::sendRunToBackground() {
    if (!_simRunner.isRunning()) return;
    if (TrainingSession* f = _sessions.focused()) {  // already a session: just leave the main view
        (void)f;
        backToDesign();
        return;
    }
    const TrainTarget t = _simRunner.trainTarget();
    std::string path;
    if (validTrainTarget(_design, t) && _simRunner.design().name == _design.name) path = slotFile(t);
    const std::string summary = slotSetupSummary(_simRunner.config(), _simRunner.terrain());
    if (TrainingSession* ts = _sessions.adopt(trainTargetLabel(_simRunner.design(), t), _simRunner, path))
        ts->setSummary(summary);
    _replay.clear();
    showToast("Run continues in the background (Skills & Sessions, K)");
}

void Editor::viewSession(int id) {
    TrainingSession* s = _sessions.find(id);
    if (!s) return;
    _uiManager.applyEditBuffer();
    // The main window's own run is kept: it becomes a session too.
    if (_simRunner.isRunning() && !_sessions.focused()) sendRunToBackground();
    if (s->inForeground()) return;
    _sessions.focus(s, _simRunner);
    _replay.clear();
    _trail.clear();
    select(SelType::None, -1);
}

void Editor::backToDesign() {
    if (!_sessions.focused()) return;
    _sessions.focus(nullptr, _simRunner);
    _replay.clear();
    _trail.clear();
}

// ---------------------------------------------------------------------------
// Commands of the Skills & Sessions window (ui_skill_trainer.cpp)
// ---------------------------------------------------------------------------

// Train-tab buttons that stay usable while a run is shown.
bool Editor::sessionAction(const std::string& a) {
    if (a == "terrainMirror") {
        mirrorTerrain();
        return true;
    }
    if (a == "skills") {
        openSkillTrainer();
        return true;
    }
    if (a == "ses:design") {
        backToDesign();
        return true;
    }
    if (a == "ses:background") {
        sendRunToBackground();
        return true;
    }
    return false;
}

void Editor::openSkillTrainer(const std::string& select) {
    _uiManager.applyEditBuffer();
    _uiManager.showSkillTrainer(select);
}

DesignSubsystem* Editor::skillsSub() {
    DesignSubsystem* sub = _design.findSubsystem(_skillsSub);
    if (!sub) {
        _skillsSub = 0;
        sub = &_design.mainSub;
    }
    return sub;
}

void Editor::setSkillsController(int id) {
    if (_design.findSubsystem(id)) _skillsSub = id;
}

std::vector<TrainTarget> Editor::controllerSlots(int subId) const {
    std::vector<TrainTarget> out;
    const DesignSubsystem* sub = _design.findSubsystem(subId);
    if (!sub) return out;
    if (sub->mode == DesignSubsystem::Mode::Single) {
        out.push_back(TrainTarget{sub->id, TrainTarget::Role::Single, -1});
        return out;
    }
    out.push_back(TrainTarget{sub->id, TrainTarget::Role::Master, -1});
    for (int k = 0; k < (int)sub->skills.size(); ++k) out.push_back(TrainTarget{sub->id, TrainTarget::Role::Skill, k});
    return out;
}

TrainTarget Editor::addSkill() {
    if (_simRunner.isRunning()) return {};
    deactivateSkillFitness(true);
    DesignSubsystem* sub = skillsSub();
    if (sub->mode == DesignSubsystem::Mode::Single) {
        // A library starts from the single network (it becomes skill 1).
        sub->mode = DesignSubsystem::Mode::Switched;
        sub->skills.push_back(DesignSkill{"skill1", sub->network, "", sub->ctrlSetup});
        sub->ctrlSetup = SlotSetup{};
    } else {
        std::string name;
        for (int n = (int)sub->skills.size() + 1;; ++n) {
            name = "skill" + std::to_string(n);
            bool used = false;
            for (auto& sk : sub->skills) used |= sk.name == name;
            if (!used) break;
        }
        sub->skills.push_back(DesignSkill{name, "", "", SlotSetup{}});
    }
    setTrainTarget(_trainTarget);
    return TrainTarget{sub->id, TrainTarget::Role::Skill, (int)sub->skills.size() - 1};
}

void Editor::resetSlotNetwork(const TrainTarget& slot) {
    const std::string path = slotFile(slot);
    if (path.empty() || !networkFileExists(path)) {
        showToast("Nothing to reset: no trained network");
        return;
    }
    if (TrainingSession* s = sessionForSlot(slot)) {
        const auto st = s->snapshot().state;
        if (st == SessionSnapshot::State::Starting || st == SessionSnapshot::State::Running ||
            st == SessionSnapshot::State::Paused) {
            showToast("Stop its training session first (it would save over the reset)");
            return;
        }
    }
    // Moved aside, not deleted: the slot keeps its path, so the next training
    // starts from random networks and saves there again.
    const std::string bak = path + ".bak";
    std::error_code ec;
    std::filesystem::remove(bak, ec);
    std::filesystem::rename(path, bak, ec);
    if (ec) {
        showToast("Reset failed: " + ec.message());
        return;
    }
    _fileInfoCache.erase(path);
    showToast("Reset " + trainTargetLabel(_design, slot) + ": next training starts from scratch (old network kept as " +
              std::filesystem::path(bak).filename().string() + ")");
}

void Editor::removeSkill(const TrainTarget& slot) {
    if (_simRunner.isRunning() || slot.role != TrainTarget::Role::Skill) return;
    DesignSubsystem* sub = _design.findSubsystem(slot.subsystem);
    if (!sub || slot.skill < 0 || slot.skill >= (int)sub->skills.size()) return;
    deactivateSkillFitness(true);
    const std::string name = sub->skills[slot.skill].name;
    sub->skills.erase(sub->skills.begin() + slot.skill);
    _design.testSkillRemoved(sub->id, name);
    if (_trainTarget.subsystem == sub->id && _trainTarget.role == TrainTarget::Role::Skill) {
        if (_trainTarget.skill == slot.skill)
            _trainTarget = TrainTarget{sub->id, TrainTarget::Role::Master, -1};
        else if (_trainTarget.skill > slot.skill)
            --_trainTarget.skill;
    }
    setTrainTarget(_trainTarget);
    showToast("Removed skill " + name + " (its network file is kept)");
}

bool Editor::renameSkill(const TrainTarget& slot, const std::string& name) {
    DesignSkill* sk = skillOf(_design, slot);
    const std::string n = trimmed(name);
    if (!sk || n.empty()) return false;
    const DesignSubsystem* sub = _design.findSubsystem(slot.subsystem);
    for (int k = 0; k < (int)sub->skills.size(); ++k)
        if (k != slot.skill && sub->skills[k].name == n) {
            showToast("Another skill is already called " + n);
            return false;
        }
    _design.testSkillRenamed(slot.subsystem, sk->name, n);
    sk->name = n;
    return true;
}

void Editor::useEditorTerrainForSlot(const TrainTarget& slot) {
    SlotSetup* st = slotSetupRef(_design, slot);
    if (!st) return;
    if (_terrain.generator.enabled) {
        st->terrainGen = formatGeneratorSpec(_terrain.generator);
        st->terrain.clear();
    } else if (!_terrainFile.empty()) {
        st->terrain = _terrainFile;
        st->terrainGen.clear();
    } else {
        showToast("Save the terrain to a file first (Terrain > Save), or use a generated one");
        return;
    }
    st->terrainFlip = false;  // the course exactly as shown in the editor
    showToast(trainTargetLabel(_design, slot) + " now trains on " +
              (st->terrain.empty() ? st->terrainGen : std::filesystem::path(st->terrain).filename().string()));
}

void Editor::useDesignTerrainForSlot(const TrainTarget& slot) {
    if (SlotSetup* st = slotSetupRef(_design, slot)) {
        st->terrain.clear();
        st->terrainGen.clear();
    }
}

bool Editor::slotHasOwnTerrain(const TrainTarget& slot) const {
    const SlotSetup* st = slotSetupRef(_design, slot);
    return st && st->ownTerrain();
}

bool Editor::slotTerrainFlipped(const TrainTarget& slot) const {
    const SlotSetup* st = slotSetupRef(_design, slot);
    return st && st->terrainFlip;
}

bool Editor::slotHasOwnFitness(const TrainTarget& slot) const {
    const DesignSkill* sk = skillOf(_design, slot);
    return sk && (!sk->fitnessJson.empty() || (_skillFitnessActive && slot == _trainTarget));
}

// Mirrors this slot's course only: the design's terrain and every other
// network keep their direction.
void Editor::flipSlotTerrain(const TrainTarget& slot) {
    SlotSetup* st = slotSetupRef(_design, slot);
    if (!st) return;
    st->terrainFlip = !st->terrainFlip;
    showToast(trainTargetLabel(_design, slot) + "'s course now " + courseDirection(slotTerrain(slot)));
}

// ---------------------------------------------------------------------------
// A slot's own training parameters (stored as trainingParamsToJson + gravity)
// ---------------------------------------------------------------------------

bool Editor::slotHasOwnTraining(const TrainTarget& slot) const {
    const SlotSetup* st = slotSetupRef(_design, slot);
    return st && !st->trainingJson.empty();
}

void Editor::setSlotOwnTraining(const TrainTarget& slot, bool on) {
    SlotSetup* st = slotSetupRef(_design, slot);
    if (!st) return;
    if (!on) {
        st->trainingJson.clear();
        return;
    }
    if (!st->trainingJson.empty()) return;
    // Starts as a copy of the design's current settings.
    EvolutionConfig c = _simParams.toEvolutionConfig();
    c.population = _simParams.population;  // stored without the ES even bump
    c.gravity = Vec2(0, _simParams.gravityY);
    c.env.procedural = _terrainRandomize;
    st->trainingJson = trainingParamsToJson(c, true);
}

void Editor::editSlotTraining(const TrainTarget& slot, const std::function<void(EvolutionConfig&)>& edit) {
    SlotSetup* st = slotSetupRef(_design, slot);
    if (!st) return;
    if (st->trainingJson.empty()) setSlotOwnTraining(slot, true);
    EvolutionConfig c = _simParams.toEvolutionConfig();
    c.population = _simParams.population;
    c.gravity = Vec2(0, _simParams.gravityY);
    c.env.procedural = _terrainRandomize;
    trainingParamsFromJson(st->trainingJson, c);
    edit(c);
    st->trainingJson = trainingParamsToJson(c, true);
}

void Editor::setSlotTrainingField(const TrainTarget& slot, const std::string& field, double v) {
    editSlotTraining(slot, [&](EvolutionConfig& c) {
        // Same limits as the Train tab (applyEditForGlobal).
        if (field == "trainPop")
            c.population = std::clamp((int)v, 2, 1000);
        else if (field == "trainGens")
            c.generations = std::clamp((int)v, 0, 1000);
        else if (field == "trainDur")
            c.duration = std::clamp(v, 0.5, 30.0);
        else if (field == "trainStep")
            c.timeStep = std::clamp(v, 0.005, 0.1);
        else if (field == "trainGrav")
            c.gravity.y = std::clamp(v, -100.0, 100.0);
    });
}

void Editor::cycleSlotStrategy(const TrainTarget& slot) {
    editSlotTraining(slot, [](EvolutionConfig& c) {
        c.strategy = c.strategy == EvoStrategyType::NEAT ? EvoStrategyType::OpenAI_ES : EvoStrategyType::NEAT;
    });
}

void Editor::toggleSlotTerrainRandomize(const TrainTarget& slot) {
    editSlotTraining(slot, [](EvolutionConfig& c) { c.env.procedural = !c.env.procedural; });
}

int Editor::trainUntrained() {
    DesignSubsystem* sub = skillsSub();
    const int subId = sub->id;
    int n = 0;
    for (int k = 0; k < (int)sub->skills.size(); ++k) {
        if (networkFileExists(sub->skills[k].network)) continue;
        const TrainTarget t{subId, TrainTarget::Role::Skill, k};
        bool busy = false;  // already training in a session
        for (auto& s : _sessions.sessions())
            if (s->target() == t && s->designName() == _design.name &&
                s->snapshot().state <= SessionSnapshot::State::Paused)
                busy = true;
        if (busy) continue;
        if (!startSession(t, false)) break;
        sub = _design.findSubsystem(subId);  // startSession may assign paths
        ++n;
    }
    if (n == 0)
        showToast("Nothing to start: every skill of " + sub->name + " is trained or training");
    else if (n > 1)
        showToast("Training " + std::to_string(n) + " skills in the background");
    return n;
}

void Editor::editSlotFitness(const TrainTarget& slot) {
    if (_simRunner.isRunning()) {
        showToast("Stop the main window's run to edit fitness");
        return;
    }
    setTrainTarget(slot);  // a skill target edits its own fitness
    _uiManager.editFitnessFromSkillTrainer();
}

TrainingSession* Editor::sessionForSlot(const TrainTarget& slot) {
    TrainingSession* best = nullptr;
    for (auto& s : _sessions.sessions())
        if (s->target() == slot && s->designName() == _design.name) best = s.get();  // newest wins
    return best;
}

void Editor::stopSession(int id) {
    TrainingSession* s = _sessions.find(id);
    if (!s) return;
    if (s->inForeground())
        _simRunner.stop();
    else
        s->stopRun();
}

void Editor::restartSession(int id) {
    TrainingSession* s = _sessions.find(id);
    if (!s) return;
    if (s->inForeground()) backToDesign();
    s->restart();
}

void Editor::closeSession(int id) {
    if (_sessionCamId == id) _sessionCamValid = false;
    _sessions.remove(id, _simRunner);
}

void Editor::saveSessionBest(int id) {
    TrainingSession* s = _sessions.find(id);
    if (!s) return;
    std::string err;
    const std::string p = s->slotPath();
    bool ok;
    if (p.empty()) {
        showToast("This session has no network file");
        return;
    }
    if (s->inForeground()) {
        ok = _simRunner.saveChampion(p, &err);
        if (ok) s->markSaved(p, _simRunner.championVersion());
    } else {
        ok = s->saveChampion("", &err);
    }
    showToast(ok ? "Saved best to " + std::filesystem::path(p).filename().string() : "Save failed: " + err);
}

// ---------------------------------------------------------------------------
// Saving the design's networks with it
// ---------------------------------------------------------------------------

namespace {
std::filesystem::path absNormal(const std::filesystem::path& p) {
    std::error_code ec;
    const std::filesystem::path a = std::filesystem::absolute(p, ec);
    return (ec ? p : a).lexically_normal();
}
// Folder defaultSlotPath() uses for a design file ("" = untitled).
std::filesystem::path defaultSlotDir(const std::string& designFile) {
    namespace fs = std::filesystem;
    if (designFile.empty()) return absNormal("networks");
    const fs::path p(designFile);
    return absNormal(p.parent_path() / (p.stem().string() + "_networks"));
}
}  // namespace

void Editor::relocateSlotFiles(const std::string& designFile) {
    namespace fs = std::filesystem;
    const fs::path oldDir = defaultSlotDir(_designFileOnDisk);
    if (oldDir == defaultSlotDir(designFile)) return;  // same folder: nothing moves
    int copied = 0;
    for (const TrainTarget& t : allTrainTargets(_design)) {
        std::string* ref = slotPathRef(_design, t);
        if (!ref || ref->empty()) continue;
        const fs::path cur = absNormal(*ref);
        if (cur.parent_path() != oldDir) continue;  // a file chosen elsewhere stays where it is
        const std::string dst = defaultSlotPath(_design, designFile, t);
        if (absNormal(dst) == cur) continue;
        std::error_code ec;
        if (fs::is_regular_file(cur, ec)) {
            fs::create_directories(fs::path(dst).parent_path(), ec);
            ec.clear();
            fs::copy_file(cur, dst, fs::copy_options::overwrite_existing, ec);
            if (ec) {
                std::cerr << "Could not copy " << *ref << " to " << dst << ": " << ec.message() << "\n";
                continue;  // keep pointing at the old file
            }
            ++copied;
        }
        // Sessions training this slot save to the new file from now on.
        for (const auto& s : _sessions.sessions())
            if (!s->slotPath().empty() && absNormal(s->slotPath()) == cur) s->setSlotPath(dst);
        *ref = dst;
    }
    if (copied)
        std::cout << "Copied " << copied << " network file(s) to " << defaultSlotDir(designFile).string() << "\n";
}

void Editor::saveSlotNetworks(const std::string& designFile) {
    std::vector<std::string> saved, failed;
    // Background / focused sessions of this design whose best is not on disk yet.
    // Several sessions on one slot: the best champion wins.
    struct Pending {
        TrainingSession* s;
        double fitness;
    };
    std::map<std::string, Pending> pending;  // by slot file
    for (const auto& up : _sessions.sessions()) {
        TrainingSession* s = up.get();
        const std::string p = s->slotPath();
        if (p.empty() || s->designName() != _design.name) continue;
        if (!validTrainTarget(_design, s->target()) || slotFile(s->target()) != p) continue;
        const uint32_t want = trainTargetLayout(_design, s->target()).hash();
        const SessionSnapshot snap = s->snapshot();
        bool unsaved;
        uint32_t have;
        if (s->inForeground()) {
            unsaved =
                _simRunner.champion() && !_simRunner.isPlayback() && snap.savedVersion != _simRunner.championVersion();
            have = _simRunner.championInfo().layoutHash;
        } else {
            unsaved = snap.hasChampion && !snap.playback && snap.savedVersion != snap.championVersion;
            auto lk = s->lockForUi();
            have = s->runner().championInfo().layoutHash;
        }
        if (!unsaved || have != want) continue;  // saved already, or trained for an older layout
        auto it = pending.find(p);
        if (it == pending.end() || snap.champion > it->second.fitness) pending[p] = Pending{s, snap.champion};
    }
    for (auto& [path, pd] : pending) {
        std::string err;
        bool ok;
        if (pd.s->inForeground()) {
            ok = _simRunner.saveChampion(path, &err);
            if (ok) pd.s->markSaved(path, _simRunner.championVersion());
        } else {
            ok = pd.s->saveChampion("", &err);
        }
        const std::string label = trainTargetLabel(_design, pd.s->target());
        if (ok)
            saved.push_back(label);
        else
            failed.push_back(label + " (" + err + ")");
    }

    // The editor's own run (not a session): its champion, if trained for a slot of this design.
    if (!_sessions.focused() && !_design.classicController() && _simRunner.champion() &&
        _simRunner.championVersion() != _mainSavedVersion && _simRunner.design().name == _design.name) {
        const TrainTarget t = _simRunner.trainTarget();
        std::string path = validTrainTarget(_design, t) ? slotFile(t) : "";
        const bool sameLayout = validTrainTarget(_design, t) &&
                                _simRunner.championInfo().layoutHash == trainTargetLayout(_design, t).hash();
        // A session training the same file owns it.
        const bool owned = !path.empty() && std::any_of(_sessions.sessions().begin(), _sessions.sessions().end(),
                                                        [&](const auto& s) { return s->slotPath() == path; });
        if (sameLayout && !owned) {
            if (path.empty()) path = defaultSlotPath(_design, designFile, t);
            std::string err;
            if (_simRunner.saveChampion(path, &err)) {
                if (std::string* ref = slotPathRef(_design, t)) *ref = path;
                _mainSavedVersion = _simRunner.championVersion();
                saved.push_back(trainTargetLabel(_design, t));
            } else {
                failed.push_back(trainTargetLabel(_design, t) + " (" + err + ")");
            }
        }
    }

    auto join = [](const std::vector<std::string>& v) {
        std::string out;
        for (const auto& x : v) out += (out.empty() ? "" : ", ") + x;
        return out;
    };
    if (!saved.empty()) std::cout << "Saved trained networks: " << join(saved) << "\n";
    if (!failed.empty()) std::cerr << "Could not save networks: " << join(failed) << "\n";
    if (!failed.empty())
        showToast("Could not save networks: " + join(failed));
    else if (!saved.empty())
        showToast("Saved " + std::to_string(saved.size()) + " trained network(s): " + join(saved));
}

void Editor::watchSessionInMain(int id) {
    _uiManager.hideSkillTrainer();
    viewSession(id);
}

// The Skills & Sessions window's live view of a session.
void Editor::drawSessionView(int id, bool replay, const UIRect& r) {
    TrainingSession* s = _sessions.find(id);
    if (!s) return;
    if (_sessionCamId != id) {
        _sessionCamId = id;
        _sessionCamValid = false;
    }
    std::unique_lock<std::mutex> lock;
    const bool fg = s->inForeground();
    if (!fg) lock = s->lockForUi();  // its thread waits while we read it
    SimulationRunner& run = fg ? _simRunner : s->runner();
    ChampionReplay& rep = fg ? _replay : s->replay();
    if (!run.isRunning() && !run.champion()) return;
    // A background session's replay is simulated here (the main view's one in render()).
    if (replay && !fg && run.champion()) rep.update(run, run.config().timeStep);
    const Robot* robot = replay ? rep.robot() : liveLeader(&run);
    drawRunView(run, robot, replay, r, _sessionCam, _sessionCamValid);
    _renderer.pushUI();  // back to UI coordinates for the window's widgets
}

// Terrain > Mirror: flips the course direction (a generated terrain keeps
// being generated, with dir=left toggled).
void Editor::mirrorTerrain() {
    flipTerrainInPlace(_terrain);
    terrainChanged();
    showToast(std::string("Terrain mirrored: the course now runs ") +
              (_terrain.hasFinish() && _terrain.finishX < _terrain.spawnX ? "left" : "right"));
}

}  // namespace mech

namespace mech {

// UI pass: "Viewing <session>" strip at the top of the canvas.
void Editor::drawSessionBanner() {
    TrainingSession* s = _sessions.focused();
    if (!s) return;
    auto lm = _uiManager.layout();
    const SessionSnapshot snap = s->snapshot();
    std::string text = "Viewing session: " + s->label() + "  (" + sessionStateName(snap.state) + ", gen " +
                       std::to_string(snap.generation) + ")";
    text += _simRunner.isRunning() ? "   Esc: back to design (keeps training)" : "   Space: new run";
    const double fs = lm.fontSmall(), h = 7.0 * fs + 8.0;
    const double y = lm.canvasY() + lm.canvasH() - h;
    drawUIRect(_renderer, lm.canvasX(), y, lm.canvasW(), h, Color{0.10, 0.16, 0.12, 0.85});
    drawText(_renderer, lm.canvasX() + 8.0, y + 4.0, fs, ui::fitText(text, fs, lm.canvasW() - 16.0),
             Color{0.70, 0.92, 0.65});
}

}  // namespace mech

namespace mech {

// Worlds the main window's next run may use, given what sessions hold (Box2D
// allows 128 per process). False (with a toast) when there is no room at all.
bool Editor::fitMainRunToWorldBudget(const EvolutionConfig& cfg) {
    const int validation = cfg.env.procedural ? std::max(1, cfg.env.validationTerrains) : 0;
    const int free = SessionManager::kWorldBudget - PhysicsWorld::liveCount() - validation;
    if (free < 1) {
        showToast("No physics worlds left: stop or close a training session first");
        return false;
    }
    _simRunner.setWorldCap(std::min(64, free));
    return true;
}

}  // namespace mech
