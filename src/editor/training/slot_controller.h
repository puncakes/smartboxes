#pragma once
#include "editor/ui/ui_types.h"
#include "evolution/network_io.h"
#include "robot/controller_layout.h"
#include "robot/robot_design.h"
#include "terrain/terrain.h"
#include "training/training_session.h"
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace mech {

class Editor;
class Renderer;
class SimulationRunner;
class UIManager;
struct Selection;

// Everything about which network trains and with what. A design's controllers (main + subsystems)
// each have slots: a single network, or a master plus skills (a slot is named by a TrainTarget).
// This owns the train target of the main window's run, the network file of every slot, the
// per-slot course / training / fitness overrides, the background training sessions and the
// commands of the Skills & Sessions window.
//
// Implemented in slot_controller.cpp (train target, slot files, controller actions and canvas
// tints) and slot_sessions.cpp (what a slot trains with, sessions, Skills & Sessions commands).
class SlotController {
public:
    SlotController(Editor& editor, RobotDesign& design, SimulationRunner& runner, UIManager& ui, Renderer& renderer,
                   Selection& selection, EvolutionConfig& training)
        : _ed(editor), _design(design), _simRunner(runner), _uiManager(ui), _renderer(renderer), _sel(selection),
          _training(training) {}

    // Controllers: subsystems, skill libraries, master networks (slot_controller.cpp).
    // The train target is the one network a Run evolves; every other network
    // of the design is frozen. While a skill is the target, the fitness
    // function shown/edited is that skill's own (the design's is kept aside).
    const TrainTarget& trainTarget() const { return _trainTarget; }
    void setTrainTarget(const TrainTarget& t);
    // Network file of a controller slot ("" if unset).
    std::string slotFile(const TrainTarget& slot) const;
    // Pick (load) a file for a slot, or save the run's champion into it (save = true).
    void setSlotFile(const std::string& slotSpec, const std::string& path, bool save);
    // Subsystem owning the current selection (-1: nothing assignable selected).
    int selectionSubsystem() const;
    // The design's own fitness function (not a skill's being edited).
    const FitnessConfig& designFitness() const;

    // Training sessions (slot_sessions.cpp): background runs, each evolving
    // one slot of a design snapshot on its own thread. One can be viewed in the
    // main window (its runner is swapped into _simRunner) or in the preview.
    SessionManager& sessions() { return _sessions; }
    const SessionManager& sessions() const { return _sessions; }
    // Start a background session for a slot (watch = play its saved network).
    TrainingSession* startSession(const TrainTarget& slot, bool watch);
    void viewSession(int id);  // main window shows the session
    void backToDesign();  // main window back to the editable design
    void sendRunToBackground();  // main window's own run becomes a session
    // Train-tab buttons ("skills", "ses:design", "ses:background", "terrainMirror").
    bool sessionAction(const std::string& a);

    // Skills & Sessions window (ui_skill_trainer.cpp). `select`: a slot spec
    // ("main:skill:walk") or "s<id>" to preselect a row; "" keeps the last one.
    void openSkillTrainer(const std::string& select = "");
    int skillsController() const { return _skillsSub; }
    void setSkillsController(int id);
    std::vector<TrainTarget> controllerSlots(int subId) const;  // master + skills, or the single network
    TrainTarget addSkill();  // to the window's controller; returns the new slot
    void removeSkill(const TrainTarget& slot);
    // Moves the slot's network file to <file>.bak (the path stays set), so the
    // next training starts from random networks.
    void resetSlotNetwork(const TrainTarget& slot);
    bool renameSkill(const TrainTarget& slot, const std::string& name);
    // A slot's course (SlotSetup: a skill's, or its subsystem's for the single /
    // master network). Flipping mirrors this slot's course only.
    void useEditorTerrainForSlot(const TrainTarget& slot);
    void useDesignTerrainForSlot(const TrainTarget& slot);
    void flipSlotTerrain(const TrainTarget& slot);
    bool slotHasOwnTerrain(const TrainTarget& slot) const;
    bool slotTerrainFlipped(const TrainTarget& slot) const;
    bool slotCanRandomize(const TrainTarget& slot) const;  // its course is generated
    bool slotHasOwnFitness(const TrainTarget& slot) const;
    // A slot's own training parameters (off = the Train tab's). Turning them on
    // copies the current ones; every edit below turns them on.
    bool slotHasOwnTraining(const TrainTarget& slot) const;
    void setSlotOwnTraining(const TrainTarget& slot, bool on);
    void setSlotTrainingField(const TrainTarget& slot, const std::string& field,
                              double v);  // trainPop/Gens/Dur/Step/Grav
    void cycleSlotStrategy(const TrainTarget& slot);
    void toggleSlotTerrainRandomize(const TrainTarget& slot);
    int trainUntrained();  // sessions for every untrained skill; returns how many
    void editSlotFitness(const TrainTarget& slot);  // Fitness editor bound to the slot
    TrainingSession* sessionForSlot(const TrainTarget& slot);  // newest session of this design's slot
    void stopSession(int id);
    void restartSession(int id);
    void closeSession(int id);
    void saveSessionBest(int id);
    // On design save: copy slot files from the previous default folder ("networks/"
    // while untitled, "<old>_networks/" after Save As) into this file's folder.
    void relocateSlotFiles(const std::string& designFile);
    // On design save: write every trained-but-unsaved champion (sessions and the
    // main run) to its slot file, so the design's skills are saved with it.
    void saveSlotNetworks(const std::string& designFile);
    void watchSessionInMain(int id);  // closes the window, views the session
    // Draws session `id` (its leader, or its best's replay) into `r` (UI px).
    void drawSessionView(int id, bool replay, const UIRect& r);
    // Fitness / terrain a slot trains with (a skill's own, else the design's).
    FitnessConfig slotFitness(const TrainTarget& slot) const;
    TerrainDesign slotTerrain(const TrainTarget& slot, std::string* desc = nullptr) const;
    // Everything a run of the slot uses but the terrain: training parameters,
    // gravity, fitness, "new seed each generation" (env).
    EvolutionConfig slotConfig(const TrainTarget& slot) const;
    // One line: strategy, population, generations, timing, gravity, course.
    static std::string slotSetupSummary(const EvolutionConfig& c, const TerrainDesign& t);
    // +1 / -1 when the slot's fitness rewards moving right / left but its
    // terrain's finish lies the other way; 0 when they agree.
    int slotDirectionMismatch(const TrainTarget& slot) const;
    // Metadata of a network file (fitness, generation), cached by mtime; null if missing.
    const NetworkFileInfo* slotFileInfo(const std::string& path) const;

    // ---- Used by the editor and its other components ----
    bool controllerAction(const std::string& a);  // "act:" buttons of the controller panels; true if handled
    bool controllerActionOn(const std::string& a, bool& on) const;
    void applyEditForSubsystem(const std::string& f, const std::string& value);
    void storeSkillFitness();  // _training.fitness -> the target skill (if one)
    void deactivateSkillFitness(bool store);  // back to the design's fitness
    void resetTrainTarget();  // after loading / new design
    void refreshTrainTarget();  // after undo/redo or structure edits
    void assignSelectionToSubsystem(int subId);
    void saveChampionToTarget();
    void watchTarget();  // play the target's saved network with the rest frozen
    void drawSubsystemItems(int subId, double alpha);  // canvas tint of a subsystem's items
    void drawSkillLabels();  // UI pass: active skills above the leader
    void drawSessionBanner();
    // Shrinks the main run's world cap to what the sessions leave; false (toast) if nothing is left.
    bool fitMainRunToWorldBudget(const EvolutionConfig& cfg);
    void terrainChanged() { _slotTerrainCache.clear(); }  // slots flipping the design's terrain derive from it
    // The main run's champion version already written to its slot file.
    void markMainChampionSaved();

private:
    Editor& _ed;
    RobotDesign& _design;
    SimulationRunner& _simRunner;
    UIManager& _uiManager;
    Renderer& _renderer;
    Selection& _sel;
    EvolutionConfig& _training;  // the Train tab's parameters and the fitness being edited

    TrainTarget _trainTarget;
    FitnessConfig _designFitness;  // the design's fitness while _skillFitnessActive
    bool _skillFitnessActive = false;  // _training.fitness is the target skill's
    std::string _skillFitnessLoaded;  // its JSON when activated (store only real edits)
    SessionManager _sessions;
    int _skillsSub = 0;  // Skills & Sessions window controller
    Vec2 _sessionCam;  // its live view camera
    bool _sessionCamValid = false;
    int _sessionCamId = -1;
    mutable std::map<std::string, TerrainDesign>
        _slotTerrainCache;  // slot courses by "file:"/"fileflip:"/"gen:"/"design:" key
    mutable std::map<std::string, std::pair<std::filesystem::file_time_type, NetworkFileInfo>> _fileInfoCache;
    int _mainSavedVersion = -1;  // _simRunner champion version already written to its slot

    DesignSubsystem* skillsSub();  // the Skills & Sessions controller (falls back to main)
    // Applies `edit` to the slot's own training parameters (turning them on first).
    void editSlotTraining(const TrainTarget& slot, const std::function<void(EvolutionConfig&)>& edit);
};

}  // namespace mech
