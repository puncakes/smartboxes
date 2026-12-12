// Train tab: training parameters, fitness summary, run statistics and the train target.
#include "editor/ui/properties_builder.h"
#include "editor/ui/ui_fitness_editor.h"

namespace mech {
namespace props {

void Builder::trainTab() {
    const SimulationRunner* runner = &editor.runner();
    if (out.isSimRunning && runner) {
        trainStats(*runner);
        return;
    }
    skillsSummary();
    curY -= lm.gapXS();
    if (design && !design->classicController()) {
        trainTargetSection();
        curY -= lm.gapXS();
    }
    if (design) {
        testDriveSection();
        curY -= lm.gapXS();
    }
    if (section("sim", "Simulation")) {
        fullButton("strategyToggle", std::string("Strategy: ") + strategyName(training.strategy));
        curY -= lm.gapS();
        fieldRow(training, "simPop");
        fieldRow(training, "simDuration");
        fieldRow(training, "simTimeStep");
        fieldRow(training, "simGenerations");
    }
    curY -= lm.gapXS();
    bool isNEAT = training.strategy == EvoStrategyType::NEAT;
    if (isNEAT) {
        if (section("neat", "NEAT Settings")) {
            fullButton("elitismToggle", training.neat.elitism ? "Elitism: On" : "Elitism: Off");
            note("k-means speciation");
            // Breeding fine-tuning: collapsed until opened (the defaults work well).
            if (section("neatAdvanced", "Advanced breeding", 3, 0)) {
                fieldRow(training, "simMutation");
                fieldRow(training, "simBreedPct");
                fieldRow(training, "simBreedPool");
                note("Fractions 0-1. Defaults: 1, 0.7, 0.5");
            }
        }
    } else if (section("es", "OpenAI-ES Settings")) {
        fieldRow(training, "esLearningRate");
        fieldRow(training, "esSigma");
        fieldRow(training, "esWeightDecay");
        fieldRow(training, "esHiddenSize");
        fieldRow(training, "esHiddenSize2");
        buttonPair("esMirroredToggle", training.es.mirroredSampling ? "Mirrored: On" : "Mirrored: Off", "esAdamToggle",
                   training.es.useAdam ? "Adam: On" : "SGD");
        buttonPair("esRankNormToggle", training.es.rankNormalization ? "RankNorm: On" : "RankNorm: Off",
                   "esRankTiesToggle", training.es.tieAwareRanks ? "Ties: Shared" : "Ties: Off");
        fullButton("esObsNormToggle", training.es.obsNormalization ? "Input Norm: On" : "Input Norm: Off");
        note(training.es.hiddenSize2 > 0 ? "MLP: in -> hidden -> hidden 2 -> out (tanh)"
                                         : "MLP: in -> hidden(tanh) -> out(tanh)");
    }
    curY -= lm.gapXS();
    if (section("fitness", "Fitness")) {
        {
            std::string f = FitnessEditor::formula(training.fitness, editor.design());
            if (training.fitness.stopScoringOnFall) f += "  [stop on fall]";
            if (training.fitness.scoreDelay > 0.0) f += "  [delay " + formatFixed(training.fitness.scoreDelay) + "s]";
            if (training.fitness.handsOffDelay && training.fitness.scoreDelay > 0.0) f += "  [hands-off]";
            if (training.fitness.rounds > 1) f += "  [" + std::to_string(training.fitness.rounds) + " rounds]";
            // Wrap the formula over a few lines at term boundaries.
            const double maxW = lm.rightPanelW() - lm.wPct(24);
            std::string line;
            std::istringstream ss(f);
            std::string word;
            int lines = 0;
            while (ss >> word && lines < 6) {
                std::string cand = line.empty() ? word : line + " " + word;
                if (!line.empty() && measureText(cand, lm.fontTiny()) > maxW) {
                    note(line);
                    line = word;
                    ++lines;
                } else
                    line = cand;
            }
            if (!line.empty() && lines < 6) note(line);
        }
        curY -= lm.gapXS();
        fullButton("openFitness", "Edit Fitness Function...");
    }
    if (const SimulationRunner* r = &editor.runner(); r && r->hasSeedNetwork()) {
        curY -= lm.gapXS();
        if (section("seed", "Loaded Network")) {
            note(r->seedInfo().path.empty() ? "(unsaved)" : r->seedInfo().path);
            note("Run seeds evolution from it");
            fullButton("clearSeed", "Clear Loaded Network");
        }
    }
}

void Builder::trainStats(const SimulationRunner& runner) {
    auto line = [&](const std::string& t, double fs, const Color& c) {
        label(t, fs, c);
        curY -= lm.gapL();
    };
    std::string stratName = runner.isPlayback() ? "Playback" : runner.strategy() ? runner.strategy()->name() : "NEAT";
    line(stratName + " Gen " + std::to_string(runner.generation()), lm.fontMedium(), Color{0.65, 0.85, 0.55});
    std::ostringstream b;
    b << std::fixed << std::setprecision(3);
    if (runner.champion())
        b << (runner.usesValidation() ? "Champion (valid.): " : "Champion: ") << runner.championFitness() << "  gen "
          << runner.championGeneration();
    else
        b << "Champion: -";
    line(b.str(), lm.fontBody(), Color{0.85, 0.85, 0.9});
    std::string tname = runner.terrain().name;
    if (runner.usesValidation()) tname += "  diff " + formatFixed(runner.currentDifficulty(), 2);
    line("Terrain: " + tname, lm.fontSmall(), Color{0.6, 0.75, 0.85});
    line("Pop: " + std::to_string(runner.population().size()) + "  Time: " + formatFixed(runner.genTime(), 2),
         lm.fontBody(), Color{0.7, 0.7, 0.75});
    int dead = 0;
    for (auto& r : runner.population())
        if (editor.painter().isRobotDead(r)) ++dead;
    line("Dead: " + std::to_string(dead) + " / " + std::to_string(runner.population().size()), lm.fontBody(),
         Color{0.75, 0.55, 0.52});
    if (const auto& tpl = runner.brainTemplate(); tpl && !tpl->classic) {
        line((runner.isPlayback() ? "Playing: " : "Training: ") +
                 trainTargetLabel(runner.design(), runner.trainTarget()),
             lm.fontSmall(), Color{0.9, 0.8, 0.5});
        for (size_t i = 0; i < tpl->warnings.size() && i < 4; ++i) note(tpl->warnings[i]);
        if (!runner.isPlayback() && runner.champion()) {
            const std::string f = editor.slots().slotFile(runner.trainTarget());
            fullButton("act:saveToTarget",
                       "Save best to " +
                           (f.empty() ? std::string("new file") : std::filesystem::path(f).filename().string()));
        }
    }
    curY -= lm.gapS();
    if (editor.slots().sessions().focused())
        fullButton("act:ses:design", "Back to design (keeps training)");
    else
        fullButton("act:ses:background", "Continue in background");
    fullButton("act:skills", "Open Skills & Sessions...  (K)");
    note("Space = stop   R = reset");
    note("Save it: Simulate > Save Best Network");
}

// ===========================================================================
// Terrain tab
// ===========================================================================

// Train tab: which network a Run evolves, and the state of the frozen ones.
void Builder::trainTargetSection() {
    if (!section("target", "Train target")) return;
    const TrainTarget& t = editor.slots().trainTarget();
    const DesignSubsystem* ts = design->findSubsystem(t.subsystem);
    fullButton("act:trainTargetCycle", "Target: " + trainTargetLabel(*design, t));
    switch (t.role) {
        case TrainTarget::Role::Single: note("Evolves this controller's network."); break;
        case TrainTarget::Role::Master: note("Evolves the master; skills frozen."); break;
        case TrainTarget::Role::Skill: note("Evolves this skill alone (no master)."); break;
    }
    if (t.role == TrainTarget::Role::Skill && ts && t.skill < (int)ts->skills.size())
        note("Fitness below is skill '" + ts->skills[t.skill].name + "'s own.");
    note("Saves to: " + slotStatus(editor.slots().slotFile(t)));
    // Frozen networks of the other slots.
    for (int id : design->subsystemIds()) {
        const DesignSubsystem& s = *design->findSubsystem(id);
        if (s.mode == DesignSubsystem::Mode::Single) {
            if (!(t.subsystem == id)) note(s.name + ": " + slotStatus(s.network));
            continue;
        }
        if (t.subsystem == id && t.role == TrainTarget::Role::Skill) continue;  // runs alone
        if (!(t.subsystem == id && t.role == TrainTarget::Role::Master))
            note(s.name + " master: " + slotStatus(s.master));
        for (auto& sk : s.skills) note(s.name + " " + sk.name + ": " + slotStatus(sk.network));
    }
    curY -= lm.gapXS();
    const bool trained = networkFileExists(editor.slots().slotFile(t));
    buttonRow({{"act:watchTarget", trained ? "Watch saved" : "Watch (untrained)"}, {"act:saveToTarget", "Save best"}});
}

}  // namespace props
}  // namespace mech
