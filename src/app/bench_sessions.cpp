#include "app/modes.h"
#include "sim/simulation_runner.h"
#include "training/training_session.h"
#include "util/thread_pool.h"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <thread>

namespace mech {

// --bench-sessions N: how fast N concurrent training sessions (the editor's
// Skills & Sessions, Fast) simulate, against one runner with their total population.
int benchSessions(const RobotDesign& design, const TrainTarget& target, EvolutionConfig cfg,
                  const TerrainDesign& terrain, int sessions, double seconds) {
    using clock = std::chrono::steady_clock;
    cfg.generations = 0;  // run until stopped
    const int pop = cfg.population;
    std::cout << "Benchmark: " << sessions << " sessions x population " << pop << " vs one runner of " << sessions * pop
              << ", " << seconds << " s each, " << ThreadPool::sharedThreadCount() << " threads\n";

    // One runner, like the main window (up to 64 worlds), stepped on this thread.
    double singleRate = 0;
    {
        SimulationRunner r;
        r.setQuiet(true);
        r.setWorldCap(64);
        r.setTerrain(terrain);
        r.setTrainTarget(target);
        EvolutionConfig big = cfg;
        big.population = sessions * pop;
        r.startPopulation(design, big);
        if (!r.isRunning()) {
            std::cerr << "Cannot start: " << r.lastError() << "\n";
            return 1;
        }
        const auto t0 = clock::now();
        double evolveSec = 0;  // steps that ended a generation (serial evolution + respawn)
        const long long steps0 = r.robotSteps();
        while (std::chrono::duration<double>(clock::now() - t0).count() < seconds) {
            const int gen = r.generation();
            const auto s0 = clock::now();
            r.step(r.config().timeStep);
            if (r.generation() != gen) evolveSec += std::chrono::duration<double>(clock::now() - s0).count();
        }
        const double wall = std::chrono::duration<double>(clock::now() - t0).count();
        singleRate = (r.robotSteps() - steps0) / wall;
        std::cout << "  one runner:  " << (long long)singleRate << " robot-steps/s, generation " << r.generation()
                  << " (" << (long long)((r.robotSteps() - steps0) / std::max(1e-9, wall - evolveSec))
                  << " while stepping; evolution " << (int)(100 * evolveSec / wall) << "% of the time)\n";
    }

    // N background sessions, each on its own thread.
    double sesRate = 0;
    {
        SessionManager mgr;
        std::vector<TrainingSession*> list;
        for (int i = 0; i < sessions; ++i) {
            TrainingSession::Setup s;
            s.design = design;
            s.target = target;
            s.config = cfg;
            s.terrain = terrain;
            std::string err;
            TrainingSession* ts =
                mgr.start("bench " + std::to_string(i + 1), std::move(s), TrainingSession::Speed::Fast, &err);
            if (!ts) {
                std::cerr << "Cannot start session " << i + 1 << ": " << err << "\n";
                return 1;
            }
            list.push_back(ts);
        }
        // Time stepping only: wait until every session has built its population.
        for (TrainingSession* ts : list)
            while (ts->snapshot().state == SessionSnapshot::State::Starting)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
        long long steps = 0;
        for (TrainingSession* ts : list) {
            auto lk = ts->lockForUi();
            steps -= ts->runner().robotSteps();
        }
        const auto t0 = clock::now();
        std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
        std::string gens;
        int worlds = 0;
        for (TrainingSession* ts : list) {
            auto lk = ts->lockForUi();
            steps += ts->runner().robotSteps();
            worlds += ts->runner().worldCap();
            gens += (gens.empty() ? "" : " ") + std::to_string(ts->runner().generation());
            ts->runner().stop();
        }
        const double wall = std::chrono::duration<double>(clock::now() - t0).count();
        sesRate = steps / wall;
        std::cout << "  " << sessions << " sessions: " << (long long)sesRate << " robot-steps/s, generations " << gens
                  << ", world caps total " << worlds << "\n";
        SimulationRunner none;
        mgr.clear(none);
    }
    std::cout << "  sessions / one runner = " << (singleRate > 0 ? sesRate / singleRate : 0) << "\n";
    return 0;
}

}  // namespace mech
