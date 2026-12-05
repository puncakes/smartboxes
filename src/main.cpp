#include "simulation.h"
#include "editor/editor.h"
#include <iostream>

using namespace mech;

int main(int argc, char** argv) {
    bool headless = false;
    int generations = 100, width = 1000, height = 700;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--headless") headless = true;
        else if (arg == "--gpu") {
            // Legacy flag: now just an alias for headless fast training.
            // Kept for backwards compatibility.
            headless = true;
            std::cerr << "Note: --gpu is deprecated; running fast CPU training instead.\n";
        }
        else if (arg == "--editor" || arg == "-e") {
            // Editor mode is now the default; this flag is accepted for compatibility.
        }
        else if (arg == "--generations" && i + 1 < argc) generations = std::stoi(argv[++i]);
        else if (arg == "--width"       && i + 1 < argc) width       = std::stoi(argv[++i]);
        else if (arg == "--height"      && i + 1 < argc) height      = std::stoi(argv[++i]);
        else if (arg == "--help" || arg == "-h") {
            std::cout << "NeuralMech CPP - NEAT Robot Evolution (OpenGL)\n"
                      << "Usage: neuralmech [options]\n"
                      << "  --headless       Run without a window (fast CPU training)\n"
                      << "  --editor, -e     Start in Robot Editor mode\n"
                      << "  --generations N  Number of generations to train\n"
                      << "  --width N        Window width\n"
                      << "  --height N       Window height\n";
            return 0;
        }
    }

    if (headless) {
        Simulation sim;
        if (!sim.init(width, height, headless)) {
            std::cerr << "Failed to initialize simulation\n";
            return 1;
        }
        std::cout << "Running fast CPU training for " << generations << " generations...\n";
        sim.runTraining(generations);
        std::cout << "Training complete. Best fitness: "
                  << sim.ga().bestGenome()->fitness << "\n";
        return 0;
    }

    // Default: go straight into the Robot Editor on startup.
    Editor editor;
    if (!editor.init(width, height, "NeuralMech CPP - Robot Editor")) {
        std::cerr << "Failed to initialize editor\n";
        return 1;
    }
    std::cout << "=== Robot Editor Mode ===\n"
              << "Design your robot with mouse clicks/drags.\n"
              << "Top menu / toolbar for adding parts.\n"
              << "Right panel is the hierarchical properties menu for the selected part.\n"
              << "File menu Save/Load (Ctrl+S / Ctrl+O) stores JSON to robot.json\n"
              << "Press SPACE or Run to simulate the edited robot with physics.\n";
    editor.run();
    editor.shutdown();
    return 0;
}
