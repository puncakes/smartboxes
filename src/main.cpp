#include "simulation.h"
#include <iostream>

using namespace mech;

int main(int argc, char** argv) {
    bool headless = false;
    bool gpuTrain = false;
    int generations = 100;
    int width = 1000;
    int height = 700;

    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--headless") headless = true;
        else if (arg == "--gpu") gpuTrain = true;
        else if (arg == "--generations" && i + 1 < argc) {
            generations = std::stoi(argv[++i]);
        } else if (arg == "--width" && i + 1 < argc) {
            width = std::stoi(argv[++i]);
        } else if (arg == "--height" && i + 1 < argc) {
            height = std::stoi(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "NeuralMech CPP - NEAT Robot Evolution (OpenGL)\n";
            std::cout << "Usage: neuralmech [options]\n";
            std::cout << "  --headless       Run without a window\n";
            std::cout << "  --gpu            Start in GPU training mode\n";
            std::cout << "  --generations N  Number of generations to train (GPU mode)\n";
            std::cout << "  --width N        Window width\n";
            std::cout << "  --height N       Window height\n";
            return 0;
        }
    }

    Simulation sim;
    if (!sim.init(width, height, headless)) {
        std::cerr << "Failed to initialize simulation\n";
        return 1;
    }

    if (gpuTrain || headless) {
        std::cout << "Running GPU training for " << generations << " generations...\n";
        sim.runGpuTraining(generations);
        std::cout << "Training complete. Best fitness: "
                  << sim.ga().bestGenome()->fitness << "\n";
        return 0;
    }

    // Real-time interactive loop
    std::cout << "NeuralMech CPP running in real-time mode.\n";
    std::cout << "Press G to toggle GPU training mode.\n";
    std::cout << "Press ESC to quit.\n";

    double lastTime = glfwGetTime();
    while (!glfwWindowShouldClose(sim.renderer().window())) {
        double now = glfwGetTime();
        double dt = now - lastTime;
        lastTime = now;

        // input handling
        if (glfwGetKey(sim.renderer().window(), GLFW_KEY_ESCAPE) == GLFW_PRESS)
            break;
        if (glfwGetKey(sim.renderer().window(), GLFW_KEY_G) == GLFW_PRESS) {
            sim.toggleMode();
            std::cout << "Switched to "
                      << (sim.mode() == SimMode::RealTime ? "real-time" : "GPU train")
                      << " mode\n";
            // simple debounce
            glfwPollEvents();
            glfwWaitEventsTimeout(0.25);
        }

        if (sim.mode() == SimMode::RealTime) {
            sim.runRealTimeFrame();
        } else {
            // GPU train one "generation step" per frame + render
            sim.trainGenerationGpu();
            sim.renderRealTime();
        }    }

    sim.shutdown();
    return 0;
}
