#include "editor/debug/screenshot_driver.h"
#include "editor/editor.h"
#include "util/png_writer.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>

namespace mech {

namespace {

// Writes the back buffer (what was just drawn) to `path`.
void saveFramebuffer(GLFWwindow* window, const std::string& path) {
    int fbW = 0, fbH = 0;
    glfwGetFramebufferSize(window, &fbW, &fbH);
    std::vector<uint8_t> px((size_t)fbW * fbH * 3), flipped(px.size());
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, fbW, fbH, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    for (int y = 0; y < fbH; ++y)
        std::copy(px.begin() + (size_t)y * fbW * 3, px.begin() + (size_t)(y + 1) * fbW * 3,
                  flipped.begin() + (size_t)(fbH - 1 - y) * fbW * 3);
    if (writePngRgb(path, fbW, fbH, flipped))
        std::cout << "Saved screenshot " << path << "\n";
    else
        std::cerr << "Failed to write screenshot " << path << "\n";
}

}  // namespace

void ScreenshotDriver::start(Editor& editor) {
    // The preset first: a run started below uses it. "P:part:ROW" also opens term ROW's part chooser.
    std::string preset = fitness;
    int partRow = -1;
    if (const size_t at = fitness.find(":part:"); at != std::string::npos) {
        preset = fitness.substr(0, at);
        partRow = std::atoi(fitness.c_str() + at + 6);
    }
    if (!preset.empty() && preset != "-") editor.training().fitness = FitnessConfig::preset(preset);
    if (attempt)
        editor.testDrive().start(true);
    else if (!testKeys.empty())
        editor.testDrive().start();
    else if (!path.empty() && autoRun)
        editor.startSimulation();
    if (sessions > 0) {
        int n = 0;
        for (const TrainTarget& t : allTrainTargets(editor.design())) {
            if (n >= sessions) break;
            if (t.role == TrainTarget::Role::Master) continue;  // skills first
            if (TrainingSession* s = editor.slots().startSession(t, false)) {
                s->setAutoSave(true);
                ++n;
            }
        }
    }
    if (!skills.empty()) editor.slots().openSkillTrainer(skills == "-" ? "" : skills);
    if (!fitness.empty()) editor.ui().showFitnessEditor();
    if (partRow >= 0) editor.ui().fitnessEditor().openPartChooser(partRow);
    _viewPending = viewSession > 0;
}

void ScreenshotDriver::beforeFrame(Editor& editor) {
    if (!path.empty() && ++_frame >= frames) _capture = true;
    // View a session once it has run a few generations.
    if (_viewPending && _frame > frames / 2) {
        editor.slots().viewSession(viewSession);
        _viewPending = false;
    }
    // Planned assists of the attempt, when their time comes.
    for (; _assistNext < assists.size() && assists[_assistNext].time <= editor.runner().genTime() + 1e-9; ++_assistNext)
        editor.runner().useAssist(assists[_assistNext].type, assists[_assistNext].pos);
    // Test-drive key presses, evenly spaced over the screenshot frames.
    if (_keyNext < testKeys.size() && _frame >= (int)((_keyNext + 1) * frames / (testKeys.size() + 1))) {
        const int key = testKeys[_keyNext++];
        editor.testDrive().debugDown.push_back(key);
        editor.testDrive().onKey(key, GLFW_PRESS);
    }
}

void ScreenshotDriver::afterFrame(GLFWwindow* window) {
    if (!_capture) return;
    saveFramebuffer(window, path);
    _capture = false;
    path.clear();
    glfwSetWindowShouldClose(window, GLFW_TRUE);
}

}  // namespace mech
