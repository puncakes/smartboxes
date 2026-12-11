#pragma once
#include "sim/simulation_runner.h"
#include <cstddef>
#include <string>
#include <vector>

struct GLFWwindow;

namespace mech {

class Editor;

// Drives the editor without interaction for the --screenshot* flags (see AGENTS.md > Verifying
// changes): starts a run, background sessions or a test drive, presses test keys at evenly spaced
// frames, then saves one frame as PNG and closes the window. Inactive while `path` is empty,
// except for `tooltipField`, which only needs a hovered-looking field.
struct ScreenshotDriver {
    std::string path;  // --screenshot ("" = off)
    int frames = 0;  // frames to render before the screenshot
    bool autoRun = false;  // --screenshot-run: start a run first
    bool attempt = false;  // --screenshot-attempt: attempt the terrain's level first
    std::vector<AssistEvent> assists;  // --attempt-assists: spent in that attempt when their time comes
    std::string tooltipField;  // --screenshot-tooltip: show that field's / button's tooltip as if hovered
    int sessions = 0;  // --screenshot-sessions: train the first N skills (or slots) in the background
    int viewSession = 0;  // --screenshot-view: view session K in the main window, halfway through
    std::string skills;  // --screenshot-skills: open the Skills & Sessions window ("-" = default row)
    std::string fitness;  // --screenshot-fitness: open the fitness editor ("-" = as is, else load that preset)
    std::vector<int> testKeys;  // --screenshot-test: start a test drive and press these keys (holds stay down)

    void start(Editor& editor);  // once, before the first frame
    void beforeFrame(Editor& editor);  // every frame, before rendering
    // After the UI was drawn: saves the frame and asks the window to close when it is time.
    void afterFrame(GLFWwindow* window);

private:
    int _frame = 0;
    size_t _keyNext = 0;
    size_t _assistNext = 0;
    bool _viewPending = false;
    bool _capture = false;
};

}  // namespace mech
