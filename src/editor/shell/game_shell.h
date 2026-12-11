#pragma once
#include "editor/training/preview_window.h"
#include "editor/ui/ui_types.h"
#include "game/level_catalog.h"
#include "game/progress.h"
#include <string>
#include <vector>

namespace mech {

class Editor;
class Renderer;
class SimulationRunner;
class UIManager;

// The game around the workshop: main menu, level select, level briefing and the attempt screen.
// While one of those is open it draws the whole frame and takes all input; Screen::Workshop is
// the editor itself. Levels are attempted with the robot that is open in the workshop, on the
// level's own terrain: the workshop's terrain (the training course) is never replaced, and a
// level is never offered as one. Finished attempts are recorded in the profile's progress file.
//
// The campaign (game/campaign.h) adds structure to the shipped levels: chapters, which level is
// open, the parts a win unlocks in the workshop's Parts Library, and per level a lesson, training
// courses to set the workshop up with and a starter robot (a robot pack copied into the profile).
class GameShell {
public:
    enum class Screen { Workshop, MainMenu, Levels, Briefing, Play };

    GameShell(Editor& editor, Renderer& renderer, SimulationRunner& runner, UIManager& ui)
        : _ed(editor), _renderer(renderer), _simRunner(runner), _uiManager(ui) {}

    Screen screen() const { return _screen; }
    bool active() const { return _screen != Screen::Workshop; }
    // Leaving Play stops the attempt; Levels rescans the level folders.
    void open(Screen s);
    bool openBriefing(const std::string& levelId);  // false: no such level
    void play();  // attempt the briefed level

    void update();  // every frame: records a finished attempt, leaves Play when its run is gone
    void renderWorld();  // world pass (sub-viewports); only while active()
    void renderUi();  // UI pass
    // Input while active(); UI px, origin bottom-left. True = consumed (always, while active).
    bool onMouseButton(int button, int action, double ux, double uy);
    bool onKey(int key, int action);
    bool onScroll(double yoff);

    // Workshop, Terrain > Save to My Levels: the terrain becomes one of the player's own levels.
    void saveUserLevel(const TerrainDesign& terrain);
    // Terrain > Import Level: a level file from anywhere, copied into the player's own levels.
    void importLevel(const std::string& path);
    // Parts Library: the campaign level whose win unlocks a catalog part ("Scrap Run"), "" = free to use.
    std::string partLockReason(const std::string& catalogId);
    const Progress& progress();
    // --screenshot-screen: "menu", "levels", "brief:<level id or number>", "play:<...>"; brief / play
    // take briefing buttons to click first ("brief:1:starter", "brief:2:course:0", "play:1:starter");
    // "import:<level file>" imports it into My Levels and shows the list.
    void debugOpen(const std::string& spec);

private:
    struct Button {
        std::string id, label, help;
        UIRect r;
        bool enabled = true;
    };

    Editor& _ed;
    Renderer& _renderer;
    SimulationRunner& _simRunner;
    UIManager& _uiManager;

    Screen _screen = Screen::Workshop;
    std::vector<LevelEntry> _levels;
    Campaign _campaign;  // read with the levels (scan)
    bool _scanned = false;
    std::vector<std::string> _earned;  // labels of the parts the attempt just recorded unlocked
    Progress _progress;
    bool _progressOpen = false;
    int _level = -1;  // index in _levels of the briefed / played level
    int _scroll = 0;  // first level row shown
    std::vector<Button> _buttons;  // of the frame being drawn (hit-tested on the next click)
    std::string _hoverId;
    double _hoverStart = 0.0;

    // Play
    Vec2 _cam;
    bool _camValid = false;
    double _halfH = 3.6;
    WorldView _view;
    bool _recorded = false;  // the finished attempt is in the progress file
    bool _newBest = false;

    void scan();
    const LevelEntry* level() const;
    const CampaignLevel* campaignLevel(const LevelEntry* lv) const;  // null: not a listed campaign level
    bool levelOpen(int index, std::string* why = nullptr);  // false: locked by the campaign
    void useStarter();  // the briefed level's starter robot becomes the workshop's design
    void setUpCourse(int index);  // the briefed level's training course `index` in the workshop
    UIRect window() const;
    void click(const std::string& id);
    void quit();

    // Drawing (UI pass)
    bool button(const std::string& id, const std::string& label, const UIRect& r, const std::string& help,
                bool enabled = true, bool accent = false);
    void drawStars(double x, double yMid, double radius, int stars);
    void drawTitle(const std::string& text, const std::string& sub);
    void drawToast();
    void drawMainMenu();
    void drawLevels();
    void drawBriefing();
    void drawPlay();
    UIRect briefingPreviewRect() const;
};

}  // namespace mech
