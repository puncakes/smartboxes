#pragma once
#include "render/renderer.h"
#include "physics.h"
#include "robot/robot.h"
#include "editor/robot_design.h"
#include "simulation_runner.h"
#include <string>
#include <vector>
#include <unordered_map>

namespace mech {

class Editor {
public:
    Editor() = default;
    ~Editor();

    bool init(int width, int height, const char* title);
    void run();
    void shutdown();

private:
    // Core
    Renderer _renderer;
    PhysicsWorld _simWorld; // used when simulating
    RobotDesign _design;
    SimulationRunner _simRunner; // unified simulation starter (replaces duplicated GA/robot/world logic)

    // Camera (world projection)
    double _camX = 0.0, _camY = 1.0;
    double _camHalfH = 7.0; // half-height in world units
    double _projLeft, _projRight, _projBottom, _projTop;

    // UI scaling - layout is percentage-based, font scale is DPI-aware
    double _uiScale = 1.0; // font scale only
    double _dpiScaleX = 1.0, _dpiScaleY = 1.0;
    void updateUIScale();
    double uiScale() const { return _uiScale; }

    // Percentage helpers: map base design (1000x700) pixels to current window percentages
    double wPct(double px) const { return _winW * (px / 1000.0); }
    double hPct(double px) const { return _winH * (px / 700.0); }
    double pctW(double p) const { return _winW * p; } // p 0..1 of window width
    double pctH(double p) const { return _winH * p; } // p 0..1 of window height

    // Layout: all based on window percentages (not absolute offsets)
    double topBarH() const { return pctH(0.04); }      // 28/700
    double toolBarH() const { return pctH(0.042857); } // 30/700
    double statusH() const { return pctH(0.0314286); } // 22/700
    double rightPanelW() const { return pctW(0.27); }  // 270/1000

    double scaledText(double base) const { return base * _uiScale; }
    // kept for compat - maps to height percentage (closest to old behavior)
    double uiPx(double v) const { return hPct(v); }

    // Selection
    enum class SelType { None, Part, Joint, Thruster, MultiPart };
    SelType _selType = SelType::None;
    int _selId = -1;
    std::vector<int> _multiSelectedIds;
    std::unordered_map<int, Vec2> _dragStartMultiPos;

    // Tool
    enum class Tool { Select, AddBox, AddCircle, AddJoint, AddThruster };
    Tool _tool = Tool::Select;

    // Joint creation state
    int _jointFirstBody = -1;

    // Dragging
    bool _leftDown = false;
    bool _draggingPart = false;
    bool _dragSelecting = false;
    Vec2 _dragStartWorld;
    Vec2 _dragStartPartPos;
    Vec2 _lastWorldPos;
    Vec2 _selectStartScreen;
    Vec2 _selectEndScreen;

    // Right-drag panning
    bool _rightDown = false;
    double _panStartCamX=0, _panStartCamY=0;
    Vec2 _panStartScreen;

    // File dialog
    std::string _filename = "robot.json";
    bool _showSaveDialog = false;
    bool _showLoadDialog = false;
    bool _editingFilename = false;
    std::string _filenameEditBuf;

    // Properties editing
    bool _editingField = false;
    std::string _editFieldName;
    std::string _editBuffer;
    int _editPartId = -1;

    // Simulation params - kept for UI; converted to EvolutionConfig when starting
    struct SimParams {
        int population = 50;
        double duration = 7.0;
        double timeStep = 1.0/60.0;
        double gravityY = -9.81;
        double mutationChance = 0.15;
        double percentBreeding = 0.3;
        double breedingPoolPct = 0.5;
        bool elitism = true;
        bool useEvolution = false;
        int generations = 30;
        double maxMotorSpeed = 8.0;
        double maxForce = 60.0;
        EvolutionConfig toEvolutionConfig() const {
            EvolutionConfig c;
            c.population = population;
            c.duration = duration;
            c.timeStep = timeStep;
            c.gravity = Vec2(0, gravityY);
            c.mutationChance = mutationChance;
            c.percentBreeding = percentBreeding;
            c.breedingPoolPercentage = breedingPoolPct;
            c.elitism = elitism;
            c.generations = generations;
            c.useSineBlend = !useEvolution; // single mode uses sine blend for demo
            return c;
        }
    } _simParams;

    // Simulation state now delegated to _simRunner
    // Convenience accessors to keep old code readable (these forward to runner)
    bool _simulating() const { return _simRunner.isRunning(); }
    bool _simPopulationMode() const { return _simRunner.isPopulationMode(); }
    double _simTime() const { return _simRunner.totalTime(); }
    double _simGenTime() const { return _simRunner.genTime(); }
    int _simGeneration() const { return _simRunner.generation(); }
    GeneticAlgorithm& _simGA() { return _simRunner.ga(); }
    const GeneticAlgorithm& _simGA() const { return _simRunner.ga(); }
    std::vector<Robot>& _simRobots() { return _simRunner.population(); }
    const std::vector<Robot>& _simRobots() const { return _simRunner.population(); }
    Robot* _simRobot() { return _simRunner.singleRobot(); }
    const Robot* _simRobot() const { return _simRunner.singleRobot(); }

    // For single-robot trail visualization (optional)
    std::vector<Vec2> _simTrail;

    // Menu dropdown
    enum class OpenMenu { None, File, Edit, Simulate, View, Add };
    OpenMenu _openMenu = OpenMenu::None;

    // Window size
    int _winW=1000, _winH=700;

    // GLFW callbacks
    static void glfwMouseButtonCb(GLFWwindow* w, int button, int action, int mods);
    static void glfwCursorPosCb(GLFWwindow* w, double x, double y);
    static void glfwScrollCb(GLFWwindow* w, double xoff, double yoff);
    static void glfwKeyCb(GLFWwindow* w, int key, int scancode, int action, int mods);
    static void glfwCharCb(GLFWwindow* w, unsigned int codepoint);

    void onMouseButton(int button, int action, int mods);
    void onCursorPos(double x, double y);
    void onScroll(double xoff, double yoff);
    void onKey(int key, int scancode, int action, int mods);
    void onChar(unsigned int codepoint);

    // Helpers
    Vec2 screenToWorld(double sx, double sy) const;
    Vec2 worldToScreen(Vec2 wp) const;
    void updateProjection();
    void select(SelType t, int id);
    void deleteSelected();
    void saveDesign();
    void loadDesign();

    // UI helpers
    struct UIRect { double x,y,w,h; };
    bool pointInRect(double px,double py, const UIRect& r) const {
        return px>=r.x && px<=r.x+r.w && py>=r.y && py<=r.y+r.h;
    }
    bool uiButton(const UIRect& r, const std::string& label, bool highlighted=false);
    void uiLabel(double x,double y,double scale, const std::string& text, double cr=0.9,double cg=0.9,double cb=0.9);
    bool uiTextField(const UIRect& r, const std::string& label, const std::string& value, bool isActive, double labelScale=1.6);

    void startSimulation();
    void startPopulationSimulation();
    void stopSimulation();
    void resetSimulation();
    void stepPopulationSim(double dt);

    void handleCanvasClick(Vec2 worldPos, int mods);
    void handleMarqueeEnd();
    void updateDrag(Vec2 worldPos);
    void deleteSelectedMulti();
    bool isPartMultiSelected(int id) const;
    void clearMultiSelection();
    void setSelectionFromMarquee(Vec2 startScreen, Vec2 endScreen);

    // Rendering
    void render();
    void renderWorld();
    void renderUI();
    void renderMenuBar();
    void renderToolbar();
    void renderPropertiesPanel();
    void renderStatusBar();
    void renderFileDialog();

    // Properties panel helpers
    void addPropertyRow(const std::string& fieldName, const std::string& label, double value, double& outRef, double y, bool isPartField);
    void addPropertyRowVec(const std::string& fieldName, const std::string& label, Vec2 value, Vec2& outRef, double y);
    void applyEditBuffer();
    void beginEditField(const std::string& fieldName, const std::string& currentValue, int partId);

    // Ground helpers - now delegates to runner
    void ensureGround();
};

} // namespace mech
