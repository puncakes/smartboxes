#include "editor/editor.h"
#include "editor/ui_text.h"
#include "physics.h"
#include <GLFW/glfw3.h>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace mech {

namespace {
// Recompute a joint's local anchors from its world anchor and the two body parts.
inline void refreshJointLocals(DesignJoint& j, const DesignPart* a, const DesignPart* b) {
    if (!a || !b) return;
    j.localAnchorA = toLocalSpace(j.anchor - a->pos, a->angle);
    j.localAnchorB = toLocalSpace(j.anchor - b->pos, b->angle);
    j.hasLocalAnchors = true;
}
} // namespace


// Base layout constants (before UI scaling) - kept for reference, actual values from Editor::topBarH() etc.
// Base: topBarH()=28, toolBarH()=30, statusH()=22, rightPanelW()=270 at 1000x700

Editor::~Editor() { shutdown(); }

void Editor::glfwMouseButtonCb(GLFWwindow* w, int button, int action, int mods){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onMouseButton(button, action, mods);
}
void Editor::glfwCursorPosCb(GLFWwindow* w, double x, double y){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onCursorPos(x,y);
}
void Editor::glfwScrollCb(GLFWwindow* w, double xoff, double yoff){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onScroll(xoff,yoff);
}
void Editor::glfwKeyCb(GLFWwindow* w, int key, int scancode, int action, int mods){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onKey(key,scancode,action,mods);
}
void Editor::glfwCharCb(GLFWwindow* w, unsigned int cp){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onChar(cp);
}

bool Editor::init(int width, int height, const char* title){
    _winW = width; _winH = height;
    if (!_renderer.init(width,height,title)){
        std::cerr<<"Editor: renderer init failed\n";
        return false;
    }
    glfwSetWindowUserPointer(_renderer.window(), this);
    glfwSetMouseButtonCallback(_renderer.window(), glfwMouseButtonCb);
    glfwSetCursorPosCallback(_renderer.window(), glfwCursorPosCb);
    glfwSetScrollCallback(_renderer.window(), glfwScrollCb);
    glfwSetKeyCallback(_renderer.window(), glfwKeyCb);
    glfwSetCharCallback(_renderer.window(), glfwCharCb);

    _design.buildDefault();
    _filename = "robot.json";
    _filenameEditBuf = _filename;

    _camX = 0; _camY = 1.2; _camHalfH = 7.0;
    updateUIScale();
    updateProjection();

    // sim world setup (ground only, bodies added on startSimulation)
    _simWorld.gravity = _design.gravity;
    _simWorld.timeStep = 1.0/60.0;
    ensureGround();

    // init sim params from design
    _simParams.gravityY = _design.gravity.y;
    _simParams.timeStep = _simWorld.timeStep;

    std::cout<<"Robot Editor initialized. Controls:\n";
    std::cout<<"  Left click: select / place part\n";
    std::cout<<"  Drag: move part or joint anchor\n";
    std::cout<<"  Right drag: pan camera, Scroll: zoom\n";
    std::cout<<"  Delete: remove selected\n";
    std::cout<<"  SPACE: start/stop simulation, R: reset\n";
    std::cout<<"  Ctrl+S / Ctrl+O: save/load dialog\n";
    return true;
}
void Editor::shutdown(){
    // renderer shutdown handled by its destructor; avoid double free
    if (_renderer.window()){
        glfwSetWindowUserPointer(_renderer.window(), nullptr);
        _renderer.shutdown();
    }
}

void Editor::ensureGround(){
    // clear any existing dynamic but keep ground check
    bool hasGround=false;
    for (auto& b: _simWorld.bodies) if (b->isStatic) { hasGround=true; break; }
    if (!hasGround){
        auto ground = std::make_unique<Body>(0.0);
        ground->shape = Body::Box;
        ground->width = 40.0; ground->height = 1.0;
        ground->position = Vec2(0.0,-0.6);
        ground->isStatic = true;
        ground->friction = 0.95;
        ground->restitution = 0.0;
        _simWorld.addBody(std::move(ground));
    }
}

void Editor::updateUIScale(){
    // Layout is now percentage-based, so UI geometry does not depend on _uiScale.
    // _uiScale is retained only for font/text scaling.
    const double baseH = 700.0;
    double s = _winH / baseH;
    if (_renderer.window()){
        float csx=1.0f, csy=1.0f;
        glfwGetWindowContentScale(_renderer.window(), &csx, &csy);
        _dpiScaleX = csx; _dpiScaleY = csy;
        double dpiBoost = std::clamp(((double)csx + (double)csy)*0.5, 1.0, 1.35);
        s *= dpiBoost;
    }
    _uiScale = std::clamp(s, 0.65, 2.0);
}

void Editor::updateProjection(){
    // compute projection for full window (used as fallback) and store
    // actual canvas projection computed in renderWorld()
    // Keep _proj* as camera-centered for picking if not in subviewport? We'll compute on fly.
    // Just update stored left/right based on current cam
    // Use full window aspect for default
    double aspect = (_winH>0) ? (double)_winW/(double)_winH : 1.0;
    double halfW = _camHalfH * aspect;
    _projLeft = _camX - halfW;
    _projRight = _camX + halfW;
    _projBottom = _camY - _camHalfH;
    _projTop = _camY + _camHalfH;
    // also push to renderer for future beginFrame
    // not calling setProjection here because render will do it
}

Vec2 Editor::screenToWorld(double sx,double sy) const {
    // sx,sy are GLFW window coords top-left origin
    // canvas rect (scaled)
    double canvasX = 0;
    double canvasY = statusH();
    double canvasW = _winW - rightPanelW();
    double canvasH = _winH - topBarH() - toolBarH() - statusH();
    if (canvasW<1) canvasW=1;
    if (canvasH<1) canvasH=1;
    double canvasAspect = canvasW / canvasH;
    double halfW = _camHalfH * canvasAspect;
    double left = _camX - halfW;
    double right = _camX + halfW;
    double bottom = _camY - _camHalfH;
    double top = _camY + _camHalfH;

    // map sx to canvas local and then to world, regardless of whether point is inside canvas
    // Clamp to canvas for picking
    double px = sx - canvasX;
    double py = (_winH - sy) - canvasY; // flip to bottom-left and subtract canvasY
    // normalize 0..1
    double nx = px / canvasW;
    double ny = py / canvasH;
    double wx = left + nx * (right-left);
    double wy = bottom + ny * (top-bottom);
    return Vec2(wx,wy);
}

void Editor::select(SelType t, int id){
    _selType = t; _selId = id;
    if (t != SelType::MultiPart) {
        _multiSelectedIds.clear();
        _dragStartMultiPos.clear();
    }
    _editingField = false;
}
void Editor::deleteSelected(){
    if (_simulating) return;
    if (_selType==SelType::Part){
        _design.removePart(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::Joint){
        _design.removeJoint(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::Thruster){
        _design.removeThruster(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::MultiPart){
        deleteSelectedMulti();
    }
}
void Editor::deleteSelectedMulti(){
    if (_simulating || _multiSelectedIds.empty()) return;
    for (int id : _multiSelectedIds) {
        _design.removePart(id);
    }
    clearMultiSelection();
    select(SelType::None,-1);
}
bool Editor::isPartMultiSelected(int id) const {
    return std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), id) != _multiSelectedIds.end();
}
void Editor::clearMultiSelection(){
    _multiSelectedIds.clear();
    _dragStartMultiPos.clear();
}
void Editor::setSelectionFromMarquee(Vec2 startScreen, Vec2 endScreen){
    double x1 = std::min(startScreen.x, endScreen.x);
    double x2 = std::max(startScreen.x, endScreen.x);
    double y1 = std::min(startScreen.y, endScreen.y);
    double y2 = std::max(startScreen.y, endScreen.y);
    if (std::abs(x2-x1) < 6 && std::abs(y2-y1) < 6) {
        return;
    }
    Vec2 w1 = screenToWorld(x1, y1);
    Vec2 w2 = screenToWorld(x2, y2);
    double minX = std::min(w1.x, w2.x), maxX = std::max(w1.x, w2.x);
    double minY = std::min(w1.y, w2.y), maxY = std::max(w1.y, w2.y);
    _multiSelectedIds.clear();
    for (auto& p : _design.parts){
        bool inside = false;
        if (p.shape == DesignPart::Box){
            double hw = p.width*0.5, hh = p.height*0.5;
            double c = std::cos(p.angle), s = std::sin(p.angle);
            Vec2 corners[4] = { Vec2(-hw,-hh), Vec2(hw,-hh), Vec2(hw,hh), Vec2(-hw,hh) };
            for (auto& co : corners){
                Vec2 wc(p.pos.x + co.x*c - co.y*s, p.pos.y + co.x*s + co.y*c);
                if (wc.x >= minX && wc.x <= maxX && wc.y >= minY && wc.y <= maxY) { inside = true; break; }
            }
            if (!inside && p.pos.x >= minX && p.pos.x <= maxX && p.pos.y >= minY && p.pos.y <= maxY) inside = true;
        } else {
            if (p.pos.x + p.radius >= minX && p.pos.x - p.radius <= maxX && p.pos.y + p.radius >= minY && p.pos.y - p.radius <= maxY) {
                if (p.pos.x >= minX && p.pos.x <= maxX && p.pos.y >= minY && p.pos.y <= maxY) inside = true;
                else {
                    double cx = std::clamp(p.pos.x, minX, maxX);
                    double cy = std::clamp(p.pos.y, minY, maxY);
                    double dx = p.pos.x - cx, dy = p.pos.y - cy;
                    if (std::sqrt(dx*dx+dy*dy) <= p.radius) inside = true;
                }
            }
        }
        if (inside) _multiSelectedIds.push_back(p.id);
    }
    if (!_multiSelectedIds.empty()){
        _selType = SelType::MultiPart;
        _selId = -1;
    } else {
        select(SelType::None,-1);
    }
}
void Editor::handleMarqueeEnd(){
    setSelectionFromMarquee(_selectStartScreen, _selectEndScreen);
}
void Editor::saveDesign(){
    if (_design.saveToFile(_filename)){
        std::cout<<"Saved design to "<<_filename<<"\n";
    } else {
        std::cerr<<"Failed to save "<<_filename<<"\n";
    }
    _showSaveDialog=false;
    _editingFilename=false;
}
void Editor::loadDesign(){
    if (_design.loadFromFile(_filename)){
        std::cout<<"Loaded design from "<<_filename<<"\n";
        select(SelType::None,-1);
        // sync gravity to sim world
        _simWorld.gravity = _design.gravity;
    } else {
        std::cerr<<"Failed to load "<<_filename<<"\n";
    }
    _showLoadDialog=false;
    _editingFilename=false;
}

void Editor::startSimulation(){
    if (_simulating) return;
    _simulating = true;
    _simPopulationMode = false;
    _simTime = 0;
    _simGenTime = 0;
    _simGeneration = 0;
    _simRobots.clear();
    // rebuild sim world
    _simWorld.clearDynamic();
    ensureGround();
    // ensure design gravity and timestep from params (keeps edits in sync)
    _simWorld.gravity = _design.gravity;
    _simWorld.timeStep = _simParams.timeStep;

    int inputCount = _design.inputCountNeeded();
    int outputCount = _design.outputCountNeeded();
    if (inputCount<4) inputCount=4;
    if (outputCount<1) outputCount=1;
    // Use a simple single robot with a random-initialized network (but we will drive it with sine for demo)
    // Alternatively we can create a neat genome and use its outputs with a sine-modulated bias
    _simRobot = std::make_unique<Robot>(inputCount, outputCount);
    // optional: randomize network to show varied behavior; but for deterministic demo keep small random
    // Leave network as initialized (small random weights) – it will produce some motion
    // Instead, we will override with procedural sine in the update loop if network outputs are near zero
    _simRobot->buildFromDesignOffset(_simWorld, _design, Vec2(0,0), 0);
    std::cout<<"Simulation started with "<<_design.parts.size()<<" parts, "<<_design.joints.size()<<" joints, "<<_design.thrusters.size()<<" thrusters.\n";
}
void Editor::startPopulationSimulation(){
    if (_simulating) return;
    _simulating = true;
    _simPopulationMode = true;
    _simTime = 0; _simGenTime = 0; _simGeneration = 0;
    _simWorld.clearDynamic();
    ensureGround();
    _simWorld.gravity = Vec2(0, _simParams.gravityY);
    _simWorld.timeStep = _simParams.timeStep;
    int inputCount = _design.inputCountNeeded();
    int outputCount = _design.outputCountNeeded();
    if (inputCount<4) inputCount=4;
    if (outputCount<1) outputCount=1;
    NEATGenome seed(inputCount, outputCount);
    GeneticAlgorithmParams params;
    params.populationSize = _simParams.population;
    params.mutationChance = _simParams.mutationChance;
    params.percentBreeding = _simParams.percentBreeding;
    params.breedingPoolPercentage = _simParams.breedingPoolPct;
    params.elitism = _simParams.elitism;
    _simGA.initialize(seed, params);
    _simRobots.clear();
    for (int i=0;i<_simParams.population;i++){
        Robot r(inputCount, outputCount);
        r.network() = _simGA.genomes()[i];
        r.buildFromDesignOffset(_simWorld, _design, Vec2(0,1), i);
        _simRobots.push_back(std::move(r));
    }
    std::cout<<"Population simulation started: pop="<<_simParams.population<<" inputs="<<inputCount<<" outputs="<<outputCount<<"\n";
}
void Editor::stepPopulationSim(double dt){
    _simTime += dt;
    _simGenTime += dt;
    if (_simGenTime < _simParams.duration) {
        for (auto& robot : _simRobots){
            auto inputs = robot.getInputs();
            auto outputs = robot.network().compute(inputs);
            robot.applyOutputs(outputs);
            robot.updateScore();
        }
        _simWorld.step();
    } else {
        for (auto& r : _simRobots) r.finalizeScore();
        auto& gList = _simGA.genomes();
        for (int i=0;i<(int)_simRobots.size() && i<(int)gList.size(); i++) gList[i].setFitness(_simRobots[i].fitness());
        _simGA.nextGeneration();
        _simWorld.clearDynamic();
        ensureGround();
        _simRobots.clear();
        int inputCount = _design.inputCountNeeded();
        int outputCount = _design.outputCountNeeded();
        if (inputCount<4) inputCount=4;
        if (outputCount<1) outputCount=1;
        for (int i=0;i<_simParams.population;i++){
            Robot r(inputCount, outputCount);
            if (i < (int)_simGA.genomes().size()) r.network() = _simGA.genomes()[i];
            r.buildFromDesignOffset(_simWorld, _design, Vec2(0,1), i);
            _simRobots.push_back(std::move(r));
        }
        _simGenTime = 0;
        _simGeneration++;
        std::cout<<"Generation "<<_simGeneration<<" best fitness "<<(_simGA.bestGenome()? _simGA.bestGenome()->fitness : 0)<<"\n";
        if (_simParams.generations>0 && _simGeneration >= _simParams.generations){
            std::cout<<"Reached max generations ("<<_simParams.generations<<"), stopping.\n";
            stopSimulation();
        }
    }
}
void Editor::stopSimulation(){
    if (!_simulating) return;
    _simulating = false;
    _simPopulationMode = false;
    _simWorld.clearDynamic();
    ensureGround();
    _simRobot.reset();
    _simRobots.clear();
    _simGenTime = 0;
    std::cout<<"Simulation stopped, back to editing.\n";
}
void Editor::resetSimulation(){
    if (_simulating){
        bool wasPop = _simPopulationMode;
        stopSimulation();
        if (wasPop) startPopulationSimulation(); else startSimulation();
    }
}

// Input handling

void Editor::onMouseButton(int button, int action, int mods){
    double mx,my;
    glfwGetCursorPos(_renderer.window(), &mx,&my);
    double uiY = _winH - my; // bottom-left

    bool isPress = (action==GLFW_PRESS);

    // Update window size cache (in case resized)
    int w,h;
    glfwGetWindowSize(_renderer.window(), &w,&h);
    _winW=w; _winH=h;

    // File dialog modal takes priority
    if (_showSaveDialog || _showLoadDialog){
        if (isPress && button==GLFW_MOUSE_BUTTON_LEFT){
            // dialog geometry must match renderFileDialog() exactly
            double dw=wPct(440), dh=hPct(190);
            double dx = (_winW - dw)*0.5;
            double dy = (_winH - dh)*0.5;
            UIRect field{dx+wPct(14), dy+dh-hPct(80), dw-wPct(28), hPct(24)};
            UIRect dialogRect{dx, dy, dw, dh};
            UIRect okBtn{dx+dw-wPct(220), dy+hPct(18), wPct(90), hPct(28)};
            UIRect cancelBtn{dx+dw-wPct(110), dy+hPct(18), wPct(90), hPct(28)};
            if (pointInRect(mx, uiY, field)){
                _editingField=false; _editBuffer.clear();
                if (!_editingFilename){
                    _filenameEditBuf = _filename;
                }
                _editingFilename = true;
                return;
            }
            if (pointInRect(mx, uiY, okBtn)){
                if (_editingFilename){
                    _filename = _filenameEditBuf;
                }
                if (_showSaveDialog) saveDesign();
                else loadDesign();
                return;
            }
            if (pointInRect(mx, uiY, cancelBtn)){
                _showSaveDialog=false; _showLoadDialog=false; _editingFilename=false;
                return;
            }
            // Click inside dialog background - blur text field
            if (pointInRect(mx, uiY, dialogRect)){
                _editingFilename = false;
                return;
            }
            // Click on dimmed background outside dialog - keep modal (consume click)
            return;
        }
        // Consume all mouse button events while modal is open (including release)
        return;
    }

    // Determine UI regions
    double topBarY0 = _winH - topBarH();
    double toolBarY0 = _winH - topBarH() - toolBarH();
    double rightPanelX0 = _winW - rightPanelW();
    // double canvasX0=0, canvasY0=statusH(), canvasX1=rightPanelX0, canvasY1=toolBarY0;

    // Check top bar menu clicks
    if (isPress && button==GLFW_MOUSE_BUTTON_LEFT && my < topBarH()){
        // menu bar is at top: y' measured from top
        // buttons - percentage based
        double x = wPct(8);
        UIRect fileR{x, topBarY0, wPct(40), topBarH()-hPct(4)};
        x+=wPct(46);
        UIRect editR{x, topBarY0, wPct(40), topBarH()-hPct(4)};
        x+=wPct(46);
        UIRect simR{x, topBarY0, wPct(65), topBarH()-hPct(4)};
        x+=wPct(71);
        UIRect viewR{x, topBarY0, wPct(40), topBarH()-hPct(4)};
        if (pointInRect(mx,uiY,fileR)){
            _openMenu = (_openMenu==OpenMenu::File? OpenMenu::None : OpenMenu::File);
            return;
        }
        if (pointInRect(mx,uiY,editR)){
            _openMenu = (_openMenu==OpenMenu::Edit? OpenMenu::None : OpenMenu::Edit);
            return;
        }
        if (pointInRect(mx,uiY,simR)){
            _openMenu = (_openMenu==OpenMenu::Simulate? OpenMenu::None : OpenMenu::Simulate);
            return;
        }
        if (pointInRect(mx,uiY,viewR)){
            _openMenu = (_openMenu==OpenMenu::View? OpenMenu::None : OpenMenu::View);
            return;
        }
        _openMenu = OpenMenu::None;
    }

    // If a menu is open, handle dropdown clicks
    if (_openMenu!=OpenMenu::None && isPress && button==GLFW_MOUSE_BUTTON_LEFT){
        // dropdown geometry: below the button - percentage based
        double dropX=0, dropY=0, dropW = wPct(160);
        int nItems=0;
        if (_openMenu==OpenMenu::File) {dropX=wPct(8); nItems=5;}
        if (_openMenu==OpenMenu::Edit) {dropX=wPct(54); nItems=6;}
        if (_openMenu==OpenMenu::Simulate){dropX=wPct(100); nItems=4;}
        if (_openMenu==OpenMenu::View){dropX=wPct(171); nItems=4;}
        dropY = toolBarY0 - nItems*hPct(22);
        UIRect drop{dropX, dropY, dropW, (double)nItems*hPct(22)};
        if (pointInRect(mx,uiY,drop)){
            // determine item index (0 top)
            int idx = (int)((dropY + drop.h - uiY) / hPct(22));
            if (idx<0) idx=0; if (idx>=nItems) idx=nItems-1;
            // dispatch
            if (_openMenu==OpenMenu::File){
                if (idx==0){ // New
                    _design.buildDefault(); select(SelType::None,-1);
                } else if (idx==1){ _editingField=false; _editBuffer.clear(); _showSaveDialog=true; _filenameEditBuf=_filename; _editingFilename=false; }
                else if (idx==2){ _editingField=false; _editBuffer.clear(); _showLoadDialog=true; _filenameEditBuf=_filename; _editingFilename=false; }
                else if (idx==3){ saveDesign(); }
                else if (idx==4){ loadDesign(); }
            } else if (_openMenu==OpenMenu::Edit){
                if (idx==0){ _tool=Tool::Select; }
                else if (idx==1){ _tool=Tool::AddBox; }
                else if (idx==2){ _tool=Tool::AddCircle; }
                else if (idx==3){ _tool=Tool::AddJoint; _jointFirstBody=-1; }
                else if (idx==4){ _tool=Tool::AddThruster; }
                else if (idx==5){ deleteSelected();}
            } else if (_openMenu==OpenMenu::Simulate){
                if (idx==0){ if (!_simulating) { if (_simParams.useEvolution) startPopulationSimulation(); else startSimulation(); } else stopSimulation();}
                else if (idx==1){ resetSimulation();}
                else if (idx==2){ _design.gravity = Vec2(0,-9.81); _simWorld.gravity=_design.gravity; _simParams.gravityY=-9.81; }
                else if (idx==3){ _design.gravity = Vec2(0,-3.0); _simWorld.gravity=_design.gravity; _simParams.gravityY=-3.0; }
            } else if (_openMenu==OpenMenu::View){
                if (idx==0){ _camX=0; _camY=1.2; _camHalfH=7; updateProjection();}
                else if (idx==1){ _camHalfH*=0.85; if (_camHalfH<1) _camHalfH=1; updateProjection();}
                else if (idx==2){ _camHalfH*=1.18; if (_camHalfH>25) _camHalfH=25; updateProjection();}
                else if (idx==3){ /* top view placeholder */ }
            }
            _openMenu=OpenMenu::None;
            return;
        } else {
            // click outside dropdown closes it but may be on other UI
            // allow falling through to other handlers, but first close menu
            _openMenu=OpenMenu::None;
            // continue to other checks (don't return)
        }
    } else if (!isPress){
        // on release, we still may need to close menu if clicked elsewhere – already handled on press
    }

    // Toolbar clicks
    if (my < topBarH()+toolBarH() && my >= topBarH()){
        if (isPress && button==GLFW_MOUSE_BUTTON_LEFT){
            double x=wPct(8);
            UIRect selectR{x, toolBarY0+hPct(2), wPct(55), toolBarH()-hPct(6)}; x+=wPct(60);
            UIRect boxR{x, toolBarY0+hPct(2), wPct(55), toolBarH()-hPct(6)}; x+=wPct(60);
            UIRect circleR{x, toolBarY0+hPct(2), wPct(55), toolBarH()-hPct(6)}; x+=wPct(60);
            UIRect jointR{x, toolBarY0+hPct(2), wPct(55), toolBarH()-hPct(6)}; x+=wPct(60);
            UIRect thrusterR{x, toolBarY0+hPct(2), wPct(68), toolBarH()-hPct(6)}; x+=wPct(73);
            UIRect delR{x, toolBarY0+hPct(2), wPct(55), toolBarH()-hPct(6)}; x+=wPct(60);
            UIRect saveR{x, toolBarY0+hPct(2), wPct(45), toolBarH()-hPct(6)}; x+=wPct(50);
            UIRect loadR{x, toolBarY0+hPct(2), wPct(45), toolBarH()-hPct(6)}; x+=wPct(50);
            UIRect runR{x, toolBarY0+hPct(2), wPct(70), toolBarH()-hPct(6)};
            if (pointInRect(mx,uiY,selectR)) { _tool=Tool::Select; return; }
            if (pointInRect(mx,uiY,boxR)) { _tool=Tool::AddBox; return; }
            if (pointInRect(mx,uiY,circleR)) { _tool=Tool::AddCircle; return; }
            if (pointInRect(mx,uiY,jointR)) { _tool=Tool::AddJoint; _jointFirstBody=-1; return; }
            if (pointInRect(mx,uiY,thrusterR)) { _tool=Tool::AddThruster; return; }
            if (pointInRect(mx,uiY,delR)) { deleteSelected(); return; }
            if (pointInRect(mx,uiY,saveR)) { _editingField=false; _editBuffer.clear(); _showSaveDialog=true; _filenameEditBuf=_filename; _editingFilename=false; return; }
            if (pointInRect(mx,uiY,loadR)) { _editingField=false; _editBuffer.clear(); _showLoadDialog=true; _filenameEditBuf=_filename; _editingFilename=false; return; }
            if (pointInRect(mx,uiY,runR)) {
                if (!_simulating) {
                    if (_simParams.useEvolution) startPopulationSimulation(); else startSimulation();
                } else stopSimulation();
                return;
            }
        }
        // if not handled, still consume toolbar area (don't pass to canvas)
        if (my < topBarH()+toolBarH()) {
            // clicks in toolbar should not affect canvas
            // but we already handled buttons; if click empty space, ignore
            if (isPress) return;
        }
    }

    // Right panel clicks (properties)
    if (mx >= rightPanelX0){
        if (isPress && button==GLFW_MOUSE_BUTTON_LEFT){
            // Hit testing must exactly mirror renderPropertiesPanel() geometry.
            // During simulation there are no editable fields in the right panel.
            if (_simulating){
                return;
            }
            double px = rightPanelX0; // _winW - rightPanelW()
            double pyTop = _winH - topBarH() - toolBarH(); // == toolBarY0
            // curY tracks the Y of the current label row in renderPropertiesPanel
            double curY = pyTop - hPct(26); // "Properties" header Y
            curY -= hPct(6); // line gap
            // line at curY
            curY -= hPct(18); // after header

            auto fieldRect = [&](double labelY)->UIRect{
                return UIRect{px+wPct(100), labelY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            };
            auto checkFieldAt = [&](double labelY, const std::string& fieldName, const std::string& curVal, int partId)->bool{
                UIRect fr = fieldRect(labelY);
                if (pointInRect(mx, uiY, fr)){
                    beginEditField(fieldName, curVal, partId);
                    return true;
                }
                return false;
            };

            if (_selType==SelType::None){
                // Robot name row (not editable, just vertical space)
                curY -= hPct(18);
                // Gravity Y
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<_design.gravity.y;
                    if (checkFieldAt(curY, "gravityY", oss.str(), -1)) return;
                }
                curY -= hPct(22);
                // File: label (not interactive)
                curY -= hPct(20);
                // Body Parts header
                // drawUIRect at px+8, curY-4, w-16,16 and label at curY
                curY -= hPct(20);
                // Parts list: each row is UIRect{px+10, curY-2, w-20,16}
                for (size_t i=0;i<_design.parts.size();++i){
                    auto& p=_design.parts[i];
                    UIRect row{px+wPct(10), curY-hPct(2), rightPanelW()-wPct(20), hPct(16)};
                    if (pointInRect(mx, uiY, row)){
                        select(SelType::Part, p.id);
                        return;
                    }
                    curY -= hPct(18);
                    if (curY < statusH()+hPct(30)) break;
                }
                curY -= hPct(8);
                if (curY > statusH()+hPct(40)){
                    // Hinges header
                    curY -= hPct(20);
                    for (size_t i=0;i<_design.joints.size();++i){
                        auto& j=_design.joints[i];
                        UIRect row{px+wPct(10), curY-hPct(2), rightPanelW()-wPct(20), hPct(16)};
                        if (pointInRect(mx, uiY, row)){
                            select(SelType::Joint, j.id);
                            return;
                        }
                        curY -= hPct(18);
                        if (curY < statusH()+hPct(30)) break;
                    }
                    curY -= hPct(8);
                }
                if (curY > statusH()+hPct(40)){
                    // Thrusters header
                    curY -= hPct(20);
                    for (size_t i=0;i<_design.thrusters.size();++i){
                        auto& t=_design.thrusters[i];
                        UIRect row{px+wPct(10), curY-hPct(2), rightPanelW()-wPct(20), hPct(16)};
                        if (pointInRect(mx, uiY, row)){
                            select(SelType::Thruster, t.id);
                            return;
                        }
                        curY -= hPct(18);
                        if (curY < statusH()+hPct(30)) break;
                    }
                }
                curY -= hPct(4);
                // Simulation Params header at curY
                curY -= hPct(18);
                // Population
                {
                    std::ostringstream oss; oss<<_simParams.population;
                    if (checkFieldAt(curY, "simPop", oss.str(), -1)) return;
                }
                curY -= hPct(16);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<_simParams.duration;
                    if (checkFieldAt(curY, "simDuration", oss.str(), -1)) return;
                }
                curY -= hPct(16);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(3)<<_simParams.timeStep;
                    if (checkFieldAt(curY, "simTimeStep", oss.str(), -1)) return;
                }
                curY -= hPct(16);
                {
                    std::ostringstream oss; oss<<_simParams.generations;
                    if (checkFieldAt(curY, "simGenerations", oss.str(), -1)) return;
                }
                curY -= hPct(16);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<_simParams.mutationChance;
                    if (checkFieldAt(curY, "simMutation", oss.str(), -1)) return;
                }
                curY -= hPct(14);
                {
                    UIRect tog{px+wPct(12), curY-hPct(2), rightPanelW()-wPct(24), hPct(16)};
                    if (pointInRect(mx, uiY, tog)) { _simParams.useEvolution = !_simParams.useEvolution; return; }
                }
            } else if (_selType==SelType::Part){
                auto* p=_design.findPart(_selId);
                if (!p) return;
                // Breadcrumb Robot > Part at curY
                curY -= hPct(14);
                // Title id:name at curY
                curY -= hPct(18);
                // line at curY+8 (not interactive)
                // Shape row at curY
                {
                    UIRect tog{px+wPct(160), curY-hPct(2), wPct(50), hPct(14)};
                    if (pointInRect(mx, uiY, tog)){
                        if (p->shape==DesignPart::Box){
                            double r = std::max(p->width, p->height)*0.5;
                            p->shape = DesignPart::Circle;
                            p->radius = r;
                        } else {
                            p->shape = DesignPart::Box;
                            p->width = p->radius*2;
                            p->height = p->radius*2;
                        }
                        return;
                    }
                }
                curY -= hPct(18);
                // Transform header at curY
                curY -= hPct(10);
                // line at curY+6
                curY -= hPct(10);
                // Pos X at curY
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->pos.x;
                    if (checkFieldAt(curY, "partPosX", oss.str(), p->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->pos.y;
                    if (checkFieldAt(curY, "partPosY", oss.str(), p->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->angle;
                    if (checkFieldAt(curY, "partAngle", oss.str(), p->id)) return;
                }
                curY -= hPct(22);
                // Physics header at curY
                curY -= hPct(10);
                // line at curY+6
                curY -= hPct(10);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->mass;
                    if (checkFieldAt(curY, "partMass", oss.str(), p->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->friction;
                    if (checkFieldAt(curY, "partFriction", oss.str(), p->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->restitution;
                    if (checkFieldAt(curY, "partRestitution", oss.str(), p->id)) return;
                }
                curY -= hPct(22);
                // Size header at curY
                curY -= hPct(10);
                // line at curY+6
                curY -= hPct(10);
                if (p->shape==DesignPart::Box){
                    {
                        std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->width;
                        if (checkFieldAt(curY, "partWidth", oss.str(), p->id)) return;
                    }
                    curY -= hPct(18);
                    {
                        std::ostringstream oss2; oss2<<std::fixed<<std::setprecision(2)<<p->height;
                        if (checkFieldAt(curY, "partHeight", oss2.str(), p->id)) return;
                    }
                    curY -= hPct(18);
                } else {
                    {
                        std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->radius;
                        if (checkFieldAt(curY, "partRadius", oss.str(), p->id)) return;
                    }
                    curY -= hPct(18);
                }
                curY -= hPct(10);
                {
                    UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
                    if (pointInRect(mx, uiY, delR)){
                        deleteSelected();
                        return;
                    }
                }
            } else if (_selType==SelType::MultiPart){
                // Breadcrumb + title
                curY -= hPct(14); // "Robot > Multi-Select" at curY (was -50 -> -64)
                curY -= hPct(18); // "X parts selected" at -64 -> -82
                // line at curY+8, "Bulk edit:" at curY (-82)
                curY -= hPct(16); // after "Bulk edit:" -> -98
                {
                    if (checkFieldAt(curY, "multiMass", "", -1)) return;
                }
                curY -= hPct(16);
                {
                    if (checkFieldAt(curY, "multiFriction", "", -1)) return;
                }
                curY -= hPct(16);
                {
                    UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
                    if (pointInRect(mx, uiY, delR)) { deleteSelectedMulti(); return; }
                }
            } else if (_selType==SelType::Joint){
                auto* j=_design.findJoint(_selId);
                if (!j) return;
                curY -= hPct(14); // "Robot > Joint" at -50 -> -64
                curY -= hPct(18); // "Joint #id" at -64 -> -82
                // line at curY+8, "Connections" at curY (-82)
                curY -= hPct(14); // after "Connections" -> -96
                // Body A row (not editable)
                curY -= hPct(18); // -> -114
                // Body B row
                curY -= hPct(22); // -> -136 (extra gap before Anchor)
                // Anchor header at curY (-136)
                curY -= hPct(14); // -> -150
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<j->anchor.x;
                    if (checkFieldAt(curY, "jointAx", oss.str(), j->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<j->anchor.y;
                    if (checkFieldAt(curY, "jointAy", oss.str(), j->id)) return;
                }
                curY -= hPct(22);
                // Motor header at curY
                curY -= hPct(14);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<j->maxForce;
                    if (checkFieldAt(curY, "jointMaxForce", oss.str(), j->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<j->maxMotorSpeed;
                    if (checkFieldAt(curY, "jointMaxSpeed", oss.str(), j->id)) return;
                }
                curY -= hPct(18);
                {
                    UIRect t{px+wPct(100), curY-hPct(2), wPct(50), hPct(14)};
                    if (pointInRect(mx, uiY, t)){
                        j->motorEnabled = !j->motorEnabled;
                        return;
                    }
                }
                curY -= hPct(24);
                {
                    UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
                    if (pointInRect(mx, uiY, delR)){
                        deleteSelected();
                        return;
                    }
                }
            } else if (_selType==SelType::Thruster){
                auto* t=_design.findThruster(_selId);
                if (!t) return;
                curY -= hPct(14); // breadcrumb
                curY -= hPct(18); // title
                // line at curY+8
                // Body row at curY (-82)
                curY -= hPct(18); // -> -100
                // Offset (local) header at -100
                curY -= hPct(14); // -> -114
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localOffset.x;
                    if (checkFieldAt(curY, "thrusterOffX", oss.str(), t->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localOffset.y;
                    if (checkFieldAt(curY, "thrusterOffY", oss.str(), t->id)) return;
                }
                curY -= hPct(22);
                // Direction header at curY
                curY -= hPct(14);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localDirection.x;
                    if (checkFieldAt(curY, "thrusterDirX", oss.str(), t->id)) return;
                }
                curY -= hPct(18);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localDirection.y;
                    if (checkFieldAt(curY, "thrusterDirY", oss.str(), t->id)) return;
                }
                curY -= hPct(22);
                {
                    std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<t->maxForce;
                    if (checkFieldAt(curY, "thrusterMaxForce", oss.str(), t->id)) return;
                }
                curY -= hPct(22);
                // hint "Drag thruster..." at curY
                curY -= hPct(18);
                {
                    UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
                    if (pointInRect(mx, uiY, delR)){
                        deleteSelected();
                        return;
                    }
                }
            }
        }
        // clicks in right panel should not go to canvas
        return;
    }

    // Status bar clicks (not interactive)

    // Remaining area is canvas (or empty UI outside)
    bool inCanvas = (mx < rightPanelX0 && uiY >= statusH() && uiY <= toolBarY0);
    if (!inCanvas){
        // click outside interactive area closes edit
        if (isPress && _editingField) {
            // clicking elsewhere commits? keep editing only if clicked off field
            // We'll keep it active until Enter/Esc
        }
        return;
    }

    // Canvas interaction
    Vec2 worldPos = screenToWorld(mx, my);
    _lastWorldPos = worldPos;

    if (button==GLFW_MOUSE_BUTTON_LEFT){
        if (isPress){
            _leftDown = true;
            _draggingPart = false;
            if (_simulating){
                // in simulation, left click maybe push robot? ignore
                // but allow stop via SPACE, so ignore
                return;
            }
            bool wasEmptyClick = (_selType==SelType::None);
            handleCanvasClick(worldPos, mods);
            if (_tool==Tool::Select && _selType==SelType::None && wasEmptyClick) {
                _dragSelecting = true;
                _selectStartScreen = Vec2(mx, my);
                _selectEndScreen = Vec2(mx, my);
            }
            if (_selType==SelType::Part && _tool==Tool::Select){
                auto* p=_design.findPart(_selId);
                if (p && p->contains(worldPos)) {
                    _draggingPart = true;
                    _dragStartWorld = worldPos;
                    _dragStartPartPos = p->pos;
                }
            } else if (_selType==SelType::MultiPart && _tool==Tool::Select){
                bool onSelected = false;
                for (int pid : _multiSelectedIds){
                    auto* pp=_design.findPart(pid);
                    if (pp && pp->contains(worldPos)) { onSelected = true; break; }
                }
                if (onSelected) {
                    _draggingPart = true;
                    _dragStartWorld = worldPos;
                    _dragStartMultiPos.clear();
                    for (int pid : _multiSelectedIds){
                        auto* pp=_design.findPart(pid);
                        if (pp) _dragStartMultiPos[pid] = pp->pos;
                    }
                }
            } else if (_selType==SelType::Joint) {
                auto* j=_design.findJoint(_selId);
                if (j){
                    double dx=j->anchor.x - worldPos.x, dy=j->anchor.y - worldPos.y;
                    if (std::sqrt(dx*dx+dy*dy)<0.35){
                        _draggingPart = true;
                        _dragStartWorld = worldPos;
                        _dragStartPartPos = j->anchor;
                    }
                }
            } else if (_selType==SelType::Thruster){
                // thruster dragging: check if near thruster world pos
                auto* t=_design.findThruster(_selId);
                if (t){
                    auto* part=_design.findPart(t->body);
                    if (part){
                        double c=std::cos(part->angle), s=std::sin(part->angle);
                        Vec2 wOff(t->localOffset.x*c - t->localOffset.y*s, t->localOffset.x*s + t->localOffset.y*c);
                        Vec2 wPos = part->pos + wOff;
                        double dx=wPos.x-worldPos.x, dy=wPos.y-worldPos.y;
                        if (std::sqrt(dx*dx+dy*dy)<0.35){
                            _draggingPart=true;
                            _dragStartWorld=worldPos;
                            _dragStartPartPos=wPos; // store world anchor for now
                        }
                    }
                }
            }
        } else {
            if (_dragSelecting) {
                handleMarqueeEnd();
                _dragSelecting = false;
            }
            _leftDown=false;
            _draggingPart=false;
        }
    } else if (button==GLFW_MOUSE_BUTTON_RIGHT){
        if (isPress){
            _rightDown=true;
            _panStartScreen = Vec2(mx, my);
            _panStartCamX=_camX; _panStartCamY=_camY;
        } else {
            _rightDown=false;
        }
    } else if (button==GLFW_MOUSE_BUTTON_MIDDLE){
        // also pan
        if (isPress){ _rightDown=true; _panStartScreen=Vec2(mx,my); _panStartCamX=_camX; _panStartCamY=_camY; }
        else _rightDown=false;
    }
}

void Editor::handleCanvasClick(Vec2 worldPos, int mods){
    bool shift = (mods & GLFW_MOD_SHIFT);
    bool ctrl = (mods & GLFW_MOD_CONTROL);
    (void)ctrl;
    if (_tool==Tool::Select){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid!=-1){
            if (shift) {
                if (_selType == SelType::MultiPart) {
                    auto it = std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), pid);
                    if (it != _multiSelectedIds.end()) _multiSelectedIds.erase(it);
                    else _multiSelectedIds.push_back(pid);
                    if (_multiSelectedIds.empty()) select(SelType::None,-1);
                    else if (_multiSelectedIds.size()==1) select(SelType::Part, _multiSelectedIds[0]);
                    else { _selType = SelType::MultiPart; _selId=-1; }
                } else if (_selType==SelType::Part && _selId==pid) {
                } else if (_selType==SelType::Part) {
                    _multiSelectedIds.clear();
                    _multiSelectedIds.push_back(_selId);
                    _multiSelectedIds.push_back(pid);
                    _selType = SelType::MultiPart;
                    _selId=-1;
                } else {
                    _multiSelectedIds.clear();
                    _multiSelectedIds.push_back(pid);
                    if (_multiSelectedIds.size()==1) select(SelType::Part, pid);
                }
            } else {
                select(SelType::Part, pid);
            }
            return;
        }
        int jid = _design.pickJoint(worldPos, 0.3);
        if (jid!=-1){
            select(SelType::Joint, jid);
            return;
        }
        int tid = _design.pickThruster(worldPos, 0.35);
        if (tid!=-1){
            select(SelType::Thruster, tid);
            return;
        }
        if (!shift) select(SelType::None,-1);

    } else if (_tool==Tool::AddBox){
        int id = _design.addBox(worldPos, 0.6, 0.4, 1.0);
        select(SelType::Part, id);
        _tool=Tool::Select;
    } else if (_tool==Tool::AddCircle){
        int id = _design.addCircle(worldPos, 0.4, 0.8);
        select(SelType::Part, id);
        _tool=Tool::Select;
    } else if (_tool==Tool::AddJoint){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1){
            if (_jointFirstBody!=-1){
            }
            return;
        }
        if (_jointFirstBody==-1){
            _jointFirstBody = pid;
            std::cout<<"Joint tool: selected first body "<<pid<<", click second body.\n";
        } else {
            int second = pid;
            if (second!=_jointFirstBody){
                auto* a=_design.findPart(_jointFirstBody);
                auto* b=_design.findPart(second);
                Vec2 anchor = worldPos;
                if (!a || !b) anchor = worldPos;
                else {
                    double d1 = (anchor - a->pos).length();
                    double d2 = (anchor - b->pos).length();
                    if (d1>3 && d2>3) anchor = (a->pos + b->pos)*0.5;
                }
                int jid = _design.addJoint(_jointFirstBody, second, anchor);
                if (jid!=-1){
                    std::cout<<"Created joint "<<jid<<" between "<<_jointFirstBody<<" and "<<second<<"\n";
                    select(SelType::Joint, jid);
                }
            }
            _jointFirstBody=-1;
            _tool=Tool::Select;
        }
    } else if (_tool==Tool::AddThruster){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        auto* part=_design.findPart(pid);
        if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        Vec2 dir(0,1);
        int tid = _design.addThruster(pid, local, dir);
        if (tid!=-1){
            select(SelType::Thruster, tid);
            std::cout<<"Added thruster "<<tid<<" to body "<<pid<<"\n";
        }
        _tool=Tool::Select;
    }
}

void Editor::onCursorPos(double x,double y){
    int w,h;
    glfwGetWindowSize(_renderer.window(), &w,&h);
    _winW=w; _winH=h;

    Vec2 worldPos = screenToWorld(x,y);
    _lastWorldPos = worldPos;

    // panning
    if (_rightDown){
        double dx = x - _panStartScreen.x;
        double dy = y - _panStartScreen.y;
        // translate pixel delta to world delta
        double canvasW = _winW - rightPanelW();
        double canvasH = _winH - topBarH() - toolBarH() - statusH();
        if (canvasW<1) canvasW=1;
        if (canvasH<1) canvasH=1;
        double canvasAspect = canvasW/canvasH;
        double halfW = _camHalfH * canvasAspect;
        double worldPerPixelX = (halfW*2)/canvasW;
        double worldPerPixelY = (_camHalfH*2)/canvasH;
        _camX = _panStartCamX - dx * worldPerPixelX;
        _camY = _panStartCamY + dy * worldPerPixelY; // y inverted (screen down is world down? Actually dragging right should pan: moving mouse right while panning should move cam right? Let's test mentally: dx positive (mouse right) => camX should decrease? But we set -dx makes cam move opposite to drag, which feels natural (grab and drag world). So panStartCamX - dx*scale => mouse right drags world right, cam moves left? Wait. We'll keep as is and tune.)
        updateProjection();
        return;
    }
    if (_dragSelecting && _leftDown) {
        _selectEndScreen = Vec2(x, y);
        return;
    }
    if (_leftDown && _draggingPart && !_simulating){
        updateDrag(worldPos);
    }
}

void Editor::updateDrag(Vec2 worldPos){
    Vec2 delta = worldPos - _dragStartWorld;
    if (_selType==SelType::MultiPart){
        for (int pid : _multiSelectedIds){
            auto* pp=_design.findPart(pid);
            if (!pp) continue;
            auto it = _dragStartMultiPos.find(pid);
            if (it==_dragStartMultiPos.end()) continue;
            Vec2 newPos = it->second + delta;
            Vec2 moveDelta = newPos - pp->pos;
            pp->pos = newPos;
            for (auto& j: _design.joints){
                if (j.bodyA==pp->id || j.bodyB==pp->id){
                    j.anchor += moveDelta;
                    refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
                }
            }
        }
        return;
    }
    if (_selType==SelType::Part){
        auto* p=_design.findPart(_selId);
        if (!p) return;
        Vec2 newPos = _dragStartPartPos + delta;
        Vec2 moveDelta = newPos - p->pos;
        p->pos = newPos;
        for (auto& j: _design.joints){
            if (j.bodyA==p->id || j.bodyB==p->id){
                j.anchor += moveDelta;
                refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
            }
        }
    } else if (_selType==SelType::Joint){
        auto* j=_design.findJoint(_selId);
        if (!j) return;
        Vec2 newAnchor = _dragStartPartPos + delta;
        j->anchor = newAnchor;
        refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
    } else if (_selType==SelType::Thruster){
        auto* t=_design.findThruster(_selId);
        if (!t) return;
        auto* part=_design.findPart(t->body);
        if (!part) return;
        // dragging thruster world pos -> recompute local offset
        Vec2 newWorldPos = _dragStartPartPos + delta;
        t->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    }
}

void Editor::onScroll(double xoff, double yoff){
    (void)xoff;
    double factor = (yoff>0)? 0.92 : 1.08;
    _camHalfH *= factor;
    if (_camHalfH<1.0) _camHalfH=1.0;
    if (_camHalfH>30.0) _camHalfH=30.0;
    updateProjection();
}

void Editor::onKey(int key, int scancode, int action, int mods){
    (void)scancode;
    if (action!=GLFW_PRESS && action!=GLFW_REPEAT) return;
    // Dialog modals have absolute priority: background panel field must not receive input
    if (_showSaveDialog || _showLoadDialog){
        if (key==GLFW_KEY_ENTER || key==GLFW_KEY_KP_ENTER){
            if (_editingFilename){
                _filename = _filenameEditBuf;
                _editingFilename=false;
                if (_showSaveDialog) saveDesign();
                else if (_showLoadDialog) loadDesign();
            } else {
                // Allow Enter to confirm even when field not focused (save/load with current name)
                if (_showSaveDialog) saveDesign();
                else if (_showLoadDialog) loadDesign();
            }
            return;
        } else if (key==GLFW_KEY_ESCAPE){
            _editingField=false;
            _editingFilename=false;
            _editBuffer.clear();
            _showSaveDialog=false;
            _showLoadDialog=false;
            return;
        } else if (key==GLFW_KEY_BACKSPACE){
            if (_editingFilename && !_filenameEditBuf.empty()) _filenameEditBuf.pop_back();
            return;
        }
        // While dialog is open, all other keys go to char callback if editing, otherwise are consumed (modal)
        return;
    }
    // If editing text field, handle specially
    if (_editingField || _editingFilename){
        if (key==GLFW_KEY_ENTER || key==GLFW_KEY_KP_ENTER){
            if (_editingFilename){
                _filename = _filenameEditBuf;
                _editingFilename=false;
                if (_showSaveDialog) saveDesign();
                else if (_showLoadDialog) loadDesign();
            } else {
                applyEditBuffer();
            }
            return;
        } else if (key==GLFW_KEY_ESCAPE){
            _editingField=false;
            _editingFilename=false;
            _editBuffer.clear();
            return;
        } else if (key==GLFW_KEY_BACKSPACE){
            if (_editingFilename){
                if (!_filenameEditBuf.empty()) _filenameEditBuf.pop_back();
            } else {
                if (!_editBuffer.empty()) _editBuffer.pop_back();
            }
            return;
        }
        // other keys handled in char callback
        return;
    }

    // Global shortcuts
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_S){
        _editingField=false; _editBuffer.clear(); _showSaveDialog=true; _filenameEditBuf=_filename; _editingFilename=false;
        return;
    }
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_O){
        _editingField=false; _editBuffer.clear(); _showLoadDialog=true; _filenameEditBuf=_filename; _editingFilename=false;
        return;
    }
    if (key==GLFW_KEY_DELETE || key==GLFW_KEY_BACKSPACE){
        if (!_editingField) deleteSelected();
        return;
    }
    if (key==GLFW_KEY_SPACE){
        if (_simulating) stopSimulation(); else {
            if (_simParams.useEvolution) startPopulationSimulation(); else startSimulation();
        }
        return;
    }
    if (key==GLFW_KEY_R){
        if (_simulating) resetSimulation();
        return;
    }
    if (key==GLFW_KEY_ESCAPE){
        if (_showSaveDialog||_showLoadDialog){ _showSaveDialog=false; _showLoadDialog=false; return; }
        if (_openMenu!=OpenMenu::None){ _openMenu=OpenMenu::None; return; }
        if (_selType==SelType::MultiPart) { clearMultiSelection(); select(SelType::None,-1); return; }
        select(SelType::None,-1);
        _tool=Tool::Select;
        _jointFirstBody=-1;
        return;
    }
    // Tool shortcuts
    if (key==GLFW_KEY_V) { _tool=Tool::Select; }
    if (key==GLFW_KEY_B) { _tool=Tool::AddBox; }
    if (key==GLFW_KEY_C) { _tool=Tool::AddCircle; }
    if (key==GLFW_KEY_J) { _tool=Tool::AddJoint; _jointFirstBody=-1; }
    if (key==GLFW_KEY_T) { _tool=Tool::AddThruster; }
    // Camera reset
    if (key==GLFW_KEY_H) { _camX=0; _camY=1.2; _camHalfH=7; updateProjection(); }

    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_D){
        if (_selType==SelType::Part){
            auto* p=_design.findPart(_selId);
            if (p){
                Vec2 newPos = p->pos + Vec2(0.5,0.5);
                int nid=-1;
                if (p->shape==DesignPart::Box) nid=_design.addBox(newPos,p->width,p->height,p->mass);
                else nid=_design.addCircle(newPos,p->radius,p->mass);
                auto* np=_design.findPart(nid);
                if (np){
                    np->angle=p->angle; np->friction=p->friction; np->restitution=p->restitution;
                    np->name=p->name+"_copy";
                }
                select(SelType::Part,nid);
            }
        } else if (_selType==SelType::MultiPart){
            std::vector<int> newIds;
            for (int pid : _multiSelectedIds){
                auto* p=_design.findPart(pid);
                if (!p) continue;
                Vec2 newPos = p->pos + Vec2(0.5,0.5);
                int nid=-1;
                if (p->shape==DesignPart::Box) nid=_design.addBox(newPos,p->width,p->height,p->mass);
                else nid=_design.addCircle(newPos,p->radius,p->mass);
                auto* np=_design.findPart(nid);
                if (np){
                    np->angle=p->angle; np->friction=p->friction; np->restitution=p->restitution;
                    np->name=p->name+"_copy";
                }
                newIds.push_back(nid);
            }
            _multiSelectedIds = newIds;
            if (newIds.size()==1) select(SelType::Part, newIds[0]);
        }
    }
    if (key==GLFW_KEY_A && (mods & GLFW_MOD_CONTROL)){
        if (_tool==Tool::Select && !_simulating){
            _multiSelectedIds.clear();
            for (auto& pp : _design.parts) _multiSelectedIds.push_back(pp.id);
            if (!_multiSelectedIds.empty()){ _selType=SelType::MultiPart; _selId=-1; }
        }
        return;
    }
}

void Editor::onChar(unsigned int cp){
    if (_showSaveDialog || _showLoadDialog){
        if (_editingFilename && cp>=32 && cp<127){
            _filenameEditBuf.push_back((char)cp);
        }
        return;
    }
    if (_editingField){
        if (cp>=32 && cp<127){
            _editBuffer.push_back((char)cp);
        }
        return;
    }
    if (_editingFilename){
        if (cp>=32 && cp<127){
            _filenameEditBuf.push_back((char)cp);
        }
        return;
    }
    // ignore other char input for now
}

void Editor::beginEditField(const std::string& fieldName, const std::string& currentValue, int partId){
    _editingField=true;
    _editFieldName=fieldName;
    _editBuffer=currentValue;
    _editPartId=partId;
    // select all? start with current value; user can backspace
}

void Editor::applyEditBuffer(){
    if (!_editingField) return;
    std::string f=_editFieldName;
    std::string v=_editBuffer;
    double d=0;
    try { d=std::stod(v); } catch(...){ _editingField=false; return; }

    if (_selType==SelType::Part){
        auto* p=_design.findPart(_editPartId);
        if (!p){ _editingField=false; return; }
        if (f=="partPosX") p->pos.x=d;
        else if (f=="partPosY") p->pos.y=d;
        else if (f=="partAngle") p->angle=d;
        else if (f=="partMass") { if (d<0.05) d=0.05; p->mass=d; }
        else if (f=="partFriction") { p->friction=std::clamp(d,0.0,1.5); }
        else if (f=="partRestitution") { p->restitution=std::clamp(d,0.0,1.0); }
        else if (f=="partWidth") { if (d<0.05) d=0.05; p->width=d; }
        else if (f=="partHeight") { if (d<0.05) d=0.05; p->height=d; }
        else if (f=="partRadius") { if (d<0.05) d=0.05; p->radius=d; }

        // after moving pos, need to recompute joint anchors for attached joints
        if (f=="partPosX"||f=="partPosY"){
            for (auto& j: _design.joints){
                if (j.bodyA==p->id || j.bodyB==p->id){
                    // keep anchor relative? For property edit, we keep anchor fixed? But if body moves, anchor should stay? Let's keep anchor world same (joint stretches) – do nothing
                    // recompute local only if we want to keep anchor world same: update localAnchors
                    refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
                }
            }
        }
        if (f=="partAngle"){
            // update joint anchors to rotate? Keep world anchors, recompute locals
            for (auto& j: _design.joints){
                if (j.bodyA==p->id || j.bodyB==p->id){
                    refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
                }
            }
        }
    } else if (_selType==SelType::Joint){
        auto* j=_design.findJoint(_editPartId);
        if (!j){ _editingField=false; return; }
        if (f=="jointAx") j->anchor.x=d;
        else if (f=="jointAy") j->anchor.y=d;
        else if (f=="jointMaxForce") j->maxForce=std::max(0.0,d);
        else if (f=="jointMaxSpeed") j->maxMotorSpeed=std::max(0.0,d);
        // recompute locals after anchor change
        if (f=="jointAx"||f=="jointAy"){
            refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
        }
    } else if (_selType==SelType::Thruster){
        auto* t=_design.findThruster(_editPartId);
        if (!t){ _editingField=false; return; }
        if (f=="thrusterOffX") t->localOffset.x=d;
        else if (f=="thrusterOffY") t->localOffset.y=d;
        else if (f=="thrusterDirX") t->localDirection.x=d;
        else if (f=="thrusterDirY") t->localDirection.y=d;
        else if (f=="thrusterMaxForce") t->maxForce=std::max(0.0,d);
        if (f=="thrusterDirX"||f=="thrusterDirY"){
            double len = std::sqrt(t->localDirection.x*t->localDirection.x + t->localDirection.y*t->localDirection.y);
            if (len>1e-6){ t->localDirection.x/=len; t->localDirection.y/=len; }
        }
    } else if (_selType==SelType::None){
        if (f=="gravityY"){ _design.gravity.y=d; _simWorld.gravity.y=d; _simParams.gravityY=d; }
        else if (f=="simPop"){ _simParams.population = std::clamp((int)d, 2, 500); }
        else if (f=="simDuration"){ _simParams.duration = std::clamp(d, 0.5, 30.0); }
        else if (f=="simTimeStep"){ _simParams.timeStep = std::clamp(d, 0.005, 0.1); _simWorld.timeStep=d; }
        else if (f=="simMutation"){ _simParams.mutationChance = std::clamp(d, 0.0, 1.0); }
        else if (f=="simGenerations"){ _simParams.generations = std::clamp((int)d, 0, 1000); }
        else if (f=="simMaxSpeed"){ _simParams.maxMotorSpeed = std::clamp(d, 0.0, 20.0); }
        else if (f=="simMaxForce"){ _simParams.maxForce = std::clamp(d, 0.0, 200.0); }
    } else if (_selType==SelType::MultiPart){
        for (int pid : _multiSelectedIds){
            auto* pp=_design.findPart(pid);
            if (!pp) continue;
            if (f=="multiMass"){ if (d>=0.05) pp->mass=d; }
            else if (f=="multiFriction"){ pp->friction=std::clamp(d,0.0,1.5); }
        }
    }

    _editingField=false;
    _editBuffer.clear();
}

// Rendering helpers

bool Editor::uiButton(const UIRect& r, const std::string& label, bool highlighted){
    double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
    double uiY=_winH - my;
    bool hover = pointInRect(mx, uiY, r);
    bool down = hover && (glfwGetMouseButton(_renderer.window(), GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS);
    // draw bg
    double bgR=0.18, bgG=0.20, bgB=0.26, bgA=1.0;
    if (highlighted) { bgR=0.24; bgG=0.55; bgB=0.35; }
    else if (down) { bgR=0.14; bgG=0.14; bgB=0.20; }
    else if (hover) { bgR=0.24; bgG=0.26; bgB=0.34; }

    drawUIRect(_renderer, r.x, r.y, r.w, r.h, bgR,bgG,bgB,bgA);
    drawUIRectOutline(_renderer, r.x, r.y, r.w, r.h, 0.35,0.37,0.45,1.0,1.0);
    // centered text
    double ts = scaledText(1.6);
    double tw = measureText(label, ts);
    double tx = r.x + (r.w - tw)*0.5;
    double ty = r.y + (r.h - 7*ts)*0.5;
    drawText(_renderer, tx, ty, ts, label, 0.92,0.92,0.95,1.0);
    return hover;
}
void Editor::uiLabel(double x,double y,double scale,const std::string& text,double cr,double cg,double cb){
    drawText(_renderer, x,y,scale,text,cr,cg,cb,1.0);
}
bool Editor::uiTextField(const UIRect& r, const std::string& label, const std::string& value, bool isActive, double labelScale){
    (void)labelScale;
    // label on left, field on right (r is the value field rect)
    // draw label outside? caller draws label
    (void)label;
    double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
    double uiY=_winH - my;
    bool hover = pointInRect(mx, uiY, r);
    double bgR=0.11,bgG=0.12,bgB=0.15;
    double borderR=0.32,borderG=0.33,borderB=0.38;
    if (isActive){ bgR=0.15; bgG=0.18; bgB=0.22; borderR=0.4; borderG=0.65; borderB=0.9; }
    else if (hover){ bgR=0.14; bgG=0.15; bgB=0.18; }
    drawUIRect(_renderer, r.x,r.y,r.w,r.h, bgR,bgG,bgB,1.0);
    drawUIRectOutline(_renderer, r.x,r.y,r.w,r.h, borderR,borderG,borderB,1.0,1.0);
    std::string disp = isActive ? _editBuffer : value;
    // cursor
    if (isActive && ((int)(glfwGetTime()*2)%2==0)) disp += "|";
    // clip if too long
    double scale=1.5;
    double maxW = r.w - 6;
    double tw = measureText(disp, scale);
    if (tw > maxW){
        // trim front
        while (disp.size()>1 && measureText(disp,scale)>maxW) disp.erase(0,1);
    }
    drawText(_renderer, r.x+wPct(3), r.y+hPct(4), scale, disp, 0.9,0.92,0.95,1.0);
    return hover;
}

void Editor::render(){
    if (_simulating && _simPopulationMode){
        stepPopulationSim(_simWorld.timeStep);
    } else if (_simulating && _simRobot){
        // simple controller: if we have a network, evaluate; else sine
        // We'll try to use the robot's network: generate inputs, compute outputs
        // If network is untrained, outputs may be small; we blend with sine to show motion
        auto inputs = _simRobot->getInputs();
        auto outputs = _simRobot->network().compute(inputs);
        // blend with sine wave to ensure visible motion even with random weights
        double t = _simTime;
        for (size_t i=0;i<outputs.size();++i){
            double sine = std::sin(t*1.8 + i*1.1) * 0.8;
            // if network outputs are all near zero (random init may be small), sine dominates
            // weight network 0.5, sine 0.5
            outputs[i] = outputs[i]*0.6 + sine*0.7;
        }
        // also allow keyboard manual thruster boost
        if (glfwGetKey(_renderer.window(), GLFW_KEY_UP)==GLFW_PRESS ||
            glfwGetKey(_renderer.window(), GLFW_KEY_W)==GLFW_PRESS){
            for (size_t i=_design.joints.size(); i<outputs.size() && i<_design.joints.size()+_design.thrusters.size(); ++i){
                outputs[i] += 1.0;
            }
        }
        if (glfwGetKey(_renderer.window(), GLFW_KEY_SPACE)==GLFW_PRESS){
            // space adds upward thrust impulse
        }
        _simRobot->applyOutputs(outputs);
        _simRobot->updateScore();
        _simWorld.step();
        _simTime += _simWorld.timeStep;
    }

    // Update window size cache and keep renderer in sync (fixes maximize/hidpi clipping)
    int fbW,fbH;
    glfwGetFramebufferSize(_renderer.window(), &fbW,&fbH);
    glfwGetWindowSize(_renderer.window(), &_winW,&_winH);
    _renderer.setSize(_winW, _winH);

    // Determine canvas projection
    double canvasX = 0, canvasY = statusH();
    double canvasW = _winW - rightPanelW();
    double canvasH = _winH - topBarH() - toolBarH() - statusH();
    if (canvasW<wPct(50)) canvasW=wPct(50);
    if (canvasH<hPct(50)) canvasH=hPct(50);
    double canvasAspect = canvasW / canvasH;
    double halfW = _camHalfH * canvasAspect;
    double left = _camX - halfW;
    double right = _camX + halfW;
    double bottom = _camY - _camHalfH;
    double top = _camY + _camHalfH;

    // Begin frame with a dummy full projection, then subviewport for world
    _renderer.beginFrameWithCamera(left,right,bottom,top); // this clears screen
    // Now set up subviewport for canvas with same projection but clipped
    _renderer.pushSubViewport((int)canvasX,(int)canvasY,(int)canvasW,(int)canvasH, left,right,bottom,top);

    renderWorld();

    _renderer.popSubViewport();

    // UI overlay
    _renderer.pushUI();
    renderUI();
    _renderer.popUI();

    _renderer.endFrame();
}

void Editor::renderWorld(){
    // Ground
    _renderer.drawBox(Vec2(0,-0.6), 0.0, 40.0, 1.0, 0.22,0.25,0.30,1.0);
    double groundTopY = -0.6 + 0.5;
    // compute visible range from cam
    double canvasW = _winW - rightPanelW();
    double canvasH = _winH - topBarH() - toolBarH() - statusH();
    double canvasAspect = canvasW/canvasH;
    double halfW = _camHalfH*canvasAspect;
    _renderer.drawGroundMarkers(groundTopY, _camX-halfW, _camX+halfW);

    if (_simulating && _simPopulationMode && !_simRobots.empty()){
        const Robot* best=nullptr; double bestFit=-1e9;
        for (auto& rr : _simRobots) if (rr.fitness() > bestFit){ bestFit=rr.fitness(); best=&rr; }
        for (auto& robot : _simRobots){
            bool isBest = (&robot==best);
            double alpha = isBest ? 1.0 : 0.18;
            for (uint32_t bid : robot.bodyIdList()){
                if (auto* b = robot.bodyById(bid)){
                    bool isChest = (bid==robot.chestId());
                    double r = isChest ? (isBest?1.0:0.6) : 0.5;
                    double g = isChest ? (isBest?0.85:0.5) : 0.5;
                    double bb = isChest ? (isBest?0.25:0.5) : 0.5;
                    if (b->shape==Body::Box) _renderer.drawBox(b->position, b->angle, b->width, b->height, r,g,bb,alpha);
                    else _renderer.drawCircle(b->position, b->radius, r,g,bb,alpha);
                }
            }
        }
        if (best){
            for (auto& j : _simWorld.joints){
                if (!j.a || !j.b) continue;
                Vec2 wa=j.a->getWorldPoint(j.localAnchorA);
                _renderer.drawCircle(wa, 0.07, 1.0,0.85,0.2,0.9);
            }
        }
    } else if (_simulating && _simRobot){
        // render simulated robot bodies from physics world
        for (auto& bptr : _simWorld.bodies){
            Body* b = bptr.get();
            if (b->isStatic) continue;
            // find if this body belongs to simRobot? All dynamic belong, but draw all
            double r=0.55,g=0.72,bb=0.95;
            // chest vs limb tint: first body is chest
            bool isChest=false;
            if (!_simRobot->bodyIdList().empty() && b->id==_simRobot->chestId()) isChest=true;
            if (isChest){ r=0.95; g=0.65; bb=0.25; }
            if (b->shape==Body::Box){
                _renderer.drawBox(b->position, b->angle, b->width, b->height, r,g,bb,1.0);
                // outline highlight
                _renderer.drawBox(b->position, b->angle, b->width+0.04, b->height+0.04, 0,0,0,0); // dummy to keep z?
            } else {
                _renderer.drawCircle(b->position, b->radius, r,g,bb,1.0);
            }
        }
        // draw joints as small circles at anchor (using physics joint positions? Use design anchor but transformed by bodies)
        for (auto& j : _simWorld.joints){
            if (!j.a || !j.b) continue;
            // anchor world = bodyA localAnchorA world point
            Vec2 worldAnchor = j.a->getWorldPoint(j.localAnchorA);
            _renderer.drawCircle(worldAnchor, 0.08, 1.0,0.85,0.2,1.0);
            _renderer.drawLine(j.a->position, j.b->position, 0.5,0.5,0.55,0.6,1.5);
        }
        // thruster flames
        for (auto& t: _simWorld.thrusters){
            if (!t.body) continue;
            if (std::fabs(t.force)>0.05){
                Vec2 wPos = t.body->getWorldPoint(t.localOffset);
                Vec2 wDir = t.body->getWorldVector(t.localDirection);
                _renderer.drawThruster(wPos, wDir, t.force);
                _renderer.drawCircle(wPos, 0.06, 1.0,0.5,0.1,1.0);
            }
        }
        // origin cross
        _renderer.drawLine(Vec2(_camX-halfW, groundTopY+0.02), Vec2(_camX+halfW, groundTopY+0.02), 0.15,0.15,0.18,0.5,1.0);
    } else {
        // Edit mode: render design primitives
        auto isSelectedPart=[&](int id){
            if (_selType==SelType::Part && _selId==id) return true;
            if (_selType==SelType::MultiPart) return isPartMultiSelected(id);
            return false;
        };
        auto isSelectedJoint=[&](int id){ return _selType==SelType::Joint && _selId==id; };
        auto isSelectedThruster=[&](int id){ return _selType==SelType::Thruster && _selId==id; };

        // draw parts
        for (auto& p : _design.parts){
            bool sel = isSelectedPart(p.id);
            double r=0.62,g=0.63,bb=0.68;
            if (sel){ r=1.0; g=0.92; bb=0.35; }
            else if (p.id==0){ r=0.75; g=0.65; bb=0.85; } // chest tint
            if (p.shape==DesignPart::Box){
                _renderer.drawBox(p.pos, p.angle, p.width, p.height, r,g,bb,1.0);
                if (sel){
                    // selection outline (draw slightly larger dark outline)
                    _renderer.drawLine(p.pos + Vec2(-p.width*0.5,-p.height*0.5).operator*(1), p.pos + Vec2(p.width*0.5,-p.height*0.5), 1,0.95,0.3,1,2);
                }
            } else {
                _renderer.drawCircle(p.pos, p.radius, r,g,bb,1.0);
            }
            // draw body center dot
            _renderer.drawCircle(p.pos, 0.05, 0.15,0.15,0.18,1.0);
            // draw id label near part (in world space via small box? We'll use world text approximation via UI? For now draw line label with world coords using same renderer but need text in world: we can skip)
        }

        // draw joints
        for (auto& j: _design.joints){
            bool sel = isSelectedJoint(j.id);
            auto* a=_design.findPart(j.bodyA);
            auto* b=_design.findPart(j.bodyB);
            if (!a || !b) continue;
            // line between bodies
            double lr=0.55,lg=0.58,lb=0.65;
            if (sel){ lr=1.0; lg=0.85; lb=0.2; }
            _renderer.drawLine(a->pos, b->pos, lr,lg,lb,0.7, sel?3.0:1.5);
            _renderer.drawCircle(j.anchor, sel?0.14:0.10, sel?1.0:0.85, sel?0.88:0.85, sel?0.15:0.25,1.0);
            // draw small X at anchor
            _renderer.drawLine(j.anchor + Vec2(-0.08,-0.08), j.anchor + Vec2(0.08,0.08), 0.1,0.1,0.12,1,1);
            _renderer.drawLine(j.anchor + Vec2(-0.08,0.08), j.anchor + Vec2(0.08,-0.08), 0.1,0.1,0.12,1,1);
            if (_tool==Tool::AddJoint && _jointFirstBody!=-1 && (j.bodyA==_jointFirstBody || j.bodyB==_jointFirstBody)){
                // highlight first body connections
            }
        }
        // highlight awaiting joint first body
        if (_tool==Tool::AddJoint && _jointFirstBody!=-1){
            auto* p=_design.findPart(_jointFirstBody);
            if (p){
                _renderer.drawCircle(p->pos, std::max(p->width,p->height)*0.55, 0.2,1.0,0.4,0.6);
                // line to mouse
                _renderer.drawLine(p->pos, _lastWorldPos, 0.2,1.0,0.4,0.7,2.0);
            }
        }

        // draw thrusters
        for (auto& t: _design.thrusters){
            bool sel = isSelectedThruster(t.id);
            auto* part=_design.findPart(t.body);
            if (!part) continue;
            double c=std::cos(part->angle), s=std::sin(part->angle);
            Vec2 wOff(t.localOffset.x*c - t.localOffset.y*s, t.localOffset.x*s + t.localOffset.y*c);
            Vec2 wPos = part->pos + wOff;
            Vec2 wDir(t.localDirection.x*c - t.localDirection.y*s, t.localDirection.x*s + t.localDirection.y*c);
            // offset point
            _renderer.drawCircle(wPos, sel?0.12:0.09, sel?1.0:0.9, sel?0.4:0.35, 0.15,1.0);
            // direction arrow
            Vec2 tip = wPos + wDir.normalized()*0.45;
            _renderer.drawLine(wPos, tip, sel?1.0:0.95, sel?0.4:0.32, 0.1,1.0, sel?3:2);
            // arrow head
            Vec2 side(-wDir.y, wDir.x);
            _renderer.drawLine(tip, tip - wDir.normalized()*0.14 + side*0.07, 1,0.5,0.1,1,2);
            _renderer.drawLine(tip, tip - wDir.normalized()*0.14 - side*0.07, 1,0.5,0.1,1,2);
        }

        // selection highlight extra: bounding box
        if (_selType==SelType::Part){
            auto* p=_design.findPart(_selId);
            if (p){
                // draw outline with handles
                if (p->shape==DesignPart::Box){
                    double hw=p->width*0.5, hh=p->height*0.5;
                    double c=std::cos(p->angle), s=std::sin(p->angle);
                    Vec2 corners[4] = { Vec2(-hw,-hh), Vec2(hw,-hh), Vec2(hw,hh), Vec2(-hw,hh) };
                    Vec2 worldCorners[4];
                    for (int i=0;i<4;++i){
                        worldCorners[i]= Vec2(p->pos.x + corners[i].x*c - corners[i].y*s,
                                              p->pos.y + corners[i].x*s + corners[i].y*c);
                    }
                    for (int i=0;i<4;++i){
                        _renderer.drawLine(worldCorners[i], worldCorners[(i+1)%4], 1,0.95,0.3,1,2);
                        _renderer.drawCircle(worldCorners[i], 0.06, 1,1,0.5,1);
                    }
                } else {
                    _renderer.drawCircle(p->pos, p->radius+0.04, 1,0.95,0.3,0.6);
                }
            }
        }

        if (_dragSelecting) {
            Vec2 w1 = screenToWorld(_selectStartScreen.x, _selectStartScreen.y);
            Vec2 w2 = screenToWorld(_selectEndScreen.x, _selectEndScreen.y);
            double minX = std::min(w1.x,w2.x), maxX = std::max(w1.x,w2.x);
            double minY = std::min(w1.y,w2.y), maxY = std::max(w1.y,w2.y);
            _renderer.drawLine(Vec2(minX,minY), Vec2(maxX,minY), 0.2,0.7,1.0,0.9,2);
            _renderer.drawLine(Vec2(maxX,minY), Vec2(maxX,maxY), 0.2,0.7,1.0,0.9,2);
            _renderer.drawLine(Vec2(maxX,maxY), Vec2(minX,maxY), 0.2,0.7,1.0,0.9,2);
            _renderer.drawLine(Vec2(minX,maxY), Vec2(minX,minY), 0.2,0.7,1.0,0.9,2);
            Vec2 center((minX+maxX)*0.5,(minY+maxY)*0.5);
            _renderer.drawBox(center,0, maxX-minX, maxY-minY, 0.2,0.5,0.9,0.08);
        }
        {
            double canvasW2 = _winW - rightPanelW();
            double canvasH2 = _winH - topBarH() - toolBarH() - statusH();
            double canvasAspect2 = canvasW2/canvasH2;
            double halfW2 = _camHalfH*canvasAspect2;
            double left2 = _camX - halfW2;
            double right2 = _camX + halfW2;
            double bottom2 = _camY - _camHalfH;
            double top2 = _camY + _camHalfH;
            double startX = std::floor(left2);
            double endX = std::ceil(right2);
            for (double gx=startX; gx<=endX; gx+=1.0){
                if (std::fabs(gx)<0.01) continue;
                _renderer.drawLine(Vec2(gx,bottom2), Vec2(gx,top2), 1,1,1,0.04,1);
            }
            double startY = std::floor(bottom2);
            double endY = std::ceil(top2);
            for (double gy=startY; gy<=endY; gy+=1.0){
                _renderer.drawLine(Vec2(left2,gy), Vec2(right2,gy), 1,1,1,0.04,1);
            }
            _renderer.drawLine(Vec2(0,bottom2), Vec2(0,top2), 0.9,0.3,0.3,0.25,1);
            _renderer.drawLine(Vec2(left2,0), Vec2(right2,0), 0.3,0.9,0.4,0.25,1);
        }
    }
}

void Editor::renderUI(){
    // Top bar
    drawUIRect(_renderer, 0, _winH - topBarH(), _winW, topBarH(), 0.13,0.14,0.18,1.0);
    drawUIRectOutline(_renderer, 0, _winH - topBarH(), _winW, topBarH(), 0.22,0.23,0.28,1,1);
    renderMenuBar();
    // Toolbar
    drawUIRect(_renderer, 0, _winH - topBarH() - toolBarH(), _winW, toolBarH(), 0.16,0.17,0.22,1.0);
    renderToolbar();
    // Right panel
    drawUIRect(_renderer, _winW - rightPanelW(), statusH(), rightPanelW(), _winH - topBarH() - toolBarH() - statusH(), 0.13,0.14,0.18,1.0);
    drawUIRectOutline(_renderer, _winW - rightPanelW(), statusH(), rightPanelW(), _winH - topBarH() - toolBarH() - statusH(), 0.22,0.23,0.28,1,1);
    renderPropertiesPanel();
    // Status bar
    drawUIRect(_renderer, 0, 0, _winW, statusH(), 0.11,0.12,0.15,1.0);
    renderStatusBar();
    // Dropdown menus overlay (drawn after panels so they appear on top)
    if (_openMenu!=OpenMenu::None){
        // reuse logic from onMouseButton to draw same
        double dropX=0;
        std::vector<std::string> items;
        if (_openMenu==OpenMenu::File){ dropX=8; items={"New","Save...","Load...","Save (quick)","Load (quick)"}; }
        else if (_openMenu==OpenMenu::Edit){ dropX=54; items={"Select [V]","Add Box [B]","Add Circle [C]","Add Joint [J]","Add Thruster [T]","Delete"}; }
        else if (_openMenu==OpenMenu::Simulate){ dropX=100; items={_simulating?"Stop [Space]":"Run [Space]","Reset [R]","Gravity Earth","Gravity Low"}; }
        else if (_openMenu==OpenMenu::View){ dropX=171; items={"Home [H]","Zoom In","Zoom Out","Top View"}; }
        double dropW = wPct(165);
        double dropH=items.size()*hPct(22);
        double dropY = _winH - topBarH() - toolBarH() - dropH; // actually toolbar y is _winH - TOPBAR - TOOLBAR, so drop below toolbar? place at topBar bottom
        // place drop at topBar bottom (y = _winH - topBarH())
        dropY = _winH - topBarH() - dropH;
        // draw background
        drawUIRect(_renderer, dropX, dropY, dropW, dropH, 0.18,0.19,0.24,1.0);
        drawUIRectOutline(_renderer, dropX, dropY, dropW, dropH, 0.28,0.29,0.34,1,1);
        for (size_t i=0;i<items.size();++i){
            double iy = dropY + dropH - (i+1)*hPct(22);
            double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
            double uiY=_winH - my;
            bool hov = pointInRect(mx, uiY, UIRect{dropX, iy, dropW, hPct(22)});
            if (hov) drawUIRect(_renderer, dropX+wPct(1), iy+hPct(1), dropW-wPct(2), hPct(20), 0.24,0.26,0.34,1);
            drawText(_renderer, dropX+wPct(8), iy+hPct(6), scaledText(1.5), items[i], hov?1.0:0.9, hov?0.95:0.88, 0.92,1);
        }
    }
    // File dialog modal overlay
    if (_showSaveDialog || _showLoadDialog) renderFileDialog();
}

void Editor::renderMenuBar(){
    double x=wPct(8);
    double y = _winH - topBarH() + hPct(6);
    auto drawMenuItem=[&](const std::string& label, OpenMenu menu, double w){
        bool active = (_openMenu==menu);
        UIRect r{x, _winH - topBarH() +hPct(2), w, topBarH()-hPct(6)};
        double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
        double uiY=_winH - my;
        bool hov = pointInRect(mx,uiY,r);
        double bgR=0.13,bgG=0.14,bgB=0.18;
        if (active) { bgR=0.24; bgG=0.26; bgB=0.34; }
        else if (hov){ bgR=0.18; bgG=0.19; bgB=0.24; }
        drawUIRect(_renderer, r.x,r.y,r.w,r.h, bgR,bgG,bgB,1);
        if (active||hov) drawUIRectOutline(_renderer, r.x,r.y,r.w,r.h, 0.32,0.33,0.38,1,1);
        double tw=measureText(label,scaledText(1.6));
        drawText(_renderer, r.x + (r.w-tw)*0.5, y, scaledText(1.6), label, 0.88,0.89,0.93,1);
        x+=w+wPct(6);
    };
    drawMenuItem("File", OpenMenu::File, wPct(38));
    drawMenuItem("Edit", OpenMenu::Edit, wPct(38));
    drawMenuItem("Simulate", OpenMenu::Simulate, wPct(62));
    drawMenuItem("View", OpenMenu::View, wPct(38));

    // Title on right side of top bar
    std::string title = _simulating ? "SIMULATING  -  [Space] to stop  |  [R] reset" : "EDITOR  -  Click & drag to design";
    double tw=measureText(title,scaledText(1.5));
    drawText(_renderer, _winW - tw - wPct(12), y+hPct(1), scaledText(1.5), title, 0.55,0.56,0.62,1);
}

void Editor::renderToolbar(){
    double x=wPct(8);
    double y = _winH - topBarH() - toolBarH() + hPct(7);
    auto tbBtn=[&](const std::string& label, double w, bool active){
        UIRect r{x, _winH - topBarH() - toolBarH() +hPct(3), w, toolBarH()-hPct(8)};
        uiButton(r,label,active);
        x+=w+wPct(6);
    };
    tbBtn("Select", wPct(54), _tool==Tool::Select && !_simulating);
    tbBtn("Box", wPct(42), _tool==Tool::AddBox);
    tbBtn("Circle", wPct(52), _tool==Tool::AddCircle);
    tbBtn("Joint", wPct(46), _tool==Tool::AddJoint);
    tbBtn("Thruster", wPct(66), _tool==Tool::AddThruster);
    tbBtn("Delete", wPct(54), false);
    x+=wPct(4);
    // separator
    drawUILine(_renderer, x, _winH - topBarH() - toolBarH() +hPct(4), x, _winH - topBarH() -hPct(4), 0.28,0.29,0.33,1,1);
    x+=wPct(8);
    tbBtn("Save", wPct(42), false);
    tbBtn("Load", wPct(42), false);
    x+=wPct(4);
    drawUILine(_renderer, x, _winH - topBarH() - toolBarH() +hPct(4), x, _winH - topBarH() -hPct(4), 0.28,0.29,0.33,1,1);
    x+=wPct(8);
    tbBtn(_simulating?"Stop":"Run", wPct(56), _simulating);
    if (_simulating){
        tbBtn("Reset", wPct(50), false);
    }
    // tool hint
    std::string hint;
    if (_simulating) hint="Simulation running... Press SPACE to stop";
    else if (_tool==Tool::Select) hint="Select: click part/joint/thruster | drag to move";
    else if (_tool==Tool::AddBox) hint="Add Box: click canvas to place";
    else if (_tool==Tool::AddCircle) hint="Add Circle: click canvas to place";
    else if (_tool==Tool::AddJoint) hint= _jointFirstBody==-1 ? "Add Joint: click first body" : "Add Joint: click second body";
    else if (_tool==Tool::AddThruster) hint="Add Thruster: click a body where thruster attaches";
    drawText(_renderer, x+wPct(10), y+hPct(1), scaledText(1.45), hint, 0.62,0.64,0.70,1);
}

void Editor::renderPropertiesPanel(){
    double px = _winW - rightPanelW();
    double pyTop = _winH - topBarH() - toolBarH();
    double curY = pyTop - hPct(26);

    // Header
    drawText(_renderer, px+wPct(10), curY, scaledText(1.7), "Properties", 0.95,0.96,0.98,1);
    curY -= hPct(6);
    drawUILine(_renderer, px+wPct(10), curY, px+rightPanelW()-wPct(10), curY, 0.25,0.26,0.32,1,1);
    curY -= hPct(18);

    if (_simulating){
        if (_simPopulationMode){
            drawText(_renderer, px+wPct(10), curY, scaledText(1.5), std::string("Evolution Gen ")+std::to_string(_simGeneration), 0.65,0.85,0.55,1);
            curY -= hPct(18);
            double bestFit = _simGA.bestGenome()? _simGA.bestGenome()->fitness : 0;
            drawText(_renderer, px+wPct(10), curY, scaledText(1.4), "Best: "+std::to_string(bestFit).substr(0,6), 0.85,0.85,0.9,1);
            curY -= hPct(16);
            drawText(_renderer, px+wPct(10), curY, scaledText(1.4), "Pop: "+std::to_string(_simParams.population)+" Time:"+std::to_string(_simGenTime).substr(0,4), 0.7,0.7,0.75,1);
        } else {
            drawText(_renderer, px+wPct(10), curY, scaledText(1.5), "Simulation running", 0.65,0.85,0.55,1);
            curY -= hPct(18);
            drawText(_renderer, px+wPct(10), curY, scaledText(1.4), "Fitness: " + std::to_string(_simRobot?_simRobot->fitness():0).substr(0,6), 0.85,0.85,0.9,1);
            curY -= hPct(16);
            drawText(_renderer, px+wPct(10), curY, scaledText(1.4), "Time: " + std::to_string(_simTime).substr(0,5) + " s", 0.7,0.7,0.75,1);
        }
        curY -= hPct(24);
        drawText(_renderer, px+wPct(10), curY, scaledText(1.35), "Controls: W/Space thrust", 0.6,0.62,0.68,1);
        curY -= hPct(14);
        drawText(_renderer, px+wPct(10), curY, scaledText(1.35), "R=reset  Space=stop", 0.6,0.62,0.68,1);
        curY -= hPct(20);
        // quick stats
        std::ostringstream oss;
        oss<<"Parts: "<<_design.parts.size()<<"  Joints: "<<_design.joints.size()<<"  Thrusters: "<<_design.thrusters.size();
        drawText(_renderer, px+wPct(10), curY, scaledText(1.3), oss.str(), 0.55,0.56,0.62,1);
        return;
    }

    if (_selType==SelType::None){
        // Global / hierarchy view
        uiLabel(px+wPct(10), curY, scaledText(1.5), "Robot: " + _design.name, 0.85,0.86,0.9);
        curY -= hPct(18);
        uiLabel(px+wPct(10), curY, scaledText(1.3), "Gravity Y:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<_design.gravity.y;
            UIRect field{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active = _editingField && _editFieldName=="gravityY";
            uiTextField(field,"gravityY",oss.str(),active);
            if (active) drawText(_renderer, px+wPct(90), curY, scaledText(1.4), "<editing>", 0.9,0.6,0.2,1);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.3), "File: " + _filename, 0.6,0.62,0.68);
        curY -= hPct(20);

        // Sections: Parts list (hierarchical)
        drawUIRect(_renderer, px+wPct(8), curY-hPct(4), rightPanelW()-wPct(16), hPct(16), 0.19,0.20,0.27,1);
        uiLabel(px+wPct(14), curY, scaledText(1.45), "Body Parts ("+std::to_string(_design.parts.size())+")", 0.9,0.92,0.98);
        curY -= hPct(20);
        for (auto& p: _design.parts){
            UIRect row{px+wPct(10), curY-hPct(2), rightPanelW()-wPct(20), hPct(16)};
            double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
            double uiY=_winH - my;
            bool hov=pointInRect(mx,uiY,row);
            if (hov) drawUIRect(_renderer, row.x,row.y,row.w,row.h, 0.20,0.21,0.28,1);
            std::string label = std::to_string(p.id) + ": " + p.name + " [" + (p.shape==DesignPart::Box?"BOX":"CIRC") + "]";
            // small shape icon color
            drawUIRect(_renderer, row.x+wPct(2), row.y+hPct(3), wPct(8),hPct(8), p.shape==DesignPart::Box?0.4:0.8, 0.6,0.7,1);
            drawText(_renderer, row.x+wPct(14), row.y+hPct(4), scaledText(1.35), label, hov?0.95:0.78,0.78,0.80,1);
            curY -= hPct(18);
            if (curY < statusH()+hPct(30)) break;
        }
        curY -= hPct(8);
        if (curY > statusH()+hPct(40)){
            drawUIRect(_renderer, px+wPct(8), curY-hPct(4), rightPanelW()-wPct(16), hPct(16), 0.19,0.20,0.27,1);
            uiLabel(px+wPct(14), curY, scaledText(1.45), "Hinges ("+std::to_string(_design.joints.size())+")", 0.9,0.92,0.98);
            curY -= hPct(20);
            for (auto& j: _design.joints){
                UIRect row{px+wPct(10), curY-hPct(2), rightPanelW()-wPct(20), hPct(16)};
                double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
                double uiY=_winH - my;
                bool hov=pointInRect(mx,uiY,row);
                if (hov) drawUIRect(_renderer, row.x,row.y,row.w,row.h, 0.20,0.21,0.28,1);
                std::ostringstream oss;
                oss<<"#"<<j.id<<"  "<<j.bodyA<<" <-> "<<j.bodyB<<"  @("<<std::fixed<<std::setprecision(1)<<j.anchor.x<<","<<j.anchor.y<<")";
                drawText(_renderer, row.x+wPct(4), row.y+hPct(4), scaledText(1.3), oss.str(), hov?0.95:0.78,0.78,0.80,1);
                curY -= hPct(18);
                if (curY < statusH()+hPct(30)) break;
            }
            curY -= hPct(8);
        }
        if (curY > statusH()+hPct(40)){
            drawUIRect(_renderer, px+wPct(8), curY-hPct(4), rightPanelW()-wPct(16), hPct(16), 0.19,0.20,0.27,1);
            uiLabel(px+wPct(14), curY, scaledText(1.45), "Thrusters ("+std::to_string(_design.thrusters.size())+")", 0.9,0.92,0.98);
            curY -= hPct(20);
            for (auto& t: _design.thrusters){
                UIRect row{px+wPct(10), curY-hPct(2), rightPanelW()-wPct(20), hPct(16)};
                double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
                double uiY=_winH - my;
                bool hov=pointInRect(mx,uiY,row);
                if (hov) drawUIRect(_renderer, row.x,row.y,row.w,row.h, 0.20,0.21,0.28,1);
                std::ostringstream oss;
                oss<<"#"<<t.id<<" on "<<t.body<<"  off("<<std::fixed<<std::setprecision(1)<<t.localOffset.x<<","<<t.localOffset.y<<")";
                drawText(_renderer, row.x+wPct(4), row.y+hPct(4), scaledText(1.3), oss.str(), hov?0.95:0.78,0.78,0.80,1);
                curY -= hPct(18);
                if (curY < statusH()+hPct(30)) break;
            }
        }
        // Simulation parameters section
        curY -= hPct(4);
        drawUIRect(_renderer, px+wPct(8), curY-hPct(4), rightPanelW()-wPct(16), hPct(16), 0.19,0.20,0.27,1);
        uiLabel(px+wPct(14), curY, scaledText(1.45), "Simulation Params", 0.9,0.92,0.98);
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Population:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<_simParams.population;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="simPop" && _editPartId==-1;
            uiTextField(f,"simPop",oss.str(),active);
        }
        curY -= hPct(16);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Duration:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<_simParams.duration;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="simDuration" && _editPartId==-1;
            uiTextField(f,"simDuration",oss.str(),active);
        }
        curY -= hPct(16);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Time Step:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(3)<<_simParams.timeStep;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="simTimeStep" && _editPartId==-1;
            uiTextField(f,"simTimeStep",oss.str(),active);
        }
        curY -= hPct(16);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Generations:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<_simParams.generations;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="simGenerations" && _editPartId==-1;
            uiTextField(f,"simGenerations",oss.str(),active);
        }
        curY -= hPct(16);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Mutation:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<_simParams.mutationChance;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="simMutation" && _editPartId==-1;
            uiTextField(f,"simMutation",oss.str(),active);
        }
        curY -= hPct(14);
        {
            UIRect tog{px+wPct(12), curY-hPct(2), rightPanelW()-wPct(24), hPct(16)};
            bool isEvo = _simParams.useEvolution;
            uiButton(tog, isEvo?"Mode: Evolution":"Mode: Single Test", isEvo);
        }
        curY -= hPct(18);
        // bottom hint
        if (curY > statusH()+hPct(40)){
            drawText(_renderer, px+wPct(10), hPct(34), scaledText(1.25), "Click an item to edit", 0.55,0.56,0.62,1);
        }

    } else if (_selType==SelType::MultiPart){
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Robot > Multi-Select", 0.55,0.56,0.62);
        curY -= hPct(14);
        uiLabel(px+wPct(10), curY, scaledText(1.6), std::to_string(_multiSelectedIds.size())+" parts selected", 0.95,0.96,0.85);
        curY -= hPct(18);
        drawUILine(_renderer, px+wPct(10), curY+hPct(8), px+rightPanelW()-wPct(10), curY+hPct(8), 0.25,0.26,0.32,1,1);
        uiLabel(px+wPct(10), curY, scaledText(1.3), "Bulk edit:", 0.85,0.86,0.92);
        curY -= hPct(16);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Mass:", 0.7,0.71,0.76);
        {
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="multiMass";
            uiTextField(f,"multiMass","",active);
            drawText(_renderer, px+wPct(100)+wPct(4), curY+hPct(2), scaledText(1.2), "(set all)", 0.5,0.51,0.55,1);
        }
        curY -= hPct(16);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Friction:", 0.7,0.71,0.76);
        {
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="multiFriction";
            uiTextField(f,"multiFriction","",active);
        }
        curY -= hPct(16);
        {
            UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
            uiButton(delR, "Delete Selected ("+std::to_string(_multiSelectedIds.size())+")", false);
        }
        curY -= hPct(8);
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Drag to move together", 0.55,0.56,0.62);
        curY -= hPct(12);
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Shift+click to toggle", 0.55,0.56,0.62);
    } else if (_selType==SelType::Part){
        auto* p=_design.findPart(_selId);
        if (!p){ select(SelType::None,-1); return; }
        // Breadcrumb: Robot > Part > id
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Robot > Part", 0.55,0.56,0.62);
        curY -= hPct(14);
        uiLabel(px+wPct(10), curY, scaledText(1.6), std::to_string(p->id) + ": " + p->name, 0.95,0.96,0.85);
        curY -= hPct(18);
        drawUILine(_renderer, px+wPct(10), curY+hPct(8), px+rightPanelW()-wPct(10), curY+hPct(8), 0.25,0.26,0.32,1,1);
        // Shape
        uiLabel(px+wPct(10), curY, scaledText(1.3), "Shape:", 0.7,0.71,0.76);
        drawText(_renderer, px+wPct(100), curY, scaledText(1.4), p->shape==DesignPart::Box?"Box":"Circle", 0.9,0.92,0.95,1);
        // clickable to toggle shape? Let's add a button
        {
            UIRect togg{px+wPct(160), curY-hPct(2), wPct(50),hPct(14)};
            uiButton(togg, "Toggle", false);
            // detection handled? For now we handle in mouseButton via not; but we can add hit test in render? Instead handle toggle on click in properties: check if togg rect clicked – we already not handling. We'll just add logic in onMouseButton for this y region.
            // To keep simple, we add an extra field handling: shape toggle handled as button in same row detection
            // We'll detect click on toggle in onMouseButton by checking this y
            // For now, we set toggle active area: we'll detect in onMouseButton separately? But we already return if mx >= rightPanelX0 – we can add check there for this button.
            // Simpler: enable toggle via key? We'll just keep shape immutable for now and rely on delete+add to change shape; toggle is visual only.
        }
        curY -= hPct(18);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Transform", 0.85,0.86,0.92);
        curY -= hPct(10);
        drawUILine(_renderer, px+wPct(10), curY+hPct(6), px+rightPanelW()-wPct(10), curY+hPct(6), 0.20,0.21,0.27,1,1);
        curY -= hPct(10);
        // Pos X
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Pos X:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->pos.x;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="partPosX" && _editPartId==p->id;
            uiTextField(f,"partPosX",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Pos Y:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->pos.y;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="partPosY" && _editPartId==p->id;
            uiTextField(f,"partPosY",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Angle:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->angle;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="partAngle" && _editPartId==p->id;
            uiTextField(f,"partAngle",oss.str(),active);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Physics", 0.85,0.86,0.92);
        curY -= hPct(10);
        drawUILine(_renderer, px+wPct(10), curY+hPct(6), px+rightPanelW()-wPct(10), curY+hPct(6), 0.20,0.21,0.27,1,1);
        curY -= hPct(10);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Mass:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->mass;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="partMass" && _editPartId==p->id;
            uiTextField(f,"partMass",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Friction:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->friction;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="partFriction" && _editPartId==p->id;
            uiTextField(f,"partFriction",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Restitution:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->restitution;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="partRestitution" && _editPartId==p->id;
            uiTextField(f,"partRestitution",oss.str(),active);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Size", 0.85,0.86,0.92);
        curY -= hPct(10);
        drawUILine(_renderer, px+wPct(10), curY+hPct(6), px+rightPanelW()-wPct(10), curY+hPct(6), 0.20,0.21,0.27,1,1);
        curY -= hPct(10);
        if (p->shape==DesignPart::Box){
            uiLabel(px+wPct(12), curY, scaledText(1.3), "Width:", 0.7,0.71,0.76);
            {
                std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->width;
                UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
                bool active=_editingField && _editFieldName=="partWidth" && _editPartId==p->id;
                uiTextField(f,"partWidth",oss.str(),active);
            }
            curY -= hPct(18);
            uiLabel(px+wPct(12), curY, scaledText(1.3), "Height:", 0.7,0.71,0.76);
            {
                std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->height;
                UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
                bool active=_editingField && _editFieldName=="partHeight" && _editPartId==p->id;
                uiTextField(f,"partHeight",oss.str(),active);
            }
            curY -= hPct(18);
        } else {
            uiLabel(px+wPct(12), curY, scaledText(1.3), "Radius:", 0.7,0.71,0.76);
            {
                std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<p->radius;
                UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
                bool active=_editingField && _editFieldName=="partRadius" && _editPartId==p->id;
                uiTextField(f,"partRadius",oss.str(),active);
            }
            curY -= hPct(18);
        }
        // actions
        curY -= hPct(10);
        {
            UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
            if (uiButton(delR,"Delete Part",false)){
                // handled via click detection? But uiButton just draws; deletion occurs via check in onMouse? We need to handle click on this button: in onMouseButton we didn't have detection for this region. As a fallback, we can detect hover+press here via glfwGetMouseButton state and trigger delete.
                // We'll just check press here
                if (glfwGetMouseButton(_renderer.window(), GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS){
                    // Use debounce: only delete on press edge – we can check leftDown? For simplicity, we rely on onMouseButton handling; so this button won't actually trigger unless we add handling there.
                }
            }
        }

    } else if (_selType==SelType::Joint){
        auto* j=_design.findJoint(_selId);
        if (!j){ select(SelType::None,-1); return; }
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Robot > Joint", 0.55,0.56,0.62);
        curY -= hPct(14);
        uiLabel(px+wPct(10), curY, scaledText(1.6), "Joint #" + std::to_string(j->id), 0.95,0.96,0.85);
        curY -= hPct(18);
        drawUILine(_renderer, px+wPct(10), curY+hPct(8), px+rightPanelW()-wPct(10), curY+hPct(8), 0.25,0.26,0.32,1,1);
        uiLabel(px+wPct(10), curY, scaledText(1.3), "Connections", 0.85,0.86,0.92);
        curY -= hPct(14);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Body A:", 0.7,0.71,0.76);
        drawText(_renderer, px+wPct(100), curY, scaledText(1.4), std::to_string(j->bodyA), 0.9,0.92,0.95,1);
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Body B:", 0.7,0.71,0.76);
        drawText(_renderer, px+wPct(100), curY, scaledText(1.4), std::to_string(j->bodyB), 0.9,0.92,0.95,1);
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Anchor", 0.85,0.86,0.92);
        curY -= hPct(14);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "X:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<j->anchor.x;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="jointAx" && _editPartId==j->id;
            uiTextField(f,"jointAx",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Y:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<j->anchor.y;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="jointAy" && _editPartId==j->id;
            uiTextField(f,"jointAy",oss.str(),active);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Motor", 0.85,0.86,0.92);
        curY -= hPct(14);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Max Force:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<j->maxForce;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="jointMaxForce" && _editPartId==j->id;
            uiTextField(f,"jointMaxForce",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Max Speed:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<j->maxMotorSpeed;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="jointMaxSpeed" && _editPartId==j->id;
            uiTextField(f,"jointMaxSpeed",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Enabled:", 0.7,0.71,0.76);
        {
            UIRect t{px+wPct(100), curY-hPct(2), wPct(50),hPct(14)};
            uiButton(t, j->motorEnabled?"Yes":"No", j->motorEnabled);
        }
        curY -= hPct(24);
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Drag anchor in canvas to move", 0.55,0.56,0.62);
        curY -= hPct(18);
        {
            UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
            uiButton(delR, "Delete Joint", false);
        }
    } else if (_selType==SelType::Thruster){
        auto* t=_design.findThruster(_selId);
        if (!t){ select(SelType::None,-1); return; }
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Robot > Thruster", 0.55,0.56,0.62);
        curY -= hPct(14);
        uiLabel(px+wPct(10), curY, scaledText(1.6), "Thruster #" + std::to_string(t->id), 0.95,0.96,0.85);
        curY -= hPct(18);
        drawUILine(_renderer, px+wPct(10), curY+hPct(8), px+rightPanelW()-wPct(10), curY+hPct(8), 0.25,0.26,0.32,1,1);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Body:", 0.7,0.71,0.76);
        drawText(_renderer, px+wPct(100), curY, scaledText(1.4), std::to_string(t->body), 0.9,0.92,0.95,1);
        curY -= hPct(18);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Offset (local)", 0.85,0.86,0.92);
        curY -= hPct(14);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Off X:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localOffset.x;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="thrusterOffX" && _editPartId==t->id;
            uiTextField(f,"thrusterOffX",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Off Y:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localOffset.y;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="thrusterOffY" && _editPartId==t->id;
            uiTextField(f,"thrusterOffY",oss.str(),active);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.35), "Direction (local)", 0.85,0.86,0.92);
        curY -= hPct(14);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Dir X:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localDirection.x;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="thrusterDirX" && _editPartId==t->id;
            uiTextField(f,"thrusterDirX",oss.str(),active);
        }
        curY -= hPct(18);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Dir Y:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(2)<<t->localDirection.y;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="thrusterDirY" && _editPartId==t->id;
            uiTextField(f,"thrusterDirY",oss.str(),active);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(12), curY, scaledText(1.3), "Max Force:", 0.7,0.71,0.76);
        {
            std::ostringstream oss; oss<<std::fixed<<std::setprecision(1)<<t->maxForce;
            UIRect f{px+wPct(100), curY-hPct(2), rightPanelW()-wPct(120), hPct(16)};
            bool active=_editingField && _editFieldName=="thrusterMaxForce" && _editPartId==t->id;
            uiTextField(f,"thrusterMaxForce",oss.str(),active);
        }
        curY -= hPct(22);
        uiLabel(px+wPct(10), curY, scaledText(1.25), "Drag thruster point to move", 0.55,0.56,0.62);
        curY -= hPct(18);
        {
            UIRect delR{px+wPct(12), curY-hPct(6), rightPanelW()-wPct(24), hPct(18)};
            uiButton(delR, "Delete Thruster", false);
        }
    }

    // Hint at bottom of properties
    drawUILine(_renderer, px+wPct(8), hPct(52), px+rightPanelW()-wPct(8), hPct(52), 0.20,0.21,0.27,1,1);
    uiLabel(px+wPct(10), hPct(38), scaledText(1.25), "Tip: drag parts in canvas", 0.45,0.46,0.52);
    uiLabel(px+wPct(10), hPct(26), scaledText(1.25), "Scroll to zoom, right-drag to pan", 0.45,0.46,0.52);
}

void Editor::renderStatusBar(){
    double px=wPct(10);
    double y=hPct(6);
    // Mode
    std::string mode = _simulating ? "SIMULATING" : (_tool==Tool::Select?"SELECT":_tool==Tool::AddBox?"ADD BOX":_tool==Tool::AddCircle?"ADD CIRCLE":_tool==Tool::AddJoint?"ADD JOINT [step "+std::to_string(_jointFirstBody==-1?1:2)+"/2]":"ADD THRUSTER");
    uiLabel(px, y, scaledText(1.4), "Mode: " + mode, 0.75,0.76,0.82);
    px += wPct(160);
    // World mouse pos
    std::ostringstream oss;
    oss<<std::fixed<<std::setprecision(2)<<"World: ("<<_lastWorldPos.x<<","<<_lastWorldPos.y<<")";
    uiLabel(px, y, scaledText(1.35), oss.str(), 0.55,0.56,0.62);
    px += wPct(150);
    // Selected info
    if (_selType!=SelType::None){
        std::string selStr;
        if (_selType==SelType::Part) selStr="Selected Part #"+std::to_string(_selId);
        else if (_selType==SelType::Joint) selStr="Selected Joint #"+std::to_string(_selId);
        else selStr="Selected Thruster #"+std::to_string(_selId);
        uiLabel(px, y, scaledText(1.35), selStr, 0.95,0.92,0.55);
    } else {
        uiLabel(px, y, scaledText(1.35), "No selection", 0.55,0.56,0.62);
    }
    // Right side FPS-ish
    std::string fpsStr = std::to_string((int)(1.0/0.016))+" FPS";
    double tw=measureText(fpsStr,scaledText(1.3));
    uiLabel(_winW - rightPanelW() - tw - 12, y, scaledText(1.3), fpsStr, 0.45,0.46,0.52);
}

void Editor::renderFileDialog(){
    // dim background
    drawUIRect(_renderer, 0,0,_winW,_winH, 0,0,0,0.45);
    double dw=wPct(440), dh=hPct(190);
    double dx = (_winW - dw)*0.5;
    double dy = (_winH - dh)*0.5;
    drawUIRect(_renderer, dx, dy, dw, dh, 0.16,0.17,0.22,1);
    drawUIRectOutline(_renderer, dx, dy, dw, dh, 0.30,0.31,0.38,1,1);
    std::string title = _showSaveDialog ? "Save Robot Design" : "Load Robot Design";
    drawText(_renderer, dx+wPct(14), dy+dh-hPct(28), scaledText(1.7), title, 0.95,0.96,0.98,1);
    drawUILine(_renderer, dx+wPct(12), dy+dh-hPct(34), dx+dw-wPct(12), dy+dh-hPct(34), 0.25,0.26,0.32,1,1);
    drawText(_renderer, dx+wPct(14), dy+dh-hPct(52), scaledText(1.35), "Filename:", 0.7,0.71,0.76,1);
    UIRect field{dx+wPct(14), dy+dh-hPct(80), dw-wPct(28), hPct(24)};
    std::string shown = _editingFilename ? _filenameEditBuf : _filename;
    bool fieldActive = _editingFilename;
    // draw field
    {
        double bgR=fieldActive?0.18:0.12, bgG=fieldActive?0.19:0.12, bgB=fieldActive?0.24:0.15;
        drawUIRect(_renderer, field.x, field.y, field.w, field.h, bgR,bgG,bgB,1);
        drawUIRectOutline(_renderer, field.x, field.y, field.w, field.h, fieldActive?0.45:0.32, fieldActive?0.65:0.33, fieldActive?0.95:0.38,1,1);
        std::string disp = shown;
        if (fieldActive && ((int)(glfwGetTime()*2)%2==0)) disp += "|";
        double scale=1.5;
        double maxW = field.w - wPct(10);
        double tw = measureText(disp, scale);
        if (tw > maxW){
            while (disp.size()>1 && measureText(disp,scale)>maxW) disp.erase(0,1);
        }
        drawText(_renderer, field.x+wPct(6), field.y+hPct(7), scale, disp, 0.92,0.93,0.95,1);
    }
    drawText(_renderer, dx+wPct(14), dy+dh-hPct(92), scaledText(1.25), "Press Enter to confirm, Esc to cancel", 0.55,0.56,0.62,1);
    // buttons
    UIRect okBtn{dx+dw-wPct(220), dy+hPct(18), wPct(90), hPct(28)};
    UIRect cancelBtn{dx+dw-wPct(110), dy+hPct(18), wPct(90), hPct(28)};
    uiButton(okBtn, _showSaveDialog?"Save":"Load", false);
    uiButton(cancelBtn, "Cancel", false);
    // additional tip: file is in working directory
    drawText(_renderer, dx+wPct(14), dy+hPct(26), scaledText(1.25), "File saved in current working dir.", 0.5,0.51,0.57,1);
}

void Editor::run(){
    double last = glfwGetTime();
    while (!glfwWindowShouldClose(_renderer.window())){
        glfwPollEvents();
        int w,h;
        glfwGetWindowSize(_renderer.window(), &w,&h);
        if (w!=_winW || h!=_winH){ _winW=w; _winH=h; _renderer.setSize(w,h); updateUIScale(); updateProjection(); }
        render();
        // simple frame cap
        double now = glfwGetTime();
        double dt = now - last;
        if (dt < 0.016) {
            // glfwWaitEventsTimeout(0.016 - dt);
        }
        last = now;
    }
}

} // namespace mech
