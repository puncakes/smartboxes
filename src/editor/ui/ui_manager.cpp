#include "editor/ui/ui_manager.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include "editor/robot_design.h"
#include <algorithm>
#include <cmath>

namespace mech {

void UIManager::setWindowSize(int w,int h){
    _winW=w; _winH=h;
}

void UIManager::updateUIScale(){
    const double baseH = 700.0;
    const double baseW = 1000.0;
    double hScale = _winH / baseH;
    double wScale = _winW / baseW;
    double s = (hScale + wScale) * 0.5;
    if (_renderer && _renderer->window()){
        float csx=1.0f, csy=1.0f;
        glfwGetWindowContentScale(_renderer->window(), &csx, &csy);
        _dpiScaleX = csx; _dpiScaleY = csy;
        double dpi = std::clamp(((double)csx + (double)csy)*0.5, 1.0, 1.35);
        // only a subtle boost on Retina — keep text compact
        double dpiBoost = 1.0 + (dpi - 1.0) * 0.35;
        s *= dpiBoost;
    }
    // gentle, mostly stable typography
    s = std::clamp(s, 0.88, 1.22);
    // soften jump on small resizes
    _uiScale = _uiScale * 0.7 + s * 0.3;
    _uiScale = std::clamp(_uiScale, 0.85, 1.25);
}

LayoutMetrics UIManager::layout() const {
    LayoutMetrics lm;
    lm.winW = _winW; lm.winH = _winH;
    lm.uiScale = _uiScale; lm.dpiScaleX = _dpiScaleX; lm.dpiScaleY=_dpiScaleY;
    return lm;
}

void UIManager::showSaveDialog(const std::string& curFilename){
    _editingField=false; _editBuffer.clear();
    _fileDialog.showSave(curFilename);
}
void UIManager::showLoadDialog(const std::string& curFilename){
    _editingField=false; _editBuffer.clear();
    _fileDialog.showLoad(curFilename);
}
void UIManager::closeDialogs(){
    _fileDialog.hide();
}

void UIManager::beginEditField(const std::string& fieldName, const std::string& currentValue, int partId){
    _editingField=true;
    _editFieldName=fieldName;
    _editBuffer=currentValue;
    _editPartId=partId;
}
void UIManager::cancelEdit(){
    _editingField=false;
    _editBuffer.clear();
    _fileDialog.setEditing(false);
}
void UIManager::applyEditBuffer(){
    if (!_editingField) return;
    if (_editor) _editor->commitPropertyEdit(_editFieldName, _editBuffer, _editPartId);
    _editingField=false;
    _editBuffer.clear();
}

// ------------------------------------------------------------
// Input handling – delegates to subcomponents in priority order
// ------------------------------------------------------------
bool UIManager::onMouseButton(int button,int action,int mods,double mx,double my){
    LayoutMetrics lm = layout();
    bool isPress = (action==GLFW_PRESS);

    // File dialog modal takes absolute priority
    if (_fileDialog.isVisible()){
        std::string outFn; bool doSave=false, doLoad=false;
        // handler consumes all events while visible
        bool consumed = _fileDialog.handleMouseButton(button,action,mods,mx,my,lm,outFn,doSave,doLoad);
        if (doSave && _editor) _editor->saveDesign(outFn);
        if (doLoad && _editor) _editor->loadDesign(outFn);
        return consumed;
    }

    // Top bar + dropdown via MenuBar
    if (_menuBar.handleMouseButton(*_editor, button,action,mods,mx,my,lm,_openMenu)){
        return true;
    }
    // If dropdown was open and click didn't hit it, menu is now None but we still consumed the top-bar press
    // The toolbar handler below should still run for clicks that closed dropdown outside menu bar

    // If library search is being edited and click is outside search field, commit it
    if (_libraryPanel.isEditingSearch() && isPress && button==GLFW_MOUSE_BUTTON_LEFT){
        UIRect f = _libraryPanel.searchFieldRect(lm);
        double uiY = lm.winH - my;
        if (!f.contains(mx, uiY)){
            _libraryPanel.blurSearchIfEditing();
        }
        // if click was inside field, let library handler take it (it will keep editing)
        // for clicks outside, we've committed and continue to other handlers
    }

    // Left panel – parts library
    if (mx < lm.leftPanelW()){
        if (_libraryPanel.handleMouseButton(*_editor, button,action,mods,mx,my,lm)){
            closeMenu();
            return true;
        }
        return true;
    }

    // Right panel
    if (mx >= lm.rightPanelX0()){
        if (isPress && button==GLFW_MOUSE_BUTTON_LEFT){
            bool handled = _propertiesPanel.handleMouseButton(*_editor, button,action,mods,mx,my,lm);
            if (handled) { closeMenu(); return true; }
        }
        // any click in right panel consumes (don't pass to canvas)
        return true;
    }

    // Click in canvas area but with open menu – close menu and consume? Actually canvas clicks should close menu but also be handled as canvas clicks
    if (_openMenu!=OpenMenu::None && isPress && button==GLFW_MOUSE_BUTTON_LEFT){
        _openMenu=OpenMenu::None;
        // fall through to canvas (don't consume)
        return false;
    }

    // Not consumed – canvas will handle
    return false;
}

bool UIManager::onKey(int key,int scancode,int action,int mods){
    (void)scancode;
    if (action!=GLFW_PRESS && action!=GLFW_REPEAT) return false;

    // Library search editing has priority over dialog? Actually dialog modal takes absolute
    if (_libraryPanel.isEditingSearch()){
        if (_libraryPanel.handleKey(key,scancode,action,mods)) return true;
    }

    // Dialog modal priority
    if (_fileDialog.isVisible()){
        if (key==GLFW_KEY_ENTER || key==GLFW_KEY_KP_ENTER){
            if (_fileDialog.isEditingFilename()){
                std::string fn = _fileDialog.filenameEditBuf();
                _fileDialog.setFilename(fn);
                _fileDialog.setEditing(false);
                if (_fileDialog.isSaveDialog() && _editor) _editor->saveDesign(fn);
                else if (_fileDialog.isLoadDialog() && _editor) _editor->loadDesign(fn);
            } else {
                std::string fn = _fileDialog.filename();
                if (_fileDialog.isSaveDialog() && _editor) _editor->saveDesign(fn);
                else if (_fileDialog.isLoadDialog() && _editor) _editor->loadDesign(fn);
            }
            return true;
        } else if (key==GLFW_KEY_ESCAPE){
            _editingField=false; _editBuffer.clear();
            _fileDialog.setEditing(false);
            _fileDialog.hide();
            return true;
        } else if (key==GLFW_KEY_BACKSPACE){
            if (_fileDialog.isEditingFilename() && !_fileDialog.editBufRef().empty()){
                _fileDialog.editBufRef().pop_back();
            }
            return true;
        }
        return true; // modal consumes
    }

    if (_editingField || _fileDialog.isEditingFilename()){
        if (key==GLFW_KEY_ENTER || key==GLFW_KEY_KP_ENTER){
            if (_fileDialog.isEditingFilename()){
                _fileDialog.setFilename(_fileDialog.filenameEditBuf());
                _fileDialog.setEditing(false);
                if (_fileDialog.isSaveDialog() && _editor) _editor->saveDesign(_fileDialog.filename());
                else if (_fileDialog.isLoadDialog() && _editor) _editor->loadDesign(_fileDialog.filename());
            } else {
                applyEditBuffer();
            }
            return true;
        } else if (key==GLFW_KEY_ESCAPE){
            _editingField=false; _fileDialog.setEditing(false);
            _editBuffer.clear();
            return true;
        } else if (key==GLFW_KEY_BACKSPACE){
            if (_fileDialog.isEditingFilename()){
                if (!_fileDialog.editBufRef().empty()) _fileDialog.editBufRef().pop_back();
            } else {
                if (!_editBuffer.empty()) _editBuffer.pop_back();
            }
            return true;
        }
        return true;
    }

    // ESC handling for menu close – UIManager consumes to avoid Editor double handling
    if (key==GLFW_KEY_ESCAPE){
        if (_openMenu!=OpenMenu::None){ _openMenu=OpenMenu::None; return true; }
        // let Editor handle selection clear / tool reset
        return false;
    }
    return false;
}

bool UIManager::onChar(unsigned int cp){
    if (_libraryPanel.isEditingSearch()){
        if (_libraryPanel.handleChar(cp)) return true;
    }
    if (_fileDialog.isVisible()){
        if (_fileDialog.isEditingFilename() && cp>=32 && cp<127){
            _fileDialog.editBufRef().push_back((char)cp);
            return true;
        }
        return true;
    }
    if (_editingField){
        if (cp>=32 && cp<127){
            _editBuffer.push_back((char)cp);
            return true;
        }
        return true;
    }
    if (_fileDialog.isEditingFilename()){
        if (cp>=32 && cp<127){
            _fileDialog.editBufRef().push_back((char)cp);
            return true;
        }
        return true;
    }
    return false;
}

bool UIManager::onScroll(double xoff,double yoff){
    // Let library panel consume scroll when hovering left panel
    if (_renderer && _renderer->window()){
        double mx,my; glfwGetCursorPos(_renderer->window(), &mx,&my);
        if (_libraryPanel.handleScroll(xoff,yoff,mx,my,layout())) return true;
    }
    return false;
}

bool UIManager::isPointOverUI(double mx,double my) const {
    LayoutMetrics lm = layout();
    if (my >= lm.winH - lm.topBarH()) return true; // top bar
    if (mx < lm.leftPanelW() && my >= lm.statusH() && my < lm.winH - lm.topBarH()) return true;
    if (mx >= lm.rightPanelX0() && my >= lm.statusH() && my < lm.winH - lm.topBarH()) return true;
    if (my < lm.statusH()) return true;
    if (_fileDialog.isVisible()) return true;
    return false;
}

void UIManager::render(){
    if (!_renderer || !_editor) return;
    LayoutMetrics lm = layout();

    // Background for top areas already drawn by caller? UIManager draws all UI backgrounds
    drawUIRect(*_renderer, 0, lm.winH - lm.topBarH(), lm.winW, lm.topBarH(), 0.13,0.14,0.18,1.0);
    drawUIRectOutline(*_renderer, 0, lm.winH - lm.topBarH(), lm.winW, lm.topBarH(), 0.22,0.23,0.28,1,1);
    _menuBar.render(*_renderer, lm, _openMenu);
    {
        bool sim = _editor->isSimRunning();
        std::string title = sim ? "SIMULATING  -  [Space] to stop  |  [R] reset" : "EDITOR  -  Click & drag to design";
        double fs = lm.fontTiny();
        double tw=measureText(title, fs);
        double ty = lm.winH - lm.topBarH() + (lm.topBarH() - 7*fs)*0.5;
        drawText(*_renderer, lm.winW - tw - lm.wPct(10), ty, fs, title, 0.54,0.55,0.60,1);
    }

    // Left panel – parts library replaces old toolbar
    _libraryPanel.render(*_renderer, lm, _editor->getTool(), _editor->isSimRunning());

    drawUIRect(*_renderer, lm.winW - lm.rightPanelW(), lm.statusH(), lm.rightPanelW(), lm.winH - lm.topBarH() - lm.statusH(), 0.13,0.14,0.18,1.0);
    drawUIRectOutline(*_renderer, lm.winW - lm.rightPanelW(), lm.statusH(), lm.rightPanelW(), lm.winH - lm.topBarH() - lm.statusH(), 0.22,0.23,0.28,1,1);
    _propertiesPanel.render(*_renderer, lm, *_editor);

    drawUIRect(*_renderer, 0, 0, lm.winW, lm.statusH(), 0.11,0.12,0.15,1.0);
    _statusBar.render(*_renderer, lm, *_editor);

    if (_openMenu!=OpenMenu::None){
        _menuBar.renderDropdown(*_renderer, lm, _openMenu, _editor->isSimRunning());
    }
    if (_fileDialog.isVisible()) _fileDialog.render(*_renderer, lm);
}

} // namespace mech
