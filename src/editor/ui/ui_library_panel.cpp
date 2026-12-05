#include "editor/ui/ui_library_panel.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cctype>

namespace mech {

LibraryPanel::LibraryPanel(){
    buildDefaultCategories();
}

void LibraryPanel::buildDefaultCategories(){
    _categories.clear();
    _collapsed.clear();
    LibraryCategory bodies; bodies.name = "Bodies";
    bodies.items.push_back(LibraryItem{"box", "Box", "Rectangular rigid body", "Bodies", Tool::AddBox, "B"});
    bodies.items.push_back(LibraryItem{"circle", "Circle", "Round rigid body", "Bodies", Tool::AddCircle, "C"});
    LibraryCategory joints; joints.name = "Joints";
    joints.items.push_back(LibraryItem{"joint", "Hinge Joint", "Connect two bodies", "Joints", Tool::AddJoint, "J"});
    LibraryCategory actuators; actuators.name = "Actuators";
    actuators.items.push_back(LibraryItem{"thruster", "Thruster", "Directional force emitter", "Actuators", Tool::AddThruster, "T"});
    LibraryCategory tools; tools.name = "Tools";
    tools.items.push_back(LibraryItem{"select", "Select / Move", "Click & drag to select", "Tools", Tool::Select, "V"});
    LibraryCategory sensors; sensors.name = "Sensors";
    sensors.items.push_back(LibraryItem{"contact_sensor", "Contact Sensor", "Circle contact sensor", "Sensors", Tool::AddSensor, "X"});
    _categories.push_back(std::move(bodies));
    _categories.push_back(std::move(joints));
    _categories.push_back(std::move(actuators));
    _categories.push_back(std::move(tools));
    _categories.push_back(std::move(sensors));
    for (auto& c : _categories) _collapsed[c.name] = false;
}

std::string LibraryPanel::lower(const std::string& s) const {
    std::string out=s;
    for (auto& ch : out) ch = std::tolower((unsigned char)ch);
    return out;
}
bool LibraryPanel::matchesSearch(const LibraryItem& it, const std::string& qLower) const {
    if (qLower.empty()) return true;
    std::string lbl = lower(it.label);
    std::string desc = lower(it.description);
    std::string cat = lower(it.category);
    std::string id = lower(it.id);
    return lbl.find(qLower)!=std::string::npos || desc.find(qLower)!=std::string::npos || cat.find(qLower)!=std::string::npos || id.find(qLower)!=std::string::npos;
}

UIRect LibraryPanel::searchFieldRect(const LayoutMetrics& layout) const {
    return LibraryLayout::searchFieldRect(layout);
}

double LibraryPanel::contentHeight(const LayoutMetrics& layout) const {
    return LibraryLayout::contentHeight(layout, _categories, _collapsed, _searchQuery);
}

void LibraryPanel::render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning) {
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    double pyTop = layout.topBarY0();
    double panelY0 = layout.statusH();
    double panelH = layout.winH - layout.topBarH() - layout.statusH();

    drawUIRect(renderer, px, panelY0, pw, panelH, Theme::PanelBgR, Theme::PanelBgG, Theme::PanelBgB, 1.0);
    drawUIRectOutline(renderer, px, panelY0, pw, panelH, Theme::PanelBorderR, Theme::PanelBorderG, Theme::PanelBorderB,1,1);

    double curY = pyTop - layout.gapL() - layout.gapS();
    drawText(renderer, px+layout.wPct(10), curY, layout.fontTitle(), "Parts Library", 0.95,0.96,0.98,1);
    curY -= layout.gapXS();
    drawUILine(renderer, px+layout.wPct(8), curY, px+pw-layout.wPct(8), curY, 0.22,0.23,0.27,1,1);
    curY -= layout.gapM();
    drawText(renderer, px+layout.wPct(8), curY, layout.fontSmall(), "Search:", 0.68,0.70,0.74,1);
    curY -= layout.gapM() + layout.gapS();

    // Use single source layout for everything below
    auto lyt = LibraryLayout::build(layout, _categories, _collapsed, _searchQuery, _scrollOffset);
    // update clamped scroll
    _scrollOffset = lyt.scroll;

    UIRect field = lyt.searchField;
    {
        std::string displayValue = _searchQuery;
        bool active = _editingSearch;
        std::string shown = active ? _searchEditBuf : displayValue;
        bool isPlaceholder = shown.empty() && !active;
        if (isPlaceholder) shown = "Filter parts...";
        double bgR=Theme::FieldBgR,bgG=Theme::FieldBgG,bgB=Theme::FieldBgB;
        double br=Theme::FieldBorderR,bg2=Theme::FieldBorderG,bb2=Theme::FieldBorderB;
        if (active){ bgR=Theme::FieldActiveR; bgG=Theme::FieldActiveG; bgB=Theme::FieldActiveB; br=Theme::FieldActiveBorderR; bg2=Theme::FieldActiveBorderG; bb2=Theme::FieldActiveBorderB; }
        drawUIRect(renderer, field.x, field.y, field.w, field.h, bgR,bgG,bgB,1);
        drawUIRectOutline(renderer, field.x, field.y, field.w, field.h, br,bg2,bb2,1,1);
        std::string disp = active ? _searchEditBuf : displayValue;
        if (active && ((int)(glfwGetTime()*2)%2==0)) disp += "|";
        if (disp.empty() && !active) disp = "Filter parts...";
        double scale = layout.fontSmall();
        double maxW = field.w - 8;
        double tw = measureText(disp, scale);
        if (tw > maxW){ while (disp.size()>1 && measureText(disp,scale)>maxW) disp.erase(0,1); }
        double alphaCol = (isPlaceholder?0.45:0.9);
        drawText(renderer, field.x+layout.wPct(4), field.y + (field.h - 7*scale)*0.5, scale, disp, alphaCol,0.92,0.95,1.0);
        if (!_searchQuery.empty()){
            UIRect clearBtn = lyt.clearButton;
            drawText(renderer, clearBtn.x+layout.wPct(2), clearBtn.y+layout.hPct(2), layout.fontSmall(), "x", 0.6,0.6,0.65,1);
        }
    }

    // Draw categories/rows from layout
    for (auto& cat : lyt.categories) {
        if (cat.headerVisible) {
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY = layout.winH - my;
            bool hov = cat.headerRect.contains(mx, uiY) && mx < px+pw && uiY < lyt.contentTopY && uiY > lyt.contentBottomY;
            if (hov) drawUIRect(renderer, cat.headerRect.x, cat.headerRect.y, cat.headerRect.w, cat.headerRect.h, 0.205,0.215,0.28,1);
            else drawUIRect(renderer, cat.headerRect.x, cat.headerRect.y, cat.headerRect.w, cat.headerRect.h, 0.185,0.195,0.255,1);
            std::string arrow = cat.collapsed ? ">" : "v";
            drawText(renderer, cat.headerRect.x+layout.wPct(4), cat.headerRect.y + (cat.headerRect.h - 7*layout.fontSmall())*0.5, layout.fontSmall(), arrow, 0.68,0.70,0.74,1);
            drawText(renderer, cat.headerRect.x+layout.wPct(14), cat.headerRect.y + (cat.headerRect.h - 7*layout.fontSmall())*0.5, layout.fontSmall(), cat.name + " ("+std::to_string(cat.items.size())+")", 0.88,0.90,0.96,1);
            drawUILine(renderer, cat.headerRect.x, cat.headerRect.y, cat.headerRect.x+cat.headerRect.w, cat.headerRect.y, Theme::SubBorderR, Theme::SubBorderG, Theme::SubBorderB,1,0.8);
        }
        if (cat.collapsed) continue;
        for (size_t i=0;i<cat.items.size();++i) {
            const LibraryItem& it = *cat.items[i];
            UIRect row = cat.rowRects[i];
            bool rowVisible = cat.rowVisible[i];
            if (!rowVisible) continue;
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY = layout.winH - my;
            bool hover = row.contains(mx, uiY) && mx < px+pw && uiY < lyt.contentTopY && uiY > lyt.contentBottomY;
            bool isActive = (!isSimRunning && it.tool == currentTool);
            if (isActive){
                drawUIRect(renderer, row.x, row.y, row.w, row.h, Theme::BtnActiveR, Theme::BtnActiveG, Theme::BtnActiveB,1);
            } else if (hover){
                drawUIRect(renderer, row.x, row.y, row.w, row.h, Theme::BtnHoverR, Theme::BtnHoverG, Theme::BtnHoverB,1);
            } else {
                drawUIRect(renderer, row.x, row.y, row.w, row.h, Theme::PanelBg2R, Theme::PanelBg2G, Theme::PanelBg2B,1);
            }
            drawUIRectOutline(renderer, row.x, row.y, row.w, row.h, Theme::BtnBorderR, Theme::BtnBorderG, Theme::BtnBorderB,0.9,1);
            double iconColR=0.6, iconColG=0.65, iconColB=0.75;
            if (it.id=="box") { iconColR=0.45; iconColG=0.7; iconColB=0.88; }
            else if (it.id=="circle") { iconColR=0.88; iconColG=0.58; iconColB=0.42; }
            else if (it.id=="joint") { iconColR=0.88; iconColG=0.82; iconColB=0.22; }
            else if (it.id=="thruster") { iconColR=0.88; iconColG=0.35; iconColB=0.16; }
            else if (it.id=="select") { iconColR=0.58; iconColG=0.82; iconColB=0.52; }
            else if (it.id=="contact_sensor") { iconColR=0.9; iconColG=0.7; iconColB=0.3; }
            drawUIRect(renderer, row.x+layout.wPct(4), row.y + (row.h - layout.hPct(10))*0.5, layout.wPct(9), layout.hPct(9), iconColR,iconColG,iconColB,1);
            drawText(renderer, row.x+layout.wPct(18), row.y + row.h - 7*layout.fontSmall() - layout.hPct(2), layout.fontSmall(), it.label, 0.92,0.93,0.96,1);
            if (!it.shortcut.empty()){
                std::string sc = "["+it.shortcut+"]";
                double fs = layout.fontTiny();
                double tw = measureText(sc, fs);
                drawText(renderer, row.x+row.w - tw - layout.wPct(4), row.y + (row.h - 7*fs)*0.5 + layout.hPct(1), fs, sc, 0.58,0.60,0.66,1);
            }
            drawText(renderer, row.x+layout.wPct(18), row.y + layout.gapXS(), layout.fontTiny(), it.description, 0.53,0.55,0.60,1);
        }
    }

    if (lyt.contentTopY - lyt.finalY < lyt.visibleH){
        drawText(renderer, px+layout.wPct(8), panelY0+layout.gapS(), layout.fontTiny(), "Click to select tool", 0.44,0.45,0.51,1);
    }
    if (lyt.hasScrollbar){
        drawUIRect(renderer, lyt.scrollbarThumb.x, lyt.scrollbarThumb.y, lyt.scrollbarThumb.w, lyt.scrollbarThumb.h, 0.32,0.33,0.38,1);
    }
}

bool LibraryPanel::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout){
    (void)mods;
    if (button!=GLFW_MOUSE_BUTTON_LEFT || action!=GLFW_PRESS) return false;
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    if (mx < px || mx > px+pw) return false;
    double uiY = layout.winH - my;
    double panelY0 = layout.statusH();
    double pyTop = layout.topBarY0();
    if (uiY < panelY0 || uiY > pyTop) return false;

    auto lyt = LibraryLayout::build(layout, _categories, _collapsed, _searchQuery, _scrollOffset);
    _scrollOffset = lyt.scroll;

    if (lyt.searchField.contains(mx, uiY)){
        _editingSearch = true;
        _searchEditBuf = _searchQuery;
        return true;
    }
    if (lyt.hasClear && lyt.clearButton.contains(mx, uiY)){
        _searchQuery.clear();
        _searchEditBuf.clear();
        _editingSearch=false;
        _scrollOffset=0;
        return true;
    }
    if (_editingSearch){
        _searchQuery = _searchEditBuf;
        _editingSearch = false;
        // rebuild after commit to get fresh layout for hit test
        lyt = LibraryLayout::build(layout, _categories, _collapsed, _searchQuery, _scrollOffset);
        _scrollOffset = lyt.scroll;
    }

    for (auto& cat : lyt.categories){
        if (cat.headerVisible && cat.headerRect.contains(mx, uiY)){
            bool isSearching = !_searchQuery.empty();
            if (!isSearching){
                _collapsed[cat.name] = !cat.collapsed;
            }
            return true;
        }
        if (cat.collapsed) continue;
        for (size_t i=0;i<cat.items.size();++i){
            if (!cat.rowVisible[i]) continue;
            UIRect row = cat.rowRects[i];
            if (row.contains(mx, uiY)){
                const LibraryItem* itPtr = cat.items[i];
                if (!itPtr->isAction){
                    editor.setTool(itPtr->tool);
                }
                return true;
            }
        }
    }
    return true;
}

bool LibraryPanel::handleKey(int key,int scancode,int action,int mods){
    (void)scancode; (void)mods;
    if (!_editingSearch) return false;
    if (action!=GLFW_PRESS && action!=GLFW_REPEAT) return false;
    if (key==GLFW_KEY_ENTER || key==GLFW_KEY_KP_ENTER){
        _searchQuery = _searchEditBuf;
        _editingSearch = false;
        _scrollOffset=0;
        return true;
    } else if (key==GLFW_KEY_ESCAPE){
        _editingSearch=false;
        _searchEditBuf = _searchQuery;
        return true;
    } else if (key==GLFW_KEY_BACKSPACE){
        if (!_searchEditBuf.empty()) _searchEditBuf.pop_back();
        _searchQuery = _searchEditBuf;
        return true;
    }
    return true;
}
bool LibraryPanel::handleChar(unsigned int cp){
    if (!_editingSearch) return false;
    if (cp>=32 && cp<127){
        _searchEditBuf.push_back((char)cp);
        _searchQuery = _searchEditBuf;
        return true;
    }
    return true;
}
bool LibraryPanel::handleScroll(double xoff,double yoff,double mx,double my, const LayoutMetrics& layout){
    (void)xoff;
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    double panelY0 = layout.statusH();
    double pyTop = layout.topBarY0();
    double uiY = layout.winH - my;
    if (mx < px || mx > px+pw || uiY < panelY0 || uiY > pyTop) return false;
    auto lyt = LibraryLayout::build(layout, _categories, _collapsed, _searchQuery, _scrollOffset);
    _scrollOffset -= yoff * layout.gapXL();
    if (_scrollOffset < 0) _scrollOffset = 0;
    if (_scrollOffset > lyt.maxScroll) _scrollOffset = lyt.maxScroll;
    return true;
}

} // namespace mech
