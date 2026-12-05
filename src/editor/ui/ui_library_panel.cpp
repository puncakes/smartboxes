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
    // Bodies
    LibraryCategory bodies; bodies.name = "Bodies";
    bodies.items.push_back(LibraryItem{"box", "Box", "Rectangular rigid body", "Bodies", Tool::AddBox, "B"});
    bodies.items.push_back(LibraryItem{"circle", "Circle", "Round rigid body", "Bodies", Tool::AddCircle, "C"});
    // Joints
    LibraryCategory joints; joints.name = "Joints";
    joints.items.push_back(LibraryItem{"joint", "Hinge Joint", "Connect two bodies", "Joints", Tool::AddJoint, "J"});
    // Actuators
    LibraryCategory actuators; actuators.name = "Actuators";
    actuators.items.push_back(LibraryItem{"thruster", "Thruster", "Directional force emitter", "Actuators", Tool::AddThruster, "T"});
    // Tools
    LibraryCategory tools; tools.name = "Tools";
    tools.items.push_back(LibraryItem{"select", "Select / Move", "Click & drag to select", "Tools", Tool::Select, "V"});
    // We keep Select here for discoverability

    // Sensors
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
    double px = layout.leftPanelX0();
    double pyTop = layout.topBarY0();
    double titleY = pyTop - layout.gapL() - layout.gapS();
    double afterTitle = titleY - layout.gapXS() - layout.gapM();
    double searchLabelY = afterTitle;
    double fieldY = searchLabelY - layout.gapM() - layout.gapS();
    // Must match render(): field drawn at curY - layout.hPct(2)
    return UIRect{px+layout.wPct(8), fieldY - layout.hPct(2), layout.leftPanelW()-layout.wPct(16), layout.fieldH()};
}

double LibraryPanel::contentHeight(const LayoutMetrics& layout) const {
    std::string qLower = lower(_searchQuery);
    double h = 0;
    for (auto& cat : _categories){
        int visible = 0;
        for (auto& it : cat.items) if (matchesSearch(it,qLower)) visible++;
        if (visible==0) continue;
        h += layout.headerH() + layout.gapXS();
        bool isSearching = !_searchQuery.empty();
        bool collapsed = _collapsed.count(cat.name) ? _collapsed.at(cat.name) : false;
        if (!collapsed || isSearching){
            h += visible * (layout.itemH() + layout.gapS());
        }
        h += layout.gapXS();
    }
    return h;
}

void LibraryPanel::render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning) {
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    double pyTop = layout.topBarY0();
    double panelY0 = layout.statusH();
    double panelH = layout.winH - layout.topBarH() - layout.statusH();

    // Panel background
    drawUIRect(renderer, px, panelY0, pw, panelH, Theme::PanelBgR, Theme::PanelBgG, Theme::PanelBgB, 1.0);
    drawUIRectOutline(renderer, px, panelY0, pw, panelH, Theme::PanelBorderR, Theme::PanelBorderG, Theme::PanelBorderB,1,1);

    double curY = pyTop - layout.gapL() - layout.gapS();
    drawText(renderer, px+layout.wPct(10), curY, layout.fontTitle(), "Parts Library", 0.95,0.96,0.98,1);
    curY -= layout.gapXS();
    drawUILine(renderer, px+layout.wPct(8), curY, px+pw-layout.wPct(8), curY, 0.22,0.23,0.27,1,1);
    curY -= layout.gapM();
    drawText(renderer, px+layout.wPct(8), curY, layout.fontSmall(), "Search:", 0.68,0.70,0.74,1);
    curY -= layout.gapM() + layout.gapS();
    // Search field
    UIRect field{px+layout.wPct(8), curY - layout.hPct(2), pw - layout.wPct(16), layout.hPct(18)};
    {
        std::string displayValue = _searchQuery;
        bool active = _editingSearch;
        // When editing, show edit buffer
        std::string shown = active ? _searchEditBuf : displayValue;
        // placeholder when empty and not editing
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
            UIRect clearBtn{field.x+field.w - layout.wPct(18), field.y+layout.hPct(2), layout.wPct(14), layout.hPct(14)};
            drawText(renderer, clearBtn.x+layout.wPct(2), clearBtn.y+layout.hPct(2), layout.fontSmall(), "x", 0.6,0.6,0.65,1);
        }
    }
    curY -= layout.gapXL();

    double contentTopY = curY;
    double contentBottomY = panelY0 + layout.gapS();
    double visibleH = contentTopY - contentBottomY;
    if (visibleH < 10) visibleH = 10;

    double scroll = _scrollOffset;
    double totalH = contentHeight(layout);
    double maxScroll = std::max(0.0, totalH - visibleH + layout.gapS());
    if (scroll > maxScroll) scroll = maxScroll;
    if (scroll < 0) scroll = 0;
    _scrollOffset = scroll;

    curY -= scroll;

    std::string qLower = lower(_searchQuery);
    bool isSearching = !_searchQuery.empty();

    for (auto& cat : _categories){
        std::vector<const LibraryItem*> visibleItems;
        for (auto& it : cat.items) if (matchesSearch(it, qLower)) visibleItems.push_back(&it);
        if (visibleItems.empty()) continue;

        bool collapsed = _collapsed.count(cat.name) ? _collapsed.at(cat.name) : false;
        if (isSearching) collapsed = false;

        UIRect header{px+layout.wPct(6), curY - layout.gapXS(), pw - layout.wPct(12), layout.headerH()};
        bool headerVisible = (header.y + header.h >= contentBottomY && header.y <= contentTopY);
        if (headerVisible){
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY = layout.winH - my;
            bool hov = header.contains(mx, uiY) && mx < px+pw && uiY < contentTopY && uiY > contentBottomY;
            if (hov) drawUIRect(renderer, header.x, header.y, header.w, header.h, 0.205,0.215,0.28,1);
            else drawUIRect(renderer, header.x, header.y, header.w, header.h, 0.185,0.195,0.255,1);
            std::string arrow = collapsed ? ">" : "v";
            drawText(renderer, header.x+layout.wPct(4), header.y + (header.h - 7*layout.fontSmall())*0.5, layout.fontSmall(), arrow, 0.68,0.70,0.74,1);
            drawText(renderer, header.x+layout.wPct(14), header.y + (header.h - 7*layout.fontSmall())*0.5, layout.fontSmall(), cat.name + " ("+std::to_string(visibleItems.size())+")", 0.88,0.90,0.96,1);
            drawUILine(renderer, header.x, header.y, header.x+header.w, header.y, Theme::SubBorderR, Theme::SubBorderG, Theme::SubBorderB,1,0.8);
        }
        curY -= layout.headerH() + layout.gapXS();
        if (collapsed) {
            curY -= layout.gapXS();
            continue;
        }
        for (auto* itPtr : visibleItems){
            const LibraryItem& it = *itPtr;
            UIRect row{px+layout.wPct(8), curY - layout.gapXS(), pw - layout.wPct(16), layout.itemH()};
            bool rowVisible = (row.y + row.h >= contentBottomY && row.y <= contentTopY);
            if (!rowVisible){ curY -= layout.itemH() + layout.gapS(); continue; }

            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY = layout.winH - my;
            bool hover = row.contains(mx, uiY) && mx < px+pw && uiY < contentTopY && uiY > contentBottomY;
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

            curY -= layout.itemH() + layout.gapS();
        }
        curY -= layout.gapXS();
        if (curY < contentBottomY - layout.gapXL()) break;
    }

    if (contentTopY - curY < visibleH){
        drawText(renderer, px+layout.wPct(8), panelY0+layout.gapS(), layout.fontTiny(), "Click to select tool", 0.44,0.45,0.51,1);
    }
    if (totalH > visibleH){
        double thumbH = visibleH * (visibleH/totalH);
        if (thumbH < layout.hPct(10)) thumbH = layout.hPct(10);
        double thumbY = contentTopY - (scroll / maxScroll) * (visibleH - thumbH) - thumbH;
        if (maxScroll < 1e-6) thumbY = contentTopY - thumbH;
        drawUIRect(renderer, px+pw - layout.wPct(3.5), thumbY, layout.wPct(1.8), thumbH, 0.32,0.33,0.38,1);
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
    if (uiY < panelY0 || uiY > pyTop) return false; // allow topBar handled elsewhere

    UIRect field = searchFieldRect(layout);
    if (field.contains(mx, uiY)){
        _editingSearch = true;
        _searchEditBuf = _searchQuery;
        return true;
    }
    // Clear button inside field
    if (!_searchQuery.empty()){
        UIRect clearBtn{field.x+field.w - layout.wPct(18), field.y+layout.hPct(2), layout.wPct(14), layout.hPct(14)};
        if (clearBtn.contains(mx, uiY)){
            _searchQuery.clear();
            _searchEditBuf.clear();
            _editingSearch=false;
            _scrollOffset=0;
            return true;
        }
    }
    // If clicking elsewhere in left panel while editing search, blur (commit)
    if (_editingSearch){
        // commit edit: _searchQuery = editBuf
        _searchQuery = _searchEditBuf;
        _editingSearch = false;
        // don't return yet – allow category/item clicks below to also process (but commit first)
        // continue to categories handling; but if click was not on field, we already updated query
    }

    double pyTop2 = pyTop;
    double titleY2 = pyTop2 - layout.gapL() - layout.gapS();
    double afterTitle2 = titleY2 - layout.gapXS() - layout.gapM();
    double searchLabelY = afterTitle2;
    double contentTopY = searchLabelY - layout.gapM() - layout.gapS() - layout.gapXL();
    double contentBottomY = panelY0 + layout.gapS();
    double totalH = contentHeight(layout);
    double visibleH = contentTopY - contentBottomY;
    double maxScroll = std::max(0.0, totalH - visibleH + layout.gapS());
    double scroll = std::clamp(_scrollOffset, 0.0, maxScroll);
    double curY = contentTopY - scroll;

    std::string qLower = lower(_searchQuery);
    bool isSearching = !_searchQuery.empty();

    for (auto& cat : _categories){
        std::vector<const LibraryItem*> visibleItems;
        for (auto& it : cat.items) if (matchesSearch(it, qLower)) visibleItems.push_back(&it);
        if (visibleItems.empty()) continue;
        bool collapsed = _collapsed[cat.name];
        if (isSearching) collapsed = false;

        UIRect header{px+layout.wPct(6), curY - layout.gapXS(), pw - layout.wPct(12), layout.headerH()};
        bool headerVisible = (header.y + header.h >= contentBottomY && header.y <= contentTopY);
        if (headerVisible && header.contains(mx, uiY)){
            if (!isSearching){
                _collapsed[cat.name] = !collapsed;
            }
            return true;
        }
        curY -= layout.headerH() + layout.gapXS();
        if (collapsed && !isSearching){
            curY -= layout.gapXS();
            continue;
        }
        for (auto* itPtr : visibleItems){
            UIRect row{px+layout.wPct(8), curY - layout.gapXS(), pw - layout.wPct(16), layout.itemH()};
            bool rowVisible = (row.y + row.h >= contentBottomY && row.y <= contentTopY);
            if (!rowVisible){ curY -= layout.itemH() + layout.gapS(); continue; }
            if (row.contains(mx, uiY)){
                if (itPtr->isAction){
                } else {
                    editor.setTool(itPtr->tool);
                }
                return true;
            }
            curY -= layout.itemH() + layout.gapS();
        }
        curY -= layout.gapXS();
        if (curY < contentBottomY - layout.gapXL()) break;
    }
    // Any other click in left panel consumes to prevent canvas passthrough, but not editing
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
        _searchQuery = _searchEditBuf; // live update
        return true;
    }
    return true; // consume other keys while editing? let char handle
}
bool LibraryPanel::handleChar(unsigned int cp){
    if (!_editingSearch) return false;
    if (cp>=32 && cp<127){
        _searchEditBuf.push_back((char)cp);
        _searchQuery = _searchEditBuf; // live filter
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
    double totalH = contentHeight(layout);
    double titleY = pyTop - layout.gapL() - layout.gapS();
    double afterTitle = titleY - layout.gapXS() - layout.gapM();
    double searchLabelY = afterTitle;
    double contentTopY = searchLabelY - layout.gapM() - layout.gapS() - layout.gapXL();
    double visibleH = contentTopY - (panelY0 + layout.gapS());
    double maxScroll = std::max(0.0, totalH - visibleH + layout.gapS());
    _scrollOffset -= yoff * layout.gapXL();
    // yoff positive = scroll up -> content goes down -> scroll decreases
    if (_scrollOffset < 0) _scrollOffset = 0;
    if (_scrollOffset > maxScroll) _scrollOffset = maxScroll;
    return true;
}

} // namespace mech
