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

    _categories.push_back(std::move(bodies));
    _categories.push_back(std::move(joints));
    _categories.push_back(std::move(actuators));
    _categories.push_back(std::move(tools));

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
    // geometry mirrors render: after title + line + search label
    double curY = pyTop - layout.hPct(26) - layout.hPct(6) - layout.hPct(18); // after title area, before search label
    // Actually we will compute exactly as render does; for hit test we approximate same calc
    // Render does: title at curY = pyTop-26, line, curY-=18, then search label at curY, field at curY-2
    double titleY = pyTop - layout.hPct(26);
    double afterTitle = titleY - layout.hPct(6) - layout.hPct(18);
    double searchLabelY = afterTitle; // label "Search:"
    // field is at searchLabelY - hPct(20) ??? Let's keep consistent with render below
    // We'll define fieldRect relative to searchLabelY
    double fieldY = searchLabelY - layout.hPct(18);
    (void)curY;
    // field spans panel width with padding
    return UIRect{px+layout.wPct(8), fieldY - layout.hPct(2), layout.leftPanelW()-layout.wPct(16), layout.hPct(18)};
}

double LibraryPanel::contentHeight(const LayoutMetrics& layout) const {
    // total height of categories + items (without scroll)
    std::string qLower = lower(_searchQuery);
    double h = 0;
    // header heights are outside scroll? Search field + gaps account before scroll
    // For content we count category headers + items
    for (auto& cat : _categories){
        // count visible items
        int visible = 0;
        for (auto& it : cat.items) if (matchesSearch(it,qLower)) visible++;
        if (visible==0) continue;
        h += layout.hPct(18); // category header (16 + gap)
        bool isSearching = !_searchQuery.empty();
        bool collapsed = _collapsed.count(cat.name) ? _collapsed.at(cat.name) : false;
        if (!collapsed || isSearching){
            h += visible * layout.hPct(28); // each item ~ 28
        }
        h += layout.hPct(4);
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

    double curY = pyTop - layout.hPct(26);
    drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.6), "Parts Library", 0.95,0.96,0.98,1);
    curY -= layout.hPct(6);
    drawUILine(renderer, px+layout.wPct(8), curY, px+pw-layout.wPct(8), curY, 0.25,0.26,0.32,1,1);
    curY -= layout.hPct(18);
    drawText(renderer, px+layout.wPct(8), curY, layout.scaledText(1.25), "Search:", 0.7,0.71,0.76,1);
    curY -= layout.hPct(18);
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
        else if (field.contains(layout.wPct(0), layout.hPct(0))) { /* hover handled in drawTextField */ }
        drawUIRect(renderer, field.x, field.y, field.w, field.h, bgR,bgG,bgB,1);
        drawUIRectOutline(renderer, field.x, field.y, field.w, field.h, br,bg2,bb2,1,1);
        std::string disp = active ? _searchEditBuf : displayValue;
        if (active && ((int)(glfwGetTime()*2)%2==0)) disp += "|";
        if (disp.empty() && !active) disp = "Filter parts...";
        double scale=1.35;
        double maxW = field.w - 6;
        double tw = measureText(disp, scale);
        if (tw > maxW){ while (disp.size()>1 && measureText(disp,scale)>maxW) disp.erase(0,1); }
        double alphaCol = (isPlaceholder?0.45:0.9);
        drawText(renderer, field.x+layout.wPct(4), field.y+layout.hPct(4), scale, disp, alphaCol,0.92,0.95,1.0);
        // clear button when query non-empty and not editing? Show X
        if (!_searchQuery.empty()){
            UIRect clearBtn{field.x+field.w - layout.wPct(18), field.y+layout.hPct(2), layout.wPct(14), layout.hPct(14)};
            // draw X as text
            drawText(renderer, clearBtn.x+layout.wPct(2), clearBtn.y+layout.hPct(2), layout.scaledText(1.3), "x", 0.6,0.6,0.65,1);
            // hit test will be in mouse handler
        }
    }
    curY -= layout.hPct(22);

    // Scroll clip region: we will scissors via checking curY bounds before drawing each item
    // Compute visible area: from panelY0+8 to curY (top of content)
    double contentTopY = curY;
    double contentBottomY = panelY0 + layout.hPct(8);
    double visibleH = contentTopY - contentBottomY;
    if (visibleH < 10) visibleH = 10;

    // Enable scissor for content? renderer doesn't expose scissor directly but we can clip manually by checking curY
    // We'll apply scrollOffset: content is shifted up by scrollOffset
    double scroll = _scrollOffset;
    // Clamp scroll already in handleScroll; recompute max
    double totalH = contentHeight(layout);
    double maxScroll = std::max(0.0, totalH - visibleH + layout.hPct(8));
    if (scroll > maxScroll) scroll = maxScroll;
    if (scroll < 0) scroll = 0;
    _scrollOffset = scroll;

    curY -= scroll; // shift start for scroll

    std::string qLower = lower(_searchQuery);
    bool isSearching = !_searchQuery.empty();

    for (auto& cat : _categories){
        // gather visible items
        std::vector<const LibraryItem*> visibleItems;
        for (auto& it : cat.items) if (matchesSearch(it, qLower)) visibleItems.push_back(&it);
        if (visibleItems.empty()) continue;

        bool collapsed = _collapsed.count(cat.name) ? _collapsed.at(cat.name) : false;
        if (isSearching) collapsed = false; // auto-expand when searching

        // Category header
        UIRect header{px+layout.wPct(6), curY - layout.hPct(2), pw - layout.wPct(12), layout.hPct(16)};
        // Only draw if within visible bounds
        bool headerVisible = (header.y + header.h >= contentBottomY && header.y <= contentTopY);
        if (headerVisible){
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY = layout.winH - my;
            bool hov = header.contains(mx, uiY) && mx < px+pw && (layout.winH - my) < contentTopY && (layout.winH - my) > contentBottomY;
            if (hov) drawUIRect(renderer, header.x, header.y, header.w, header.h, 0.20,0.21,0.28,1);
            else drawUIRect(renderer, header.x, header.y, header.w, header.h, 0.19,0.20,0.27,1);
            std::string arrow = collapsed ? ">" : "v";
            drawText(renderer, header.x+layout.wPct(4), header.y+layout.hPct(4), layout.scaledText(1.3), arrow, 0.7,0.71,0.76,1);
            drawText(renderer, header.x+layout.wPct(14), header.y+layout.hPct(4), layout.scaledText(1.3), cat.name + " ("+std::to_string(visibleItems.size())+")", 0.9,0.92,0.98,1);
            // subtle divider
            drawUILine(renderer, header.x, header.y, header.x+header.w, header.y, 0.22,0.23,0.30,1,0.8);
        }
        curY -= layout.hPct(18);
        if (collapsed) {
            curY -= layout.hPct(2);
            continue;
        }
        // Items
        for (auto* itPtr : visibleItems){
            const LibraryItem& it = *itPtr;
            UIRect row{px+layout.wPct(8), curY - layout.hPct(2), pw - layout.wPct(16), layout.hPct(24)};
            bool rowVisible = (row.y + row.h >= contentBottomY && row.y <= contentTopY);
            if (!rowVisible){ curY -= layout.hPct(28); continue; }

            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY = layout.winH - my;
            bool hover = row.contains(mx, uiY) && mx < px+pw && uiY < contentTopY && uiY > contentBottomY;
            bool isActive = (!isSimRunning && it.tool == currentTool);
            // bg
            if (isActive){
                drawUIRect(renderer, row.x, row.y, row.w, row.h, Theme::BtnActiveR, Theme::BtnActiveG, Theme::BtnActiveB,1);
            } else if (hover){
                drawUIRect(renderer, row.x, row.y, row.w, row.h, Theme::BtnHoverR, Theme::BtnHoverG, Theme::BtnHoverB,1);
            } else {
                drawUIRect(renderer, row.x, row.y, row.w, row.h, 0.16,0.17,0.22,1);
            }
            drawUIRectOutline(renderer, row.x, row.y, row.w, row.h, Theme::BtnBorderR, Theme::BtnBorderG, Theme::BtnBorderB,0.85,1);

            // Icon square on left
            double iconColR=0.6, iconColG=0.65, iconColB=0.75;
            if (it.id=="box") { iconColR=0.45; iconColG=0.7; iconColB=0.9; }
            else if (it.id=="circle") { iconColR=0.9; iconColG=0.6; iconColB=0.45; }
            else if (it.id=="joint") { iconColR=0.9; iconColG=0.85; iconColB=0.2; }
            else if (it.id=="thruster") { iconColR=0.9; iconColG=0.35; iconColB=0.15; }
            else if (it.id=="select") { iconColR=0.6; iconColG=0.85; iconColB=0.5; }
            drawUIRect(renderer, row.x+layout.wPct(4), row.y+layout.hPct(6), layout.wPct(10), layout.hPct(10), iconColR,iconColG,iconColB,1);

            // Label
            drawText(renderer, row.x+layout.wPct(18), row.y+layout.hPct(12), layout.scaledText(1.35), it.label, 0.92,0.93,0.96,1);
            // shortcut badge on right
            if (!it.shortcut.empty()){
                std::string sc = "["+it.shortcut+"]";
                double tw = measureText(sc, layout.scaledText(1.15));
                drawText(renderer, row.x+row.w - tw - layout.wPct(4), row.y+layout.hPct(12), layout.scaledText(1.15), sc, 0.6,0.62,0.68,1);
            }
            // description second line
            drawText(renderer, row.x+layout.wPct(18), row.y+layout.hPct(3), layout.scaledText(1.0), it.description, 0.55,0.57,0.62,1);

            curY -= layout.hPct(28);
        }
        curY -= layout.hPct(4);
        if (curY < contentBottomY - layout.hPct(20)) break; // out of view
    }

    // hint at bottom
    if (contentTopY - curY < visibleH){
        drawText(renderer, px+layout.wPct(8), panelY0+layout.hPct(6), layout.scaledText(1.1), "Click to select tool", 0.45,0.46,0.52,1);
    }
    // scrollbar indicator if needed
    if (totalH > visibleH){
        double thumbH = visibleH * (visibleH/totalH);
        if (thumbH < layout.hPct(12)) thumbH = layout.hPct(12);
        double thumbY = contentTopY - (scroll / maxScroll) * (visibleH - thumbH) - thumbH;
        if (maxScroll < 1e-6) thumbY = contentTopY - thumbH;
        drawUIRect(renderer, px+pw - layout.wPct(4), thumbY, layout.wPct(2), thumbH, 0.32,0.33,0.38,1);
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

    // Search field
    UIRect field = searchFieldRect(layout);
    // Actually render: title curY=pyTop-26, afterTitle, searchLabel at curY=afterTitle, field at curY-2 with h 18
    double titleY = pyTop - layout.hPct(26);
    double afterTitle = titleY - layout.hPct(6) - layout.hPct(18);
    double searchLabelY = afterTitle;
    field = UIRect{px+layout.wPct(8), searchLabelY - layout.hPct(18) - layout.hPct(2), pw - layout.wPct(16), layout.hPct(18)};
    // Use our helper (consistent)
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

    // Categories and items – need to compute curY with scroll
    double contentTopY = searchLabelY - layout.hPct(18) - layout.hPct(22); // after field gap: render curY after field = searchLabelY -18 -22
    double contentBottomY = panelY0 + layout.hPct(8);
    double totalH = contentHeight(layout);
    double visibleH = contentTopY - contentBottomY;
    double maxScroll = std::max(0.0, totalH - visibleH + layout.hPct(8));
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

        UIRect header{px+layout.wPct(6), curY - layout.hPct(2), pw - layout.wPct(12), layout.hPct(16)};
        bool headerVisible = (header.y + header.h >= contentBottomY && header.y <= contentTopY);
        if (headerVisible && header.contains(mx, uiY)){
            if (!isSearching){
                _collapsed[cat.name] = !collapsed;
            }
            return true;
        }
        curY -= layout.hPct(18);
        if (collapsed && !isSearching){
            curY -= layout.hPct(2);
            continue;
        }
        for (auto* itPtr : visibleItems){
            UIRect row{px+layout.wPct(8), curY - layout.hPct(2), pw - layout.wPct(16), layout.hPct(24)};
            bool rowVisible = (row.y + row.h >= contentBottomY && row.y <= contentTopY);
            if (!rowVisible){ curY -= layout.hPct(28); continue; }
            if (row.contains(mx, uiY)){
                // Activate tool
                if (itPtr->isAction){
                    // e.g. delete?
                } else {
                    editor.setTool(itPtr->tool);
                }
                return true;
            }
            curY -= layout.hPct(28);
        }
        curY -= layout.hPct(4);
        if (curY < contentBottomY - layout.hPct(20)) break;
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
    double contentTopY = pyTop - layout.hPct(26) - layout.hPct(6) - layout.hPct(18) - layout.hPct(18) - layout.hPct(22);
    double visibleH = contentTopY - (panelY0 + layout.hPct(8));
    double maxScroll = std::max(0.0, totalH - visibleH + layout.hPct(8));
    _scrollOffset -= yoff * layout.hPct(20); // invert: scroll up (yoff +) goes down?
    // yoff positive = scroll up -> content goes down -> scroll decreases
    if (_scrollOffset < 0) _scrollOffset = 0;
    if (_scrollOffset > maxScroll) _scrollOffset = maxScroll;
    return true;
}

} // namespace mech
