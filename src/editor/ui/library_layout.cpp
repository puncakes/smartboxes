#include "editor/ui/library_layout.h"
#include <algorithm>
#include <cctype>

namespace mech {

std::string LibraryLayout::lower(const std::string& s) {
    std::string out = s;
    for (auto& ch : out) ch = std::tolower((unsigned char)ch);
    return out;
}

bool LibraryLayout::matchesSearch(const LibraryItem& it, const std::string& qLower) {
    if (qLower.empty()) return true;
    std::string lbl = lower(it.label);
    std::string desc = lower(it.description);
    std::string cat = lower(it.category);
    std::string id = lower(it.id);
    return lbl.find(qLower) != std::string::npos || desc.find(qLower) != std::string::npos ||
           cat.find(qLower) != std::string::npos || id.find(qLower) != std::string::npos;
}

UIRect LibraryLayout::searchFieldRect(const LayoutMetrics& lm) {
    double px = lm.leftPanelX0();
    double pyTop = lm.topBarY0();
    double curY = pyTop - lm.gapL() - lm.gapS();
    curY -= lm.gapXS();
    curY -= lm.gapM();
    curY -= lm.gapM() + lm.gapS();
    return UIRect{px + lm.wPct(8), curY - lm.hPct(2), lm.leftPanelW() - lm.wPct(16), lm.hPct(18)};
}

UIRect LibraryLayout::advancedToggleRect(const LayoutMetrics& lm) {
    const double px = lm.leftPanelX0(), pw = lm.leftPanelW();
    const double labelY = lm.topBarY0() - lm.gapL() - lm.gapS() - lm.gapXS() - lm.gapM();
    const double h = 7 * lm.fontSmall() + lm.hPct(6);
    const double w = pw * 0.48;
    return UIRect{px + pw - lm.wPct(8) - w, labelY + 3.5 * lm.fontSmall() - h * 0.5, w, h};
}

UIRect LibraryLayout::clearButtonRect(const LayoutMetrics& lm, const UIRect& field) {
    return UIRect{field.x + field.w - lm.wPct(18), field.y + lm.hPct(2), lm.wPct(14), lm.hPct(14)};
}

double LibraryLayout::contentHeight(const LayoutMetrics& lm, const std::vector<LibraryCategory>& categories,
                                    const std::unordered_map<std::string, bool>& collapsedMap,
                                    const std::string& searchQuery) {
    std::string qLower = lower(searchQuery);
    double h = 0;
    for (auto& cat : categories) {
        int visible = 0;
        double rowsH = 0;
        for (auto& it : cat.items)
            if (matchesSearch(it, qLower)) {
                visible++;
                rowsH += rowH(lm, it) + lm.gapS();
            }
        if (visible == 0) continue;
        h += lm.headerH() + lm.gapXS();
        bool isSearching = !searchQuery.empty();
        bool collapsed = false;
        auto itc = collapsedMap.find(cat.name);
        if (itc != collapsedMap.end()) collapsed = itc->second;
        if (!collapsed || isSearching) {
            h += rowsH;
        }
        h += lm.gapXS();
    }
    return h;
}

LibraryLayout::Layout LibraryLayout::build(const LayoutMetrics& lm, const std::vector<LibraryCategory>& categories,
                                           const std::unordered_map<std::string, bool>& collapsedMap,
                                           const std::string& searchQuery, double scrollOffset) {
    Layout out;
    out.panelX = lm.leftPanelX0();
    out.panelW = lm.leftPanelW();
    out.panelY0 = lm.statusH();
    out.panelH = lm.winH - lm.topBarH() - lm.statusH();
    out.pyTop = lm.topBarY0();

    // search field
    out.searchField = searchFieldRect(lm);
    out.hasClear = !searchQuery.empty();
    if (out.hasClear) out.clearButton = clearButtonRect(lm, out.searchField);

    // content area top/bottom
    // contentTopY = searchLabelY - gapM - gapS - gapXL where searchLabelY = pyTop - gapL - gapS - gapXS - gapM
    // Compute directly as in handleMouseButton:
    double pyTop = lm.topBarY0();
    double titleY = pyTop - lm.gapL() - lm.gapS();
    double afterTitle = titleY - lm.gapXS() - lm.gapM();
    double searchLabelY = afterTitle;
    out.contentTopY = searchLabelY - lm.gapM() - lm.gapS() - lm.gapXL();
    out.contentBottomY = out.panelY0 + lm.gapS();
    out.visibleH = out.contentTopY - out.contentBottomY;
    if (out.visibleH < 10) out.visibleH = 10;

    out.totalH = contentHeight(lm, categories, collapsedMap, searchQuery);
    out.maxScroll = std::max(0.0, out.totalH - out.visibleH + lm.gapS());
    out.scroll = std::clamp(scrollOffset, 0.0, out.maxScroll);

    // UI y grows upward: scrolling down moves the content up.
    double curY = out.contentTopY + out.scroll;
    std::string qLower = lower(searchQuery);
    bool isSearching = !searchQuery.empty();

    for (auto& cat : categories) {
        std::vector<const LibraryItem*> visibleItems;
        for (auto& it : cat.items)
            if (matchesSearch(it, qLower)) visibleItems.push_back(&it);
        if (visibleItems.empty()) continue;

        bool collapsed = false;
        auto itc = collapsedMap.find(cat.name);
        if (itc != collapsedMap.end()) collapsed = itc->second;
        if (isSearching) collapsed = false;

        CategoryLayout cl;
        cl.name = cat.name;
        cl.collapsed = collapsed;
        // Rects hang down from curY (their top edge is at curY).
        cl.headerRect = UIRect{out.panelX + lm.wPct(6), curY - lm.headerH(), out.panelW - lm.wPct(12), lm.headerH()};
        // Only fully visible headers/rows are drawn and clickable, so nothing
        // overlaps the search field or the status bar while scrolling.
        cl.headerVisible =
            (cl.headerRect.y >= out.contentBottomY && cl.headerRect.y + cl.headerRect.h <= out.contentTopY);
        cl.items = visibleItems;

        curY -= lm.headerH() + lm.gapXS();
        if (collapsed) {
            curY -= lm.gapXS();
            // no rows
            out.categories.push_back(std::move(cl));
            continue;
        }
        for (size_t i = 0; i < visibleItems.size(); ++i) {
            const double h = rowH(lm, *visibleItems[i]);
            UIRect row{out.panelX + lm.wPct(8), curY - h, out.panelW - lm.wPct(16), h};
            bool rowVisible = (row.y >= out.contentBottomY && row.y + row.h <= out.contentTopY);
            cl.rowRects.push_back(row);
            cl.rowVisible.push_back(rowVisible);
            curY -= h + lm.gapS();
        }
        curY -= lm.gapXS();
        if (curY < out.contentBottomY - lm.gapXL()) {
            out.categories.push_back(std::move(cl));
            break;
        }
        out.categories.push_back(std::move(cl));
    }

    out.finalY = curY;

    if (out.totalH > out.visibleH) {
        out.hasScrollbar = true;
        double thumbH = out.visibleH * (out.visibleH / out.totalH);
        if (thumbH < lm.hPct(10)) thumbH = lm.hPct(10);
        double thumbY = out.contentTopY - (out.scroll / out.maxScroll) * (out.visibleH - thumbH) - thumbH;
        if (out.maxScroll < 1e-6) thumbY = out.contentTopY - thumbH;
        out.scrollbarThumb = UIRect{out.panelX + out.panelW - lm.wPct(3.5), thumbY, lm.wPct(1.8), thumbH};
    }

    return out;
}

}  // namespace mech
