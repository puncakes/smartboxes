#include "editor/ui/ui_file_dialog.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>

namespace mech {

UIRect FileDialog::dialogRect(const LayoutMetrics& layout) const {
    double dw=layout.wPct(440), dh=layout.hPct(190);
    double dx = (layout.winW - dw)*0.5;
    double dy = (layout.winH - dh)*0.5;
    return UIRect{dx,dy,dw,dh};
}
UIRect FileDialog::fieldRect(const LayoutMetrics& layout) const {
    auto d = dialogRect(layout);
    return UIRect{d.x+layout.wPct(14), d.y+d.h-layout.hPct(80), d.w-layout.wPct(28), layout.hPct(24)};
}
UIRect FileDialog::okButtonRect(const LayoutMetrics& layout) const {
    auto d = dialogRect(layout);
    return UIRect{d.x+d.w-layout.wPct(220), d.y+layout.hPct(18), layout.wPct(90), layout.hPct(28)};
}
UIRect FileDialog::cancelButtonRect(const LayoutMetrics& layout) const {
    auto d = dialogRect(layout);
    return UIRect{d.x+d.w-layout.wPct(110), d.y+layout.hPct(18), layout.wPct(90), layout.hPct(28)};
}

void FileDialog::render(Renderer& renderer, const LayoutMetrics& layout) {
    if (!isVisible()) return;
    // dim background
    drawUIRect(renderer, 0,0,layout.winW,layout.winH, 0,0,0,0.45);
    auto d = dialogRect(layout);
    drawUIRect(renderer, d.x, d.y, d.w, d.h, 0.16,0.17,0.22,1);
    drawUIRectOutline(renderer, d.x, d.y, d.w, d.h, 0.30,0.31,0.38,1,1);
    std::string title = _showSave ? "Save Robot Design" : "Load Robot Design";
    drawText(renderer, d.x+layout.wPct(14), d.y+d.h-layout.hPct(28), layout.scaledText(1.7), title, 0.95,0.96,0.98,1);
    drawUILine(renderer, d.x+layout.wPct(12), d.y+d.h-layout.hPct(34), d.x+d.w-layout.wPct(12), d.y+d.h-layout.hPct(34), 0.25,0.26,0.32,1,1);
    drawText(renderer, d.x+layout.wPct(14), d.y+d.h-layout.hPct(52), layout.scaledText(1.35), "Filename:", 0.7,0.71,0.76,1);
    auto f = fieldRect(layout);
    std::string shown = _editingFilename ? _filenameEditBuf : _filename;
    bool fieldActive = _editingFilename;
    {
        double bgR=fieldActive?0.18:0.12, bgG=fieldActive?0.19:0.12, bgB=fieldActive?0.24:0.15;
        drawUIRect(renderer, f.x, f.y, f.w, f.h, bgR,bgG,bgB,1);
        drawUIRectOutline(renderer, f.x, f.y, f.w, f.h, fieldActive?0.45:0.32, fieldActive?0.65:0.33, fieldActive?0.95:0.38,1,1);
        std::string disp = shown;
        if (fieldActive && ((int)(glfwGetTime()*2)%2==0)) disp += "|";
        double scale=1.5;
        double maxW = f.w - layout.wPct(10);
        double tw = measureText(disp, scale);
        if (tw > maxW){
            while (disp.size()>1 && measureText(disp,scale)>maxW) disp.erase(0,1);
        }
        drawText(renderer, f.x+layout.wPct(6), f.y+layout.hPct(7), scale, disp, 0.92,0.93,0.95,1);
    }
    drawText(renderer, d.x+layout.wPct(14), d.y+d.h-layout.hPct(92), layout.scaledText(1.25), "Press Enter to confirm, Esc to cancel", 0.55,0.56,0.62,1);
    auto okR = okButtonRect(layout);
    auto cancelR = cancelButtonRect(layout);
    ui::drawButton(renderer, okR, _showSave?"Save":"Load", false, layout.uiScale, layout.winH);
    ui::drawButton(renderer, cancelR, "Cancel", false, layout.uiScale, layout.winH);
    drawText(renderer, d.x+layout.wPct(14), d.y+layout.hPct(26), layout.scaledText(1.25), "File saved in current working dir.", 0.5,0.51,0.57,1);
}

bool FileDialog::handleMouseButton(int button,int action,int mods,double mx,double my, const LayoutMetrics& layout,
                                   std::string& outFilename, bool& doSave, bool& doLoad) {
    (void)mods;
    bool isPress = (action==GLFW_PRESS);
    if (button!=GLFW_MOUSE_BUTTON_LEFT) return false;
    double uiY = layout.winH - my;
    doSave=false; doLoad=false;
    if (!isPress) return true; // consume release while modal

    // geometry exactly as render
    auto field = fieldRect(layout);
    auto dialogR = dialogRect(layout);
    auto okBtn = okButtonRect(layout);
    auto cancelBtn = cancelButtonRect(layout);

    if (field.contains(mx, uiY)) {
        if (!_editingFilename) _filenameEditBuf = _filename;
        _editingFilename = true;
        return true;
    }
    if (okBtn.contains(mx, uiY)) {
        if (_editingFilename) { _filename = _filenameEditBuf; _editingFilename=false; }
        outFilename = _filename;
        if (_showSave) doSave=true; else doLoad=true;
        hide();
        return true;
    }
    if (cancelBtn.contains(mx, uiY)) {
        hide();
        return true;
    }
    if (dialogR.contains(mx, uiY)) {
        _editingFilename = false;
        return true;
    }
    return true; // dim background consumes
}

} // namespace mech
