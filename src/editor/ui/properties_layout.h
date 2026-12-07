#pragma once
#include "editor/ui/ui_types.h"
#include <map>
#include <string>
#include <vector>

namespace mech {

// Property fields that hold free text instead of a number.
inline bool isTextPropertyField(const std::string& name) { return name == "partName"; }

// Text with leading/trailing whitespace removed.
inline std::string trimmed(const std::string& s) {
    const char* ws = " \t\r\n";
    size_t b = s.find_first_not_of(ws);
    if (b == std::string::npos) return {};
    return s.substr(b, s.find_last_not_of(ws) - b + 1);
}
class Editor;

class PropertiesLayout {
public:
    struct Field {
        std::string name; // fieldName for editing
        std::string label; // human label, e.g. "Mass:"
        UIRect rect;
        std::string value; // displayed
        int partId = -1;
        double labelX = 0; // x for label
        double labelY = 0; // y baseline for label
    };
    struct Button {
        std::string id;
        std::string label;
        UIRect rect;
    };
    struct ListRow {
        UIRect rect;
        int id;
        SelType type;
        std::string displayLabel; // for None view list
    };

    struct Header {
        UIRect bgRect;
        std::string text;
        double textX=0, textY=0;
        std::string id;     // non-empty: clickable, collapses its section
        bool open = true;
    };
    struct StaticText {
        std::string text;
        double x=0, y=0;
        double fontScale=0; // 0 means use fontBody, else specific
        double r=0.9,g=0.9,b=0.9;
    };
    struct Line {
        double x0,y0,x1,y1;
        double r,g,b,a;
    };

    struct Layout {
        double px = 0;
        double pyTop = 0;
        double curY = 0; // final
        std::vector<Field> fields;
        std::vector<Button> buttons;
        std::vector<ListRow> rows;
        std::vector<Header> headers;
        std::vector<StaticText> statics;
        std::vector<Line> lines;
        bool isSimRunning = false;
        UIRect clip;           // visible area; content outside it is dropped
        double startY = 0;     // y of the first row (includes scroll)
        double contentH = 0;   // full content height, for scroll clamping
    };

    // Content for one right-panel tab (Robot / Train / Terrain). scroll moves
    // content up (px); collapsed maps section id -> collapsed (absent = default).
    static Layout build(const LayoutMetrics& lm, Editor& editor, RightTab tab,
                        double scroll, const std::map<std::string,bool>& collapsed);

private:
    static Layout buildUnclipped(const LayoutMetrics& lm, Editor& editor, RightTab tab,
                                 double scroll, const std::map<std::string,bool>& collapsed);
    static std::string fmt(double v, int prec);
};

} // namespace mech
