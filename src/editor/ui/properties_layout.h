#pragma once
#include "editor/ui/ui_types.h"
#include <string>
#include <vector>

namespace mech {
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
    };

    static Layout build(const LayoutMetrics& lm, Editor& editor);

private:
    static std::string fmt(double v, int prec);
};

} // namespace mech
