#pragma once
#include <string>
#include <vector>

namespace mech {

// Art of one robot part: gfx/parts/<name>.png as a GL texture (made by tools/gen_part_sprites.cpp
// until real art replaces the files), about 128 pixels per metre.
//
// The picture may be larger than the part: gfx/parts/boxes.txt ("name left top right bottom", pixels)
// says where the part's box (DesignPart::artSize()) is inside it. That rectangle is stretched over the
// part and the rest overhangs it, so armour can cover a joint and a thin limb can look sturdy. A picture
// without a line there is stretched over the part as a whole.
struct Sprite {
    unsigned tex = 0;
    int w = 0, h = 0;  // pixels
    double boxX0 = 0.0, boxY0 = 0.0, boxX1 = 1.0, boxY1 = 1.0;  // the part's box, as fractions of the picture (y down)
};

// Cached lookup; loads and uploads on first use (needs a current GL context). nullptr for an empty
// name or a missing / broken file (reported once): the part is then drawn as its flat shape.
const Sprite* findSprite(const std::string& name);

// The sprite's file, or "" when there is none (no GL needed).
std::string spriteFile(const std::string& name);
// Names of every sprite in gfx/parts, sorted (no GL needed).
std::vector<std::string> spriteNames();

}  // namespace mech
