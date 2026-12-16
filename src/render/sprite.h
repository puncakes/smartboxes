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

// The folder gfx/<sub> next to the binary (or in the source tree when run from a build folder); "" when there is none.
std::string gfxFolder(const std::string& sub);

// Scenery pictures (terrain/level_scenery.h): gfx/scenery/<name>.png, drawn standing on the middle
// of their bottom edge (made by tools/gen_scenery_sprites.cpp until real art replaces the files).
// A name is "<category>_<what>": the designer's palette groups pictures by the part before the
// first underscore.
constexpr double kSceneryPxPerMetre = 64.0;
// Cached; loads and uploads on first use (needs a current GL context). nullptr for a missing or
// broken file (reported once): the object is then drawn as a box.
const Sprite* findScenery(const std::string& name);
std::string sceneryFile(const std::string& name);  // "" when there is none (no GL needed)
std::vector<std::string> sceneryNames();  // sorted (no GL needed)
// A picture's size in metres at scale 1, read from the file's header (no GL needed). False, and
// 1 x 1, for a missing or unreadable picture.
bool scenerySize(const std::string& name, double& w, double& h);

}  // namespace mech
