#pragma once
#include <string>
#include <vector>

namespace mech {

// An animated character: gfx/characters/<name>.png, a grid of frames that face right, plus
// gfx/characters/<name>.json, which says where the frames are:
//   "label", "frameW" / "frameH" (pixels of one frame), "pxPerMetre", "feetX" / "feetY" (where the
//   soles' middle is inside a frame, pixels from its top left) and "anims": one {"anim", "row",
//   "count", "fps"} per animation, each a row of the grid from its left end.
// The game asks for idle, walk, run, jump, fall and talk; a sheet without one of them shows idle
// (or its first animation). The shipped sheets are drawn by tools/gen_character_sprites.cpp.
struct CharacterAnim {
    std::string name;
    int row = 0, count = 1;
    double fps = 8.0;
};
struct CharacterSheet {
    unsigned tex = 0;  // 0 until uploaded (findCharacter)
    int w = 0, h = 0;  // the picture, pixels
    std::string label;
    int frameW = 0, frameH = 0;
    double pxPerMetre = 64.0;
    double feetX = 0.0, feetY = 0.0;
    std::vector<CharacterAnim> anims;
    const CharacterAnim* find(const std::string& name) const;  // falls back to idle, then the first; null when empty
};

// Does gfx/characters hold a sheet of that name (picture and descriptor)? No GL needed.
bool characterExists(const std::string& name);
std::vector<std::string> characterNames();  // sorted (no GL needed)
// The descriptor and the picture's size, checked (no GL needed). False + `err`: what is wrong.
bool readCharacterSheet(const std::string& name, CharacterSheet& out, std::string* err = nullptr);
// Cached; loads and uploads on first use (needs a current GL context). nullptr for a missing or
// broken sheet (reported once).
const CharacterSheet* findCharacter(const std::string& name);
// "the player" for player, else the sheet's label (or its name).
std::string characterLabel(const std::string& name);

}  // namespace mech
