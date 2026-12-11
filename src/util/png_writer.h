#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace mech {

// Writes 8-bit RGB pixels (row 0 = top) as an uncompressed PNG (stored
// deflate blocks). Small and dependency-free; meant for debug screenshots.
bool writePngRgb(const std::string& path, int width, int height, const std::vector<uint8_t>& rgb);
// The same with an alpha channel (8-bit RGBA): what tools/gen_part_sprites.cpp writes.
bool writePngRgba(const std::string& path, int width, int height, const std::vector<uint8_t>& rgba);

}  // namespace mech
