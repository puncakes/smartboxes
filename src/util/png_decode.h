#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace mech {

// Minimal self-written PNG reader: non-interlaced, 8-bit grey / grey+alpha /
// RGB / RGBA / palette (1-8 bit). Output is RGBA8, row 0 = top.
bool readPngRgba(const std::string& path, int& width, int& height, std::vector<uint8_t>& rgba,
                 std::string* err = nullptr);

// zlib stream (2-byte header + deflate) -> raw bytes. Exposed for reuse.
bool zlibInflate(const uint8_t* data, size_t size, std::vector<uint8_t>& out);

}  // namespace mech
