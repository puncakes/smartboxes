#include "util/png_decode.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>

namespace mech {

namespace {

void setErr(std::string* err, const std::string& m) {
    if (err) *err = m;
}

// ---------------------------------------------------------------------------
// Inflate (RFC 1951)
// ---------------------------------------------------------------------------

struct BitReader {
    const uint8_t* p;
    size_t size, pos = 0;
    uint32_t bitBuf = 0;
    int bitCount = 0;
    bool overrun = false;

    BitReader(const uint8_t* d, size_t n) : p(d), size(n) {}
    uint32_t bits(int n) {
        while (bitCount < n) {
            uint32_t byte = 0;
            if (pos < size)
                byte = p[pos++];
            else
                overrun = true;
            bitBuf |= byte << bitCount;
            bitCount += 8;
        }
        uint32_t v = bitBuf & ((1u << n) - 1u);
        bitBuf >>= n;
        bitCount -= n;
        return v;
    }
    void alignByte() {
        bitBuf = 0;
        bitCount = 0;
    }
};

// Canonical Huffman table: counts per length + symbols sorted by code.
struct Huffman {
    uint16_t count[16] = {};
    uint16_t symbol[320] = {};

    bool build(const uint8_t* lengths, int n) {
        std::memset(count, 0, sizeof(count));
        for (int i = 0; i < n; ++i) count[lengths[i]]++;
        count[0] = 0;
        uint16_t offs[16] = {};
        for (int i = 1; i < 16; ++i) offs[i] = offs[i - 1] + count[i - 1];
        for (int i = 0; i < n; ++i)
            if (lengths[i]) symbol[offs[lengths[i]]++] = (uint16_t)i;
        return true;
    }
    int decode(BitReader& br) const {
        int code = 0, first = 0, index = 0;
        for (int len = 1; len < 16; ++len) {
            code |= (int)br.bits(1);
            const int c = count[len];
            if (code - c < first) return symbol[index + (code - first)];
            index += c;
            first += c;
            first <<= 1;
            code <<= 1;
        }
        return -1;
    }
};

const uint16_t kLenBase[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                               31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
const uint8_t kLenExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
const uint16_t kDistBase[30] = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,   33,   49,   65,    97,    129,
                                193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
const uint8_t kDistExtra[30] = {0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                                6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

bool inflateBlock(BitReader& br, const Huffman& lit, const Huffman& dist, std::vector<uint8_t>& out) {
    for (;;) {
        const int sym = lit.decode(br);
        if (sym < 0 || br.overrun) return false;
        if (sym < 256) {
            out.push_back((uint8_t)sym);
            continue;
        }
        if (sym == 256) return true;
        const int li = sym - 257;
        if (li >= 29) return false;
        const size_t len = kLenBase[li] + br.bits(kLenExtra[li]);
        const int di = dist.decode(br);
        if (di < 0 || di >= 30) return false;
        const size_t d = kDistBase[di] + br.bits(kDistExtra[di]);
        if (d > out.size()) return false;
        const size_t start = out.size() - d;
        for (size_t i = 0; i < len; ++i) out.push_back(out[start + i]);
    }
}

bool inflateRaw(BitReader& br, std::vector<uint8_t>& out) {
    bool last = false;
    while (!last) {
        last = br.bits(1) != 0;
        const uint32_t type = br.bits(2);
        if (type == 0) {
            br.alignByte();
            if (br.pos + 4 > br.size) return false;
            const uint32_t len = br.p[br.pos] | (br.p[br.pos + 1] << 8);
            br.pos += 4;  // LEN + NLEN
            if (br.pos + len > br.size) return false;
            out.insert(out.end(), br.p + br.pos, br.p + br.pos + len);
            br.pos += len;
        } else if (type == 1) {
            uint8_t l[288 + 32];
            int i = 0;
            for (; i < 144; ++i) l[i] = 8;
            for (; i < 256; ++i) l[i] = 9;
            for (; i < 280; ++i) l[i] = 7;
            for (; i < 288; ++i) l[i] = 8;
            Huffman lit, dist;
            lit.build(l, 288);
            for (i = 0; i < 30; ++i) l[i] = 5;
            dist.build(l, 30);
            if (!inflateBlock(br, lit, dist, out)) return false;
        } else if (type == 2) {
            const int hlit = (int)br.bits(5) + 257, hdist = (int)br.bits(5) + 1, hclen = (int)br.bits(4) + 4;
            static const uint8_t order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
            uint8_t cl[19] = {};
            for (int i = 0; i < hclen; ++i) cl[order[i]] = (uint8_t)br.bits(3);
            Huffman clh;
            clh.build(cl, 19);
            uint8_t lengths[320] = {};
            int n = 0;
            while (n < hlit + hdist) {
                const int sym = clh.decode(br);
                if (sym < 0 || br.overrun) return false;
                if (sym < 16) {
                    lengths[n++] = (uint8_t)sym;
                    continue;
                }
                int rep = 0;
                uint8_t val = 0;
                if (sym == 16) {
                    if (n == 0) return false;
                    val = lengths[n - 1];
                    rep = 3 + (int)br.bits(2);
                } else if (sym == 17)
                    rep = 3 + (int)br.bits(3);
                else
                    rep = 11 + (int)br.bits(7);
                if (n + rep > hlit + hdist) return false;
                while (rep--) lengths[n++] = val;
            }
            Huffman lit, dist;
            lit.build(lengths, hlit);
            dist.build(lengths + hlit, hdist);
            if (!inflateBlock(br, lit, dist, out)) return false;
        } else {
            return false;
        }
        if (br.overrun) return false;
    }
    return true;
}

uint32_t be32(const uint8_t* p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

int paeth(int a, int b, int c) {
    const int p = a + b - c, pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    if (pa <= pb && pa <= pc) return a;
    return pb <= pc ? b : c;
}

}  // namespace

bool zlibInflate(const uint8_t* data, size_t size, std::vector<uint8_t>& out) {
    if (size < 2 || (data[0] & 0x0F) != 8 || ((data[0] << 8) | data[1]) % 31 != 0 || (data[1] & 0x20)) return false;
    BitReader br(data + 2, size - 2);
    return inflateRaw(br, out);
}

bool readPngRgba(const std::string& path, int& width, int& height, std::vector<uint8_t>& rgba, std::string* err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        setErr(err, "cannot open " + path);
        return false;
    }
    const std::vector<uint8_t> file((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    static const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    if (file.size() < 8 || std::memcmp(file.data(), sig, 8) != 0) {
        setErr(err, "not a PNG file");
        return false;
    }

    uint32_t w = 0, h = 0;
    int depth = 0, colorType = -1, interlace = 0;
    std::vector<uint8_t> idat, palette, trns;
    size_t pos = 8;
    while (pos + 12 <= file.size()) {
        const uint32_t len = be32(&file[pos]);
        if (pos + 12 + (size_t)len > file.size()) break;
        const char* type = (const char*)&file[pos + 4];
        const uint8_t* d = &file[pos + 8];
        if (!std::memcmp(type, "IHDR", 4) && len >= 13) {
            w = be32(d);
            h = be32(d + 4);
            depth = d[8];
            colorType = d[9];
            interlace = d[12];
        } else if (!std::memcmp(type, "PLTE", 4))
            palette.assign(d, d + len);
        else if (!std::memcmp(type, "tRNS", 4))
            trns.assign(d, d + len);
        else if (!std::memcmp(type, "IDAT", 4))
            idat.insert(idat.end(), d, d + len);
        else if (!std::memcmp(type, "IEND", 4))
            break;
        pos += 12 + len;
    }
    if (w == 0 || h == 0 || w > 16384 || h > 16384) {
        setErr(err, "bad PNG header");
        return false;
    }
    if (interlace) {
        setErr(err, "interlaced PNG not supported");
        return false;
    }
    int channels = 0;
    switch (colorType) {
        case 0: channels = 1; break;
        case 2: channels = 3; break;
        case 3: channels = 1; break;
        case 4: channels = 2; break;
        case 6: channels = 4; break;
        default: setErr(err, "unsupported PNG colour type"); return false;
    }
    if (colorType == 3 ? (depth != 1 && depth != 2 && depth != 4 && depth != 8) : depth != 8) {
        setErr(err, "unsupported PNG bit depth " + std::to_string(depth));
        return false;
    }

    std::vector<uint8_t> raw;
    raw.reserve((size_t)w * h * channels + h);
    if (!zlibInflate(idat.data(), idat.size(), raw)) {
        setErr(err, "corrupt PNG data");
        return false;
    }
    const size_t stride = ((size_t)w * channels * depth + 7) / 8;
    const int bpp = std::max(1, channels * depth / 8);
    if (raw.size() < (stride + 1) * h) {
        setErr(err, "truncated PNG data");
        return false;
    }

    // Undo row filters in place.
    std::vector<uint8_t> img(stride * h);
    for (uint32_t y = 0; y < h; ++y) {
        const uint8_t filter = raw[y * (stride + 1)];
        const uint8_t* src = &raw[y * (stride + 1) + 1];
        uint8_t* row = &img[y * stride];
        const uint8_t* up = y ? &img[(y - 1) * stride] : nullptr;
        for (size_t x = 0; x < stride; ++x) {
            const int a = x >= (size_t)bpp ? row[x - bpp] : 0;
            const int b = up ? up[x] : 0;
            const int c = (up && x >= (size_t)bpp) ? up[x - bpp] : 0;
            int v = src[x];
            switch (filter) {
                case 0: break;
                case 1: v += a; break;
                case 2: v += b; break;
                case 3: v += (a + b) / 2; break;
                case 4: v += paeth(a, b, c); break;
                default: setErr(err, "bad PNG filter"); return false;
            }
            row[x] = (uint8_t)v;
        }
    }

    rgba.assign((size_t)w * h * 4, 255);
    for (uint32_t y = 0; y < h; ++y) {
        const uint8_t* row = &img[y * stride];
        for (uint32_t x = 0; x < w; ++x) {
            uint8_t* o = &rgba[((size_t)y * w + x) * 4];
            switch (colorType) {
                case 0: o[0] = o[1] = o[2] = row[x]; break;
                case 4:
                    o[0] = o[1] = o[2] = row[x * 2];
                    o[3] = row[x * 2 + 1];
                    break;
                case 2: std::memcpy(o, row + x * 3, 3); break;
                case 6: std::memcpy(o, row + x * 4, 4); break;
                case 3: {
                    const int perByte = 8 / depth;
                    const int shift = (perByte - 1 - (int)(x % perByte)) * depth;
                    const int idx = (row[x / perByte] >> shift) & ((1 << depth) - 1);
                    if ((size_t)idx * 3 + 2 < palette.size()) std::memcpy(o, &palette[idx * 3], 3);
                    if ((size_t)idx < trns.size()) o[3] = trns[idx];
                    break;
                }
            }
        }
    }
    width = (int)w;
    height = (int)h;
    return true;
}

}  // namespace mech
