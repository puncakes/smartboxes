#!/usr/bin/env python3
"""Generate gfx/underground_tileset.png: a pixel-art industrial tileset in the style of
gfx/underground_tiles.jpg (riveted steel panels, rust, grates, pipes). Standard library only.

Atlas (256x256, 64 px per metre; regions are sliced by src/render/tileset.cpp, keep in sync):
  rim         (  0,  0) 128x16  walkway edge drawn along terrain surfaces (top row = surface)
  wall        (128,  0)  32x16  edge trim for vertical faces (same orientation as rim)
  crate       (160,  0)  32x32  obstacle boxes
  deep        (192,  0)  64x32  dark backfill below the panel band
  plate       (  0, 16) 128x16  thin obstacles (beams, ceiling plates)
  panel       (  0, 32) 128x96  main fill, 4x3 cells of 32 px with baked variety
  background  (128, 32) 128x96  backdrop wall with pipes and a light
  top         (  0,128) 128x32  walkway top face seen from above (row 0 = far edge, row 31 = near edge)
  side        (128,128)  32x32  darker steel for extruded obstacle / step side faces
  pillar      (160,128)  32x128 mid-distance support pillar (transparent around it, tiles vertically)
  foreground  (192,128)  64x128 near-camera pipe silhouettes (transparent around them, tiles vertically)
  farwall     (  0,160) 128x64  distant cavern wall, very dark

Every region tiles seamlessly with itself. Usage: python3 tools/gen_underground_tileset.py [out.png]
"""
import random
import struct
import sys
import zlib

W, H = 256, 256
img = [[(0, 0, 0, 0)] * W for _ in range(H)]
rng = random.Random(1337)

# Palette sampled from the reference image.
OUTLINE = (24, 28, 30)
DARK = (44, 50, 52)
SEAM = (58, 64, 64)
SHADOW = (92, 100, 98)
PANEL = (128, 136, 130)
PANEL_HI = (150, 158, 150)
LIP = (176, 182, 172)
GRATE = (30, 34, 36)
GRATE_BAR = (78, 86, 86)
RUST = (122, 62, 36)
RUST_LT = (158, 88, 52)
COPPER = (140, 92, 70)
COPPER_DK = (92, 56, 44)
PIPE = (140, 146, 142)
PIPE_DK = (70, 76, 76)
RED = (200, 50, 40)
LIGHT = (226, 232, 220)


def px(x, y, c, a=255):
    if 0 <= x < W and 0 <= y < H:
        img[y][x] = (c[0], c[1], c[2], a)


def rect(x0, y0, w, h, c):
    for y in range(y0, y0 + h):
        for x in range(x0, x0 + w):
            px(x, y, c)


def shade(c, f):
    return tuple(max(0, min(255, int(v * f))) for v in c)


def noisy(x0, y0, w, h, c, amt=0.04):
    for y in range(y0, y0 + h):
        for x in range(x0, x0 + w):
            px(x, y, shade(c, 1.0 + rng.uniform(-amt, amt)))


def rivet(x, y):
    px(x, y, DARK)
    px(x + 1, y, SHADOW)
    px(x, y + 1, SHADOW)
    px(x - 1, y - 1, PANEL_HI)


def rust_drip(x, y, length):
    for i in range(length):
        if rng.random() < 0.85:
            px(x, y + i, RUST if i < length - 2 else RUST_LT)
        if i < length // 2 and rng.random() < 0.4:
            px(x + 1, y + i, RUST_LT)


def grate(x0, y0, w, h):
    rect(x0, y0, w, h, GRATE)
    for y in range(y0 + 1, y0 + h - 1, 2):
        for x in range(x0 + 1, x0 + w - 1):
            px(x, y, GRATE_BAR)
    for x in range(x0, x0 + w):
        px(x, y0, OUTLINE)
        px(x, y0 + h - 1, SHADOW)


def panel_cell(x0, y0, variant):
    """One 32x32 steel panel; seams on the top/left edges so cells tile."""
    noisy(x0, y0, 32, 32, PANEL)
    for i in range(32):
        px(x0 + i, y0, SEAM)
        px(x0, y0 + i, SEAM)
        px(x0 + i, y0 + 1, PANEL_HI)
        px(x0 + 1, y0 + i, PANEL_HI)
        px(x0 + i, y0 + 31, SHADOW)
        px(x0 + 31, y0 + i, SHADOW)
    px(x0, y0 + 1, SEAM)
    px(x0 + 1, y0, SEAM)
    for rx, ry in ((4, 4), (27, 4), (4, 27), (27, 27)):
        rivet(x0 + rx, y0 + ry)
    if variant == "rust":
        rust_drip(x0 + 5, y0 + 6, rng.randint(6, 12))
        rust_drip(x0 + 22, y0 + 18, rng.randint(4, 9))
        for _ in range(6):
            px(x0 + rng.randint(3, 28), y0 + 29 + rng.randint(0, 1), RUST)
    elif variant == "vent":
        grate(x0 + 5, y0 + 9, 22, 14)
    elif variant == "box":
        rect(x0 + 8, y0 + 7, 15, 18, OUTLINE)
        rect(x0 + 9, y0 + 8, 13, 16, PANEL_HI)
        rect(x0 + 10, y0 + 9, 11, 6, SHADOW)
        rect(x0 + 11, y0 + 10, 9, 1, LIGHT)
        rect(x0 + 11, y0 + 12, 9, 1, LIGHT)
        px(x0 + 11, y0 + 19, RED)
        px(x0 + 12, y0 + 19, RED)
        px(x0 + 14, y0 + 19, RED)
        px(x0 + 15, y0 + 19, (90, 30, 26))
    elif variant == "stain":
        # Diagonal grime like the reference's light shafts/shadows.
        for y in range(2, 31):
            for x in range(2, 31):
                if abs((x - 4) - (y * 0.6)) < 5 and rng.random() < 0.8:
                    c = img[y0 + y][x0 + x]
                    px(x0 + x, y0 + y, shade(c, 0.85))
    elif variant == "switch":
        rect(x0 + 14, y0 + 12, 4, 7, OUTLINE)
        rect(x0 + 15, y0 + 13, 2, 5, LIP)
        px(x0 + 15, y0 + 14, RED)


# ---- panel (0,32) 128x96: 4x3 cells -------------------------------------------------------
variants = ["plain", "rust", "plain", "vent",
            "stain", "plain", "box", "rust",
            "plain", "vent", "switch", "plain"]
for i, v in enumerate(variants):
    panel_cell((i % 4) * 32, 32 + (i // 4) * 32, v)
# A copper pipe running across the bottom row (wraps seamlessly at x = 0/128).
for x in range(0, 128):
    for dy, c in ((0, COPPER_DK), (1, COPPER), (2, COPPER), (3, shade(COPPER, 1.2)), (4, COPPER_DK)):
        px(x, 32 + 64 + 20 + dy, c)
    if x % 32 == 12:
        rect(x - 1, 32 + 64 + 19, 3, 7, PIPE_DK)

# ---- deep fill (192,0) 64x32: dark concrete blocks, offset rows --------------------------
DEEP = (58, 62, 62)
noisy(192, 0, 64, 32, DEEP, 0.08)
for row in range(2):
    y = row * 16
    for x in range(192, 256):
        px(x, y, OUTLINE)
        px(x, y + 1, shade(DEEP, 1.18))
    off = 0 if row == 0 else 16
    for bx in range(off, 64 + off, 32):
        xx = 192 + (bx % 64)
        for yy in range(y, y + 16):
            px(xx, yy, OUTLINE)
            px(xx + 1, yy, shade(DEEP, 1.12))
for _ in range(40):
    px(192 + rng.randrange(64), rng.randrange(32), shade(DEEP, rng.choice((0.7, 1.3))))
for _ in range(5):
    px(192 + rng.randrange(64), rng.randrange(32), shade(RUST, 0.7))

# ---- rim (0,0) 128x16: walkway edge -------------------------------------------------------
rows = [OUTLINE, LIP, LIP, PANEL_HI, None, None, None, None, None, None, PANEL_HI, PANEL, SHADOW, SEAM, DARK, OUTLINE]
for y, c in enumerate(rows):
    if c is not None:
        for x in range(128):
            px(x, y, c)
for seg in range(4):
    x0 = seg * 32
    grate(x0 + 2, 4, 28, 6)
    px(x0, 3, SEAM)
    for y in range(1, 15):
        px(x0, y, SEAM if y != 1 else PANEL)
    rivet(x0 + 4, 12)
    rivet(x0 + 27, 12)
for _ in range(10):
    x = rng.randrange(128)
    px(x, 13, RUST)
    if rng.random() < 0.5:
        px(x, 14, RUST_LT)

# ---- wall trim (128,0) 32x16: vertical edge, same orientation as rim ----------------------
wall_rows = [OUTLINE, LIP, PANEL_HI, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, SHADOW, SEAM, DARK, OUTLINE]
for y, c in enumerate(wall_rows):
    for x in range(128, 160):
        px(x, y, shade(c, 0.92) if 3 <= y <= 11 else c)
for x in (128, 144):
    for y in range(2, 13):
        px(x, y, SEAM)
rivet(136, 7)
rivet(152, 7)
rust_drip(137, 9, 4)

# ---- crate (160,0) 32x32 ------------------------------------------------------------------
noisy(160, 0, 32, 32, (112, 104, 88), 0.05)
for i in range(32):
    for t, c in ((0, OUTLINE), (1, (150, 140, 118)), (2, (132, 122, 102))):
        px(160 + i, t, c); px(160 + t, i, c)
    for t, c in ((31, OUTLINE), (30, (70, 64, 54)), (29, (88, 80, 68))):
        px(160 + i, t, c); px(160 + t, i, c)
for i in range(3, 29):   # cross brace
    for d in (-1, 0, 1):
        px(160 + i, i + d, (88, 80, 68) if d else (146, 136, 112))
        px(160 + i, 31 - i + d, (88, 80, 68) if d else (146, 136, 112))
for cx, cy in ((4, 4), (27, 4), (4, 27), (27, 27)):
    rivet(160 + cx, cy)
# hazard stripe band
for x in range(3, 29):
    for y in range(13, 19):
        px(160 + x, y, (210, 170, 40) if ((x + y) // 3) % 2 == 0 else OUTLINE)

# ---- plate (0,16) 128x16: ceiling beam with strip lights ----------------------------------
plate_rows = [OUTLINE, PANEL_HI, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, PANEL, SHADOW, SHADOW, SEAM, OUTLINE]
for y, c in enumerate(plate_rows):
    for x in range(128):
        px(x, 16 + y, c)
for seg in range(2):
    x0 = seg * 64
    for y in range(17, 31):
        px(x0, y, SEAM)
    rivet(x0 + 4, 20)
    rivet(x0 + 59, 20)
    rect(x0 + 12, 16 + 9, 40, 3, OUTLINE)
    rect(x0 + 13, 16 + 10, 38, 1, LIGHT)

# ---- background (128,32) 128x96: darker wall, pipes, light --------------------------------
BX, BY = 128, 32
for i in range(12):
    panel_cell(BX + (i % 4) * 32, BY + (i // 4) * 32, ["plain", "stain", "plain", "rust"][i % 4])
for y in range(BY, BY + 96):
    for x in range(BX, BX + 128):
        r, g, b, a = img[y][x]
        img[y][x] = (int(r * 0.55), int(g * 0.58), int(b * 0.6), a)
# Wall-mounted vents (bottom row, like the reference's skirting grates).
for vx in (BX + 6, BX + 70):
    grate(vx, BY + 74, 20, 16)
# Horizontal pipe pair (wraps at x = 0/128).
for x in range(BX, BX + 128):
    for base, col in ((BY + 18, PIPE), (BY + 25, COPPER)):
        for dy, f in ((0, 0.35), (1, 0.75), (2, 0.85), (3, 0.6), (4, 0.3)):
            px(x, base + dy, shade(col, f))
    if (x - BX) % 32 == 20:
        rect(x - 1, BY + 17, 3, 7, shade(PIPE_DK, 0.6))
# Vertical pipe with elbow into the horizontal one.
for y in range(BY + 23, BY + 96):
    for dx, f in ((0, 0.3), (1, 0.7), (2, 0.85), (3, 0.55), (4, 0.3)):
        px(BX + 96 + dx, y, shade(PIPE, f))
# Ceiling strip light.
rect(BX + 40, BY + 4, 40, 4, OUTLINE)
rect(BX + 41, BY + 5, 38, 2, LIGHT)
for y in range(BY + 8, BY + 14):
    for x in range(BX + 36 + (y - BY - 8), BX + 84 - (y - BY - 8)):
        r, g, b, a = img[y][x]
        px(x, y, (min(255, r + 14), min(255, g + 15), min(255, b + 12)))


# ---- top face (0,128) 128x32: grated floor plates seen from above --------------------------
TX, TY = 0, 128
for y in range(32):
    depth = 0.72 + 0.28 * (y / 31.0)          # far rows darker (baked depth shading)
    for x in range(128):
        px(TX + x, TY + y, shade(PANEL, depth * (1.0 + rng.uniform(-0.03, 0.03))))
for seg in range(4):
    x0 = TX + seg * 32
    for y in range(32):
        px(x0, TY + y, SEAM)
        px(x0 + 1, TY + y, shade(PANEL_HI, 0.75 + 0.25 * y / 31.0))
    for gy in range(5, 27, 3):                 # grate slots, thinner toward the back
        for x in range(x0 + 4, x0 + 29):
            px(x, TY + gy, shade(GRATE, 1.0))
            if gy > 14:
                px(x, TY + gy + 1, shade(GRATE_BAR, 0.8))
    rivet(x0 + 3, TY + 29)
    rivet(x0 + 28, TY + 29)
for x in range(128):
    px(TX + x, TY + 31, LIP)                   # near lip catches the light
    px(TX + x, TY, OUTLINE)
for _ in range(14):
    px(TX + rng.randrange(128), TY + rng.randrange(2, 30), RUST)

# ---- side (128,128) 32x32: darker steel face -------------------------------------------
noisy(128, 128, 32, 32, shade(PANEL, 0.7), 0.05)
for i in range(32):
    px(128 + i, 128, OUTLINE); px(128 + i, 159, OUTLINE)
    px(128, 128 + i, SEAM); px(143, 128 + i, SEAM)
for cx, cy in ((4, 4), (12, 27), (20, 4), (27, 27)):
    rivet(128 + cx, 128 + cy)
rust_drip(150, 134, 8)

# ---- pillar (160,128) 32x128: I-beam column, transparent around it ------------------------
PX0 = 160
for y in range(128, 256):
    for x in range(PX0 + 6, PX0 + 26):
        t = (x - PX0 - 6) / 19.0
        f = 0.55 + 0.45 * (1 - abs(t - 0.35) * 1.6)   # rounded shading, lit from the left
        px(x, y, shade(PANEL, max(0.35, f)))
    px(PX0 + 6, y, OUTLINE); px(PX0 + 25, y, OUTLINE)
    px(PX0 + 12, y, SHADOW); px(PX0 + 19, y, SHADOW)   # flange lines
for by in range(128, 256, 32):                          # bracket bands with rivets
    rect(PX0 + 4, by + 2, 24, 4, SEAM)
    rect(PX0 + 5, by + 3, 22, 1, PANEL_HI)
    rivet(PX0 + 8, by + 4); rivet(PX0 + 23, by + 4)
rust_drip(PX0 + 15, 150, 10)
rust_drip(PX0 + 10, 210, 7)

# ---- foreground (192,128) 64x128: pipe pair + cable silhouettes ---------------------------
FX = 192
for y in range(128, 256):
    for x0, w in ((FX + 8, 12), (FX + 26, 8)):
        for x in range(x0, x0 + w):
            t = (x - x0) / (w - 1)
            px(x, y, shade((70, 76, 78), 0.5 + 0.5 * (1 - abs(t - 0.3) * 1.4)))
        px(x0, y, OUTLINE); px(x0 + w - 1, y, OUTLINE)
    sway = int(3 * __import__("math").sin((y - 128) / 128.0 * 2 * 3.14159))
    for dx in range(2):
        px(FX + 48 + sway + dx, y, (30, 30, 32))       # hanging cable
for by in range(128, 256, 64):
    rect(FX + 5, by + 10, 32, 5, OUTLINE)              # pipe clamp
    rect(FX + 6, by + 11, 30, 2, SHADOW)

# ---- far wall (0,160) 128x64: distant cavern wall -----------------------------------------
FW0, FH0 = 0, 160
FAR = (34, 40, 46)
noisy(FW0, FH0, 128, 64, FAR, 0.06)
for ax in (0, 64):                                     # arches
    for y in range(FH0 + 8, FH0 + 64):
        for x in range(FW0 + ax + 10, FW0 + ax + 54):
            dy = (y - (FH0 + 24)) / 16.0
            dx = (x - (FW0 + ax + 32)) / 22.0
            if y >= FH0 + 24 or dx * dx + dy * dy <= 1.0:
                px(x, y, shade(FAR, 0.55))
    rect(FW0 + ax + 2, FH0, 6, 64, shade(FAR, 1.25))   # columns between arches
for lx in (20, 52, 90, 116):                           # distant lamps
    px(FW0 + lx, FH0 + 12, (200, 190, 140))
    px(FW0 + lx + 1, FH0 + 12, (150, 140, 100))
for x in range(FW0, FW0 + 128):
    px(x, FH0 + 4, shade(FAR, 1.4))                    # distant catwalk line
    px(x, FH0 + 5, shade(FAR, 0.6))


def write_png(path):
    raw = b"".join(b"\x00" + bytes(v for p in row for v in p) for row in img)

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", struct.pack(">IIBBBBB", W, H, 8, 6, 0, 0, 0)))
        f.write(chunk(b"IDAT", zlib.compress(raw, 9)))
        f.write(chunk(b"IEND", b""))


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "gfx/underground_tileset.png"
    write_png(out)
    print("wrote", out)
