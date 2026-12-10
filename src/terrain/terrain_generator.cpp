#include "terrain/terrain_generator.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace mech {

namespace {

constexpr double kStartPadLeft = -6.0;  // flat ground behind the spawn point
constexpr double kStartPadRight = 2.0;  // flat ground in front of the spawn point
constexpr double kRunOut = 6.0;  // flat ground after the features
constexpr double kCliffDepth = 2.0;  // drop at surface ends / gap edges
constexpr double kHillDx = 0.25;  // polyline resolution for smooth features
constexpr double kMinPointDist = 0.02;  // > Box2D linear slop

void setErr(std::string* err, const std::string& m) {
    if (err) *err = m;
}

double smoothstep(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// Builds surfaces left to right. A "gap" closes the current surface (with a
// cliff edge) and starts a new one, so falling in is fatal (killY), not a pit
// the robot can stand in.
struct Builder {
    TerrainDesign& t;
    double friction = 0.95;
    std::vector<Vec2> cur;
    Vec2 last;

    explicit Builder(TerrainDesign& t_) : t(t_) {}

    void start(Vec2 p) {
        cur.clear();
        cur.push_back(Vec2(p.x, p.y - kCliffDepth));
        cur.push_back(p);
        last = p;
    }
    void lineTo(Vec2 p) {
        if (p.distanceTo(last) < kMinPointDist) return;
        cur.push_back(p);
        last = p;
    }
    void finish() {
        if (cur.size() < 2) return;
        cur.push_back(Vec2(last.x, last.y - kCliffDepth));
        TerrainSurface s;
        s.friction = friction;
        s.points = std::move(cur);
        t.surfaces.push_back(std::move(s));
        cur.clear();
    }
    void gap(double width) {
        const double y = last.y;
        const double x = last.x;
        finish();
        start(Vec2(x + width, y));
    }
};

// Each feature appends geometry from b.last over roughly `len` metres.

void featureFlat(Builder& b, double len) {
    b.lineTo(Vec2(b.last.x + len, b.last.y));
}

void featureHills(Builder& b, double len, double d, Rng& r) {
    const double amp = 0.05 + 0.55 * d;
    struct Wave {
        double k, phase, a;
    } waves[3];
    for (auto& w : waves) {
        const double wavelength = r.nextDouble(2.5, 8.0) * std::max(0.3, 1.2 - 0.5 * d);
        w.k = 2.0 * M_PI / wavelength;
        w.phase = r.nextDouble(0.0, 2.0 * M_PI);
        w.a = r.nextDouble(0.3, 1.0);
    }
    double norm = 0.0;
    for (auto& w : waves) norm += w.a;
    const double x0 = b.last.x, y0 = b.last.y;
    auto h = [&](double s) {
        double v = 0.0;
        for (auto& w : waves) v += w.a * (std::sin(w.k * s + w.phase) - std::sin(w.phase));
        return v / norm * amp;
    };
    const int n = std::max(2, (int)std::ceil(len / kHillDx));
    for (int i = 1; i <= n; ++i) {
        const double s = len * i / n;
        // Fade in/out so features join flat ground without a kink.
        const double env = smoothstep(s / 1.5) * smoothstep((len - s) / 1.5);
        b.lineTo(Vec2(x0 + s, y0 + h(s) * env));
    }
}

void featureStairs(Builder& b, double len, double d, Rng& r) {
    const double rise = 0.03 + 0.2 * d;
    const double end = b.last.x + len;
    int dir = 1;
    while (b.last.x < end - 0.3) {
        const int steps = r.nextInt(3, 7);
        for (int i = 0; i < steps && b.last.x < end - 0.3; ++i) {
            const double run = r.nextDouble(0.5, 1.0) * std::max(0.4, 1.1 - 0.4 * d);
            const double hRise = rise * r.nextDouble(0.7, 1.0) * dir;
            b.lineTo(Vec2(b.last.x, b.last.y + hRise));  // riser
            b.lineTo(Vec2(std::min(end, b.last.x + run), b.last.y));  // tread
        }
        dir = (r.nextDouble() < 0.6) ? -dir : dir;
        featureFlat(b, r.nextDouble(0.5, 1.5));
    }
}

void featureGaps(Builder& b, double len, double d, Rng& r) {
    const double end = b.last.x + len;
    while (b.last.x < end - 1.0) {
        featureFlat(b, std::min(end - b.last.x, r.nextDouble(1.5, 4.0) * std::max(0.3, 1.2 - 0.5 * d)));
        if (b.last.x >= end - 1.0) break;
        b.gap(0.1 + 0.6 * d * r.nextDouble(0.6, 1.0));
    }
    if (b.last.x < end) featureFlat(b, end - b.last.x);
}

void featureRubble(Builder& b, double len, double d, Rng& r) {
    const double x0 = b.last.x, y = b.last.y;
    featureFlat(b, len);
    double x = x0 + 0.5;
    while (x < x0 + len - 0.5) {
        TerrainObstacle o;
        o.w = r.nextDouble(0.05, 0.12 + 0.35 * d);
        o.h = r.nextDouble(0.03, 0.05 + 0.2 * d);
        o.angle = r.nextDouble(-0.3, 0.3) * std::min(d, 2.0);
        o.pos = Vec2(x, y + o.h * 0.5 - 0.01);
        o.friction = 0.8;
        b.t.obstacles.push_back(o);
        x += r.nextDouble(0.4, 2.0) * std::max(0.4, 1.3 - 0.6 * d);
    }
}

void featureSlope(Builder& b, double len, double d, Rng& r) {
    const double maxAngle = std::min(5.0 + 20.0 * d, 75.0) * M_PI / 180.0;  // >90deg would fold back
    const double end = b.last.x + len;
    int dir = 1;
    while (b.last.x < end - 0.5) {
        const double seg = std::min(end - b.last.x, r.nextDouble(2.0, 6.0));
        const double a = r.nextDouble(0.4, 1.0) * maxAngle * dir;
        b.lineTo(Vec2(b.last.x + seg, b.last.y + std::tan(a) * seg));
        dir = -dir;
    }
}

void appendFeature(Builder& b, TerrainGenType type, double len, double d, Rng& r) {
    switch (type) {
        case TerrainGenType::Flat: featureFlat(b, len); break;
        case TerrainGenType::Hills: featureHills(b, len, d, r); break;
        case TerrainGenType::Stairs: featureStairs(b, len, d, r); break;
        case TerrainGenType::Gaps: featureGaps(b, len, d, r); break;
        case TerrainGenType::Rubble: featureRubble(b, len, d, r); break;
        case TerrainGenType::Slope: featureSlope(b, len, d, r); break;
        case TerrainGenType::Mixed: {
            const double end = b.last.x + len;
            while (b.last.x < end - 1.0) {
                const auto sub = (TerrainGenType)r.nextInt(1, (int)TerrainGenType::Mixed);  // skip Flat/Mixed
                const double segLen = std::min(end - b.last.x, r.nextDouble(6.0, 12.0));
                appendFeature(b, sub, segLen, d, r);
                featureFlat(b, 1.0);
            }
            break;
        }
    }
}

}  // namespace

TerrainDesign generateTerrain(const GeneratorParams& params) {
    TerrainDesign t;
    t.generator = params;
    t.generator.enabled = true;
    t.generator.difficulty = std::max(0.0, params.difficulty);  // unbounded; 1 = old max
    t.generator.length = std::max(2.0, params.length);
    t.name = std::string(terrainGenTypeName(params.type)) + " #" + std::to_string(params.seed);
    t.surfaces.clear();

    // Mix the seed so nearby seeds give unrelated terrain.
    uint64_t s = params.seed * 0x9E3779B97F4A7C15ULL + 0xD1B54A32D192ED03ULL;
    s ^= s >> 31;
    Rng r(s);

    Builder b(t);
    b.start(Vec2(kStartPadLeft, kLegacyGroundTop));
    featureFlat(b, kStartPadRight - kStartPadLeft);
    appendFeature(b, params.type, t.generator.length, t.generator.difficulty, r);
    t.finishX = b.last.x;
    featureFlat(b, kRunOut);
    b.finish();

    double lowest = kLegacyGroundTop;
    for (auto& surf : t.surfaces)
        for (auto& p : surf.points) lowest = std::min(lowest, p.y);
    t.spawnX = 0.0;
    t.killY = lowest - 1.0;
    if (params.mirror) t.mirrorX(t.spawnX);  // leftward course
    return t;
}

bool parseGeneratorSpec(const std::string& spec, GeneratorParams& out, std::string* err) {
    GeneratorParams p = out;
    p.enabled = true;
    std::stringstream ss(spec);
    std::string tok;
    bool first = true;
    while (std::getline(ss, tok, ',')) {
        if (tok.empty()) continue;
        const size_t eq = tok.find('=');
        if (first && eq == std::string::npos) {
            if (!terrainGenTypeFromString(tok, p.type)) {
                setErr(err, "unknown terrain type '" + tok + "'");
                return false;
            }
            first = false;
            continue;
        }
        first = false;
        if (eq == std::string::npos) {
            setErr(err, "expected key=value, got '" + tok + "'");
            return false;
        }
        const std::string k = tok.substr(0, eq), v = tok.substr(eq + 1);
        char* end = nullptr;
        const double num = std::strtod(v.c_str(), &end);
        if (k == "type") {
            if (!terrainGenTypeFromString(v, p.type)) {
                setErr(err, "unknown terrain type '" + v + "'");
                return false;
            }
            continue;
        }
        if (k == "dir") {
            if (v == "left")
                p.mirror = true;
            else if (v == "right")
                p.mirror = false;
            else {
                setErr(err, "dir must be left or right, got '" + v + "'");
                return false;
            }
            continue;
        }
        if (end == v.c_str()) {
            setErr(err, "bad number for " + k + ": '" + v + "'");
            return false;
        }
        if (k == "seed")
            p.seed = (uint64_t)std::max(0.0, num);
        else if (k == "difficulty" || k == "d")
            p.difficulty = std::max(0.0, num);
        else if (k == "length" || k == "len")
            p.length = std::max(2.0, num);
        else {
            setErr(err, "unknown key '" + k + "'");
            return false;
        }
    }
    out = p;
    return true;
}

std::string formatGeneratorSpec(const GeneratorParams& p) {
    std::ostringstream ss;
    ss << terrainGenTypeName(p.type) << ",seed=" << p.seed << ",difficulty=" << p.difficulty << ",length=" << p.length;
    if (p.mirror) ss << ",dir=left";
    return ss.str();
}

}  // namespace mech
