#include "terrain/terrain.h"
#include "terrain/terrain_generator.h"
#include "robot/robot_design.h"
#include "physics/physics.h"
#include "util/mini_json.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

namespace mech {

namespace {
constexpr const char* kFormat = "neuralmech-terrain";
constexpr int kVersion = 1;
const char* kGenNames[kTerrainGenTypeCount] = {"flat", "hills", "stairs", "gaps", "rubble", "slope", "mixed"};

void setErr(std::string* err, const std::string& m) {
    if (err) *err = m;
}

// Axis-aligned half extents of a rotated box.
Vec2 boxHalfExtents(const TerrainObstacle& o) {
    const double c = std::fabs(std::cos(o.angle)), s = std::fabs(std::sin(o.angle));
    return Vec2(c * o.w * 0.5 + s * o.h * 0.5, s * o.w * 0.5 + c * o.h * 0.5);
}
}  // namespace

const char* terrainGenTypeName(TerrainGenType t) {
    int i = (int)t;
    return (i >= 0 && i < kTerrainGenTypeCount) ? kGenNames[i] : "flat";
}

bool terrainGenTypeFromString(const std::string& s, TerrainGenType& out) {
    std::string l = s;
    std::transform(l.begin(), l.end(), l.begin(), [](unsigned char c) { return (char)std::tolower(c); });
    for (int i = 0; i < kTerrainGenTypeCount; ++i)
        if (l == kGenNames[i]) {
            out = (TerrainGenType)i;
            return true;
        }
    return false;
}

TerrainDesign TerrainDesign::flatDefault() {
    TerrainDesign t;
    t.name = "Flat";
    TerrainSurface s;
    s.friction = 0.95;
    s.points = {Vec2(-20.0, kLegacyGroundTop - 1.0), Vec2(-20.0, kLegacyGroundTop), Vec2(20.0, kLegacyGroundTop),
                Vec2(20.0, kLegacyGroundTop - 1.0)};
    t.surfaces.push_back(std::move(s));
    t.killY = kLegacyGroundTop - 5.0;
    return t;
}

double TerrainDesign::heightAt(double x) const {
    double best = -std::numeric_limits<double>::infinity();
    for (const auto& s : surfaces) {
        for (size_t i = 0; i + 1 < s.points.size(); ++i) {
            const Vec2& a = s.points[i];
            const Vec2& b = s.points[i + 1];
            const double lo = std::min(a.x, b.x), hi = std::max(a.x, b.x);
            if (x < lo - 1e-9 || x > hi + 1e-9) continue;
            double y;
            if (hi - lo < 1e-9)
                y = std::max(a.y, b.y);
            else
                y = a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x);
            best = std::max(best, y);
        }
    }
    for (const auto& o : obstacles) {
        Vec2 he = boxHalfExtents(o);
        if (std::fabs(x - o.pos.x) <= he.x) best = std::max(best, o.pos.y + he.y);
    }
    return std::isfinite(best) ? best : killY;
}

double TerrainDesign::maxHeightOver(double x0, double x1) const {
    if (x1 < x0) std::swap(x0, x1);
    double best = std::max(heightAt(x0), heightAt(x1));
    for (const auto& s : surfaces)
        for (const auto& p : s.points)
            if (p.x >= x0 && p.x <= x1) best = std::max(best, p.y);
    for (const auto& o : obstacles) {
        Vec2 he = boxHalfExtents(o);
        if (o.pos.x + he.x >= x0 && o.pos.x - he.x <= x1) best = std::max(best, o.pos.y + he.y);
    }
    return best;
}

void TerrainDesign::extentX(double& minX, double& maxX) const {
    minX = std::numeric_limits<double>::infinity();
    maxX = -minX;
    for (const auto& s : surfaces)
        for (const auto& p : s.points) {
            minX = std::min(minX, p.x);
            maxX = std::max(maxX, p.x);
        }
    for (const auto& o : obstacles) {
        Vec2 he = boxHalfExtents(o);
        minX = std::min(minX, o.pos.x - he.x);
        maxX = std::max(maxX, o.pos.x + he.x);
    }
    if (!std::isfinite(minX)) {
        minX = -20.0;
        maxX = 20.0;
    }
}

Vec2 TerrainDesign::spawnOffset(const RobotDesign& design) const {
    Vec2 mn, mx;
    if (!design.bounds(mn, mx)) return Vec2(spawnX, heightAt(spawnX) - kLegacyGroundTop);
    double offY = heightAt(spawnX) - kLegacyGroundTop;
    const double under = maxHeightOver(mn.x + spawnX, mx.x + spawnX);
    offY = std::max(offY, under + 0.02 - mn.y);
    return Vec2(spawnX, offY);
}

void TerrainDesign::instantiate(PhysicsWorld& world) const {
    world.clearStatic();
    for (const auto& s : surfaces) world.addStaticChain(s.points, s.friction);
    for (const auto& o : obstacles) {
        auto b = std::make_unique<Body>(0.0);
        b->shape = Body::Box;
        b->width = o.w;
        b->height = o.h;
        b->position = o.pos;
        b->angle = o.angle;
        b->isStatic = true;
        b->friction = o.friction;
        b->restitution = 0.0;
        world.addBody(std::move(b));
    }
}

void TerrainDesign::mirrorX(double about) {
    auto mx = [about](double x) { return 2.0 * about - x; };
    for (auto& s : surfaces) {
        for (auto& p : s.points) p.x = mx(p.x);
        std::reverse(s.points.begin(), s.points.end());  // keep polylines left to right
    }
    for (auto& o : obstacles) {
        o.pos.x = mx(o.pos.x);
        o.angle = -o.angle;
    }
    spawnX = mx(spawnX);
    if (hasFinish()) finishX = mx(finishX);
}

void TerrainDesign::regenerate() {
    if (!generator.enabled) return;
    const std::string keepTileset = tileset;
    *this = generateTerrain(generator);
    tileset = keepTileset;
}

// ---------------------------------------------------------------------------
// JSON
// ---------------------------------------------------------------------------

std::string TerrainDesign::toJson() const {
    std::ostringstream o;
    o.precision(9);
    o << "{\n"
      << "  \"format\": \"" << kFormat << "\",\n"
      << "  \"version\": " << kVersion << ",\n"
      << "  \"name\": \"" << json::escape(name) << "\",\n"
      << "  \"spawnX\": " << spawnX << ",\n";
    o << "  \"tileset\": \"" << (tileset.empty() ? std::string("none") : json::escape(tileset)) << "\",\n";
    if (hasFinish()) o << "  \"finishX\": " << finishX << ",\n";
    o << "  \"killY\": " << killY << ",\n"
      << "  \"genEnabled\": " << (generator.enabled ? 1 : 0) << ",\n"
      << "  \"genType\": \"" << terrainGenTypeName(generator.type) << "\",\n"
      << "  \"genSeed\": " << generator.seed << ",\n"
      << "  \"genLength\": " << generator.length << ",\n"
      << "  \"genDifficulty\": " << generator.difficulty << ",\n";
    if (generator.mirror) o << "  \"genMirror\": 1,\n";
    o << "  \"surfaces\": [\n";
    for (size_t i = 0; i < surfaces.size(); ++i) {
        const auto& s = surfaces[i];
        o << "    {\"friction\": " << s.friction << ", \"points\": [";
        for (size_t k = 0; k < s.points.size(); ++k) o << (k ? ", " : "") << s.points[k].x << ", " << s.points[k].y;
        o << "]}" << (i + 1 < surfaces.size() ? "," : "") << "\n";
    }
    o << "  ],\n  \"obstacles\": [\n";
    for (size_t i = 0; i < obstacles.size(); ++i) {
        const auto& b = obstacles[i];
        o << "    {\"x\": " << b.pos.x << ", \"y\": " << b.pos.y << ", \"angle\": " << b.angle << ", \"w\": " << b.w
          << ", \"h\": " << b.h << ", \"friction\": " << b.friction << "}" << (i + 1 < obstacles.size() ? "," : "")
          << "\n";
    }
    o << "  ]\n}\n";
    return o.str();
}

bool TerrainDesign::fromJson(const std::string& text, std::string* err) {
    using namespace json;
    if (extractValue(text, "format") != kFormat) {
        setErr(err, "not a NeuralMech terrain file");
        return false;
    }
    const int version = toInt(extractValue(text, "version"), 0);
    if (version < 1 || version > kVersion) {
        setErr(err, "unsupported terrain file version " + std::to_string(version));
        return false;
    }
    TerrainDesign t;
    t.surfaces.clear();
    t.name = extractValue(text, "name");
    const std::string ts = extractValue(text, "tileset");
    t.tileset = ts.empty() ? std::string(kDefaultTileset) : ts == "none" ? std::string() : ts;
    t.spawnX = toDouble(extractValue(text, "spawnX"), 0.0);
    const std::string fin = extractValue(text, "finishX");
    t.finishX = fin.empty() ? NAN : toDouble(fin, NAN);
    t.killY = toDouble(extractValue(text, "killY"), -5.0);
    t.generator.enabled = toInt(extractValue(text, "genEnabled"), 0) != 0;
    if (!terrainGenTypeFromString(extractValue(text, "genType"), t.generator.type))
        t.generator.type = TerrainGenType::Hills;
    t.generator.seed = (uint64_t)toDouble(extractValue(text, "genSeed"), 1.0);
    t.generator.length = toDouble(extractValue(text, "genLength"), 40.0);
    t.generator.difficulty = toDouble(extractValue(text, "genDifficulty"), 0.3);
    t.generator.mirror = toInt(extractValue(text, "genMirror"), 0) != 0;

    forEachArrayObject(text, "surfaces", [&](const std::string& obj) {
        TerrainSurface s;
        s.friction = toDouble(extractValue(obj, "friction"), 0.95);
        auto nums = parseNumberArray(obj, "points");
        for (size_t i = 0; i + 1 < nums.size(); i += 2) s.points.emplace_back(nums[i], nums[i + 1]);
        if (s.points.size() >= 2) t.surfaces.push_back(std::move(s));
    });
    forEachArrayObject(text, "obstacles", [&](const std::string& obj) {
        TerrainObstacle b;
        b.pos = Vec2(toDouble(extractValue(obj, "x")), toDouble(extractValue(obj, "y")));
        b.angle = toDouble(extractValue(obj, "angle"), 0.0);
        b.w = std::max(0.02, toDouble(extractValue(obj, "w"), 0.5));
        b.h = std::max(0.02, toDouble(extractValue(obj, "h"), 0.5));
        b.friction = toDouble(extractValue(obj, "friction"), 0.8);
        t.obstacles.push_back(b);
    });

    // A generated terrain is authoritative from its params (hand edits require "bake").
    if (t.generator.enabled) {
        std::string keepName = t.name;
        t.regenerate();
        if (!keepName.empty()) t.name = keepName;
    }
    if (t.surfaces.empty() && t.obstacles.empty()) {
        setErr(err, "terrain has no geometry");
        return false;
    }
    if (t.name.empty()) t.name = "Terrain";
    *this = std::move(t);
    return true;
}

bool TerrainDesign::saveToFile(const std::string& path, std::string* err) const {
    std::ofstream f(path);
    if (!f) {
        setErr(err, "cannot open " + path + " for writing");
        return false;
    }
    f << toJson();
    if (!f.good()) {
        setErr(err, "write failed for " + path);
        return false;
    }
    return true;
}

bool TerrainDesign::loadFromFile(const std::string& path, std::string* err) {
    for (const std::string& p : {path, "../" + path, "../../" + path}) {
        std::ifstream f(p);
        if (!f) continue;
        std::stringstream ss;
        ss << f.rdbuf();
        return fromJson(ss.str(), err);
    }
    setErr(err, "cannot open " + path);
    return false;
}

}  // namespace mech
