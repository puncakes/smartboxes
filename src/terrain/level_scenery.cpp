#include "terrain/level_scenery.h"
#include "util/mini_json.h"
#include <algorithm>
#include <sstream>

namespace mech {

namespace {
const char* const kSlotNames[kSceneSlotCount] = {"backdrop", "behind", "actors", "front", "foreground"};
const char* const kSlotLabels[kSceneSlotCount] = {"Backdrop", "Behind the walkway", "With the actors", "Front edge",
                                                  "Foreground"};
}  // namespace

const char* sceneSlotName(SceneLayer::Slot s) {
    return kSlotNames[std::clamp((int)s, 0, kSceneSlotCount - 1)];
}
const char* sceneSlotLabel(SceneLayer::Slot s) {
    return kSlotLabels[std::clamp((int)s, 0, kSceneSlotCount - 1)];
}

const SceneLayer* Scenery::findLayer(int id) const {
    for (const SceneLayer& l : layers)
        if (l.id == id) return &l;
    return nullptr;
}
SceneLayer* Scenery::findLayer(int id) {
    for (SceneLayer& l : layers)
        if (l.id == id) return &l;
    return nullptr;
}
int Scenery::layerIndex(int id) const {
    for (size_t i = 0; i < layers.size(); ++i)
        if (layers[i].id == id) return (int)i;
    return -1;
}
int Scenery::decorIndex(int id) const {
    for (size_t i = 0; i < decor.size(); ++i)
        if (decor[i].id == id) return (int)i;
    return -1;
}
int Scenery::nextLayerId() const {
    int id = 1;
    for (const SceneLayer& l : layers) id = std::max(id, l.id + 1);
    return id;
}
int Scenery::nextDecorId() const {
    int id = 1;
    for (const SceneDecor& d : decor) id = std::max(id, d.id + 1);
    return id;
}

void Scenery::addDefaultLayers() {
    if (!layers.empty()) return;
    using Slot = SceneLayer::Slot;
    const auto add = [&](const char* name, Slot slot, double parallax, double shade) {
        SceneLayer l;
        l.id = nextLayerId();
        l.name = name;
        l.slot = slot;
        l.parallax = parallax;
        l.shade = shade;
        layers.push_back(l);
    };
    add("Far background", Slot::Backdrop, 0.3, 0.75);
    add("Background", Slot::Backdrop, 0.7, 0.9);
    add("Behind", Slot::Behind, 1.0, 1.0);
    add("Front", Slot::Front, 1.0, 1.0);
    add("Foreground", Slot::Foreground, 1.3, 0.35);
}

void Scenery::removeLayer(int id) {
    decor.erase(std::remove_if(decor.begin(), decor.end(), [&](const SceneDecor& d) { return d.layer == id; }),
                decor.end());
    layers.erase(std::remove_if(layers.begin(), layers.end(), [&](const SceneLayer& l) { return l.id == id; }),
                 layers.end());
}

void Scenery::mirrorX(double about) {
    for (SceneDecor& d : decor) {
        d.pos.x = 2.0 * about - d.pos.x;
        d.angle = -d.angle;
        d.flip = !d.flip;
    }
}

// Keys are prefixed per nesting level ("sl", "dc"): mini_json lookups are first-match.
std::string Scenery::toJsonMembers() const {
    std::ostringstream o;
    o.precision(9);
    if (!layers.empty()) {
        o << ",\n  \"scLayers\": [\n";
        for (size_t i = 0; i < layers.size(); ++i) {
            const SceneLayer& l = layers[i];
            o << "    {\"slId\": " << l.id << ", \"slName\": \"" << json::escape(l.name) << "\", \"slSlot\": \""
              << sceneSlotName(l.slot) << "\"";
            if (l.usesParallax()) o << ", \"slParallax\": " << l.parallax;
            if (l.shade != 1.0) o << ", \"slShade\": " << l.shade;
            if (l.opacity != 1.0) o << ", \"slOpacity\": " << l.opacity;
            o << "}" << (i + 1 < layers.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!decor.empty()) {
        o << ",\n  \"scDecor\": [\n";
        for (size_t i = 0; i < decor.size(); ++i) {
            const SceneDecor& d = decor[i];
            o << "    {\"dcId\": " << d.id << ", \"dcLayer\": " << d.layer << ", \"dcArt\": \"" << json::escape(d.art)
              << "\", \"dcX\": " << d.pos.x << ", \"dcY\": " << d.pos.y;
            if (d.scale != 1.0) o << ", \"dcScale\": " << d.scale;
            if (d.angle != 0.0) o << ", \"dcAngle\": " << d.angle;
            if (d.flip) o << ", \"dcFlip\": 1";
            if (!d.name.empty()) o << ", \"dcName\": \"" << json::escape(d.name) << "\"";
            o << "}" << (i + 1 < decor.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    return o.str();
}

void Scenery::fromJson(const std::string& text) {
    using namespace json;
    layers.clear();
    decor.clear();
    forEachArrayObject(text, "scLayers", [&](const std::string& obj) {
        SceneLayer l;
        l.id = toInt(extractValue(obj, "slId"), nextLayerId());
        l.name = extractValue(obj, "slName");
        const std::string slot = extractValue(obj, "slSlot");
        for (int i = 0; i < kSceneSlotCount; ++i)
            if (slot == kSlotNames[i]) l.slot = (SceneLayer::Slot)i;
        l.parallax = std::clamp(toDouble(extractValue(obj, "slParallax"), 1.0), 0.0, 3.0);
        l.shade = std::clamp(toDouble(extractValue(obj, "slShade"), 1.0), 0.0, 1.0);
        l.opacity = std::clamp(toDouble(extractValue(obj, "slOpacity"), 1.0), 0.0, 1.0);
        if (findLayer(l.id)) l.id = nextLayerId();
        layers.push_back(l);
    });
    forEachArrayObject(text, "scDecor", [&](const std::string& obj) {
        SceneDecor d;
        d.id = toInt(extractValue(obj, "dcId"), nextDecorId());
        d.layer = toInt(extractValue(obj, "dcLayer"), 0);
        d.art = extractValue(obj, "dcArt");
        d.pos = Vec2(toDouble(extractValue(obj, "dcX")), toDouble(extractValue(obj, "dcY")));
        d.scale = std::clamp(toDouble(extractValue(obj, "dcScale"), 1.0), 0.05, 20.0);
        d.angle = toDouble(extractValue(obj, "dcAngle"), 0.0);
        d.flip = toInt(extractValue(obj, "dcFlip"), 0) != 0;
        d.name = extractValue(obj, "dcName");
        if (decorIndex(d.id) >= 0) d.id = nextDecorId();
        if (findLayer(d.layer)) decor.push_back(d);  // an object without its layer could never be drawn
    });
}

}  // namespace mech
