#pragma once

#include "mech_math.h"
#include <string>
#include <vector>

namespace mech {

// Hand-placed scenery: pictures (gfx/scenery/<art>.png, 64 pixels per metre, standing on their
// bottom edge) on draw layers. It is a look only: nothing collides with it, no simulation code
// reads it, and it is not part of a level's proof.
//
// A layer's slot says where it is drawn between the passes of the terrain:
//   Backdrop   behind the ground. `parallax` (< 1) is how fast it follows the camera: an object
//              at p is drawn at p * parallax + eye * (1 - parallax), so far things lag behind.
//   Behind     on the walkway's back edge (a little smaller, as the biome's back decor)
//   Actors     at the robots' / characters' depth, drawn before them
//   Front      on the walkway's front edge, over the actors
//   Foreground over everything; parallax > 1 moves faster than the world
// Layers are drawn slot by slot, within a slot in list order, objects in list order.
struct SceneLayer {
    enum class Slot { Backdrop, Behind, Actors, Front, Foreground };
    int id = 0;
    std::string name;
    Slot slot = Slot::Behind;
    double parallax = 1.0;  // Backdrop and Foreground only
    double shade = 1.0;  // brightness of everything on it (0 = black silhouettes)
    double opacity = 1.0;

    bool usesParallax() const { return slot == Slot::Backdrop || slot == Slot::Foreground; }
};
constexpr int kSceneSlotCount = 5;
const char* sceneSlotName(SceneLayer::Slot s);  // "backdrop", "behind", ... (JSON)
const char* sceneSlotLabel(SceneLayer::Slot s);  // "Backdrop", "Behind the walkway", ...

// One picture. `pos` is the middle of its bottom edge, in its layer's coordinates.
struct SceneDecor {
    int id = 0;
    int layer = 0;  // SceneLayer::id
    std::string art;  // gfx/scenery/<art>.png
    std::string name;  // optional: what events and lists call it
    Vec2 pos;
    double scale = 1.0;
    double angle = 0.0;  // radians, about `pos`
    bool flip = false;  // mirrored left-right
};

// How a layer's objects reach the view: a position p is drawn at p * scale + offset, sizes times
// `size` (parallax layers move without shrinking; the walkway's edges shrink as the walkway does).
// Renderer::sceneTransformFor computes it.
struct SceneTransform {
    double scale = 1.0;
    Vec2 offset = Vec2(0.0, 0.0);
    double size = 1.0;
    Vec2 apply(const Vec2& p) const { return Vec2(p.x * scale + offset.x, p.y * scale + offset.y); }
    Vec2 invert(const Vec2& p) const { return Vec2((p.x - offset.x) / scale, (p.y - offset.y) / scale); }
};

// Where a scenery object is at some moment of a run (events can show, hide and move them).
struct DecorPose {
    Vec2 pos;
    bool visible = true;
};

struct Scenery {
    std::vector<SceneLayer> layers;
    std::vector<SceneDecor> decor;

    bool empty() const { return layers.empty() && decor.empty(); }
    const SceneLayer* findLayer(int id) const;
    SceneLayer* findLayer(int id);
    int layerIndex(int id) const;  // -1 = no such layer
    int decorIndex(int id) const;
    int nextLayerId() const;
    int nextDecorId() const;
    // The five layers a new scene starts with (far background 0.3, background 0.7, behind, front,
    // foreground 1.3); nothing if there are layers already.
    void addDefaultLayers();
    // Removes a layer and everything on it.
    void removeLayer(int id);
    void mirrorX(double about);

    // ",\n  \"scLayers\": [...], \"scDecor\": [...]" (nothing when empty): appended after every
    // other member of a terrain file.
    std::string toJsonMembers() const;
    void fromJson(const std::string& text);
};

}  // namespace mech
