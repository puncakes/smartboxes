#pragma once

#include "render/color.h"
#include "mech_math.h"
#include "terrain/level_scenery.h"
#include <vector>
#include <GLFW/glfw3.h>
#if defined(__APPLE__)
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif

namespace mech {

struct TerrainDesign;
struct Tileset;
struct Sprite;
struct CharacterSheet;
class LevelProgress;

class Renderer {
public:
    Renderer() = default;
    ~Renderer();

    bool init(int width, int height, const char* title);
    void shutdown();

    void beginFrame();
    // Like beginFrame() but centred on (centerX, centerY) with the given half-height.
    void beginFrameCentered(double centerX, double centerY, double halfH);
    void endFrame();

    // Draw a filled box centered at position, size (w,h), angle in radians
    void drawBox(const Vec2& position, double angle, double w, double h, const Color& color);

    // Draw a circle
    void drawCircle(const Vec2& position, double radius, const Color& color);

    // Draw a line segment
    void drawLine(const Vec2& p1, const Vec2& p2, const Color& color, double thickness = 1.0);

    // Outline versions of drawBox / drawCircle (line loop, thickness in pixels)
    void drawBoxOutline(const Vec2& position, double angle, double w, double h, const Color& color,
                        double thickness = 1.0);
    void drawCircleOutline(const Vec2& position, double radius, const Color& color, double thickness = 1.0);

    // Convex polygon from part-local vertices, placed at position/angle.
    void drawPolygon(const Vec2& position, double angle, const std::vector<Vec2>& localVerts, const Color& color);
    void drawPolygonOutline(const Vec2& position, double angle, const std::vector<Vec2>& localVerts, const Color& color,
                            double thickness = 1.0);
    // Capsule along the local x axis: `length` includes the caps, `diameter` is its thickness.
    void drawCapsule(const Vec2& position, double angle, double length, double diameter, const Color& color);
    void drawCapsuleOutline(const Vec2& position, double angle, double length, double diameter, const Color& color,
                            double thickness = 1.0);

    // Part art (render/sprite.h) stretched over a w x h box at position / angle; tint multiplies its colours.
    void drawSprite(const Sprite& sprite, const Vec2& position, double angle, double w, double h, const Color& tint);
    // One frame of an animated character (render/character_sprite.h), standing on `feet`:
    // animation `anim` at `time` seconds into it, mirrored when `facing` is negative. `scale` 1 =
    // the sheet's own size (its pixels per metre).
    void drawCharacter(const CharacterSheet& sheet, const std::string& anim, double time, const Vec2& feet, int facing,
                       double scale, const Color& tint);
    // How story actors are shown by drawLevelElements, set by whoever draws the frame:
    // `clock` runs their animations (seconds; it keeps running while a level's own time stands
    // still), `speaker` is the index of the actor that speaks in a conversation the level's cues
    // know nothing about (the player's, in a location; -1 = none).
    // `answered`: conversations are played by whoever draws (the player answers), so the lines a
    // Talk action would play by itself are not shown.
    struct StoryView {
        double clock = 0.0;
        int speaker = -1;
        bool answered = false;
        // The player's character is at watchX: actors standing within a few metres turn to it.
        bool watch = false;
        double watchX = 0.0;
    };
    StoryView storyView;

    // Connected line strip whose alpha fades linearly from aStart to aEnd
    void drawPolyline(const std::vector<Vec2>& pts, const Color& color, double aStart, double aEnd,
                      double thickness = 1.0);

    // Draw a small thruster flame (scale multiplies its length/width)
    void drawThruster(const Vec2& position, const Vec2& direction, double force, double scale = 1.0,
                      double alpha = 0.6);

    // Draw measurement ticks on top of the ground so motion is readable.
    // groundTopY is the world Y of the top face of the ground, fromX/toX is
    // the world X range to cover.
    void drawGroundMarkers(double groundTopY, double fromX, double toX, double alpha = 1.0);
    // Same, following the terrain surface (no ticks over gaps).
    void drawGroundMarkers(const TerrainDesign& terrain, double fromX, double toX, double alpha = 1.0);
    // Level elements of a terrain: zones (goal green, hazard red, checkpoint blue) and collectible
    // items. With `progress` (the watched robot's), items it collected fade to a ring and
    // zones of objectives it completed dim. selZone / selItem: index highlighted by the terrain editor.
    // `fade` (the level designer): how strongly each kind is drawn, so what the mode at hand does
    // not edit steps back; null = everything as usual.
    struct LevelFade {
        double zones = 1.0, triggers = 1.0, items = 1.0, enemies = 1.0, props = 1.0, npcs = 1.0;
    };
    void drawLevelElements(const TerrainDesign& terrain, double alpha, const LevelProgress* progress = nullptr,
                           int selZone = -1, int selItem = -1, int selEnemy = -1, int selProp = -1, int selNpc = -1,
                           const LevelFade* fade = nullptr);

    // Filled terrain (surfaces down to viewBottom, obstacles) plus spawn/finish
    // markers. Colour is the fill; the surface edge is drawn lighter.
    void drawTerrain(const TerrainDesign& terrain, double viewBottom, const Color& color);
    // drawTerrain in two halves so robots can stand mid-walkway in the 2.5D look:
    // back (walls, walkway tops, shadows, obstacle sides) -> robots inside
    // beginActors()/endActors() -> front (front faces, rims, obstacle fronts,
    // spawn/finish markers). Without a tileset or depth, back draws everything.
    void drawTerrainBack(const TerrainDesign& terrain, double viewBottom, const Color& color);
    void drawTerrainFront(const TerrainDesign& terrain, double viewBottom, double alpha = 1.0);
    // Where robots are drawn: physics positions projected half way across the
    // walkway (identity unless the last drawTerrainBack used the depth look).
    struct ActorTransform {
        double scale = 1.0;
        Vec2 offset = Vec2(0.0, 0.0);
        Vec2 apply(const Vec2& p) const { return Vec2(p.x * scale + offset.x, p.y * scale + offset.y); }
        Vec2 invert(const Vec2& p) const { return Vec2((p.x - offset.x) / scale, (p.y - offset.y) / scale); }
    };
    ActorTransform actorTransform() const;
    // The mid-walkway transform a view with this world rect would use (pure math;
    // the caller decides whether the depth look applies).
    static ActorTransform actorTransformFor(double left, double right, double bottom, double top);
    // Hand-placed scenery (terrain/level_scenery.h, render/scenery_renderer.cpp). A layer's objects
    // go through its transform: a position p is drawn at p * scale + offset, sizes times `size`
    // (parallax layers move without shrinking; the walkway's edges shrink as the walkway does).
    using SceneTransform = mech::SceneTransform;
    // Pure math: the transform a view with this world rect gives the layer. `depth`: the 2.5D
    // look is on (as for actorTransformFor, the caller knows).
    static SceneTransform sceneTransformFor(const SceneLayer& layer, double left, double right, double bottom,
                                            double top, bool depth);
    SceneTransform sceneTransform(const SceneLayer& layer) const;  // in the view being drawn
    struct SceneDraw {
        double alpha = 1.0;
        // A run's story (storyAt): where each object is and whether it is there, parallel to
        // Scenery::decor. Null = everything as placed.
        const std::vector<DecorPose>* poses = nullptr;
        double ghostAlpha = 0.0;  // objects that are not there are drawn this faint (the designer)
        const std::vector<int>* hiddenLayers = nullptr;  // the level designer: ids of layers switched off
    };
    // The layers of one slot, in list order. Call once per slot, in the draw order given at the
    // top of scenery_renderer.cpp.
    void drawScenery(const TerrainDesign& terrain, SceneLayer::Slot slot, const SceneDraw& how);
    void drawScenery(const TerrainDesign& terrain, SceneLayer::Slot slot) { drawScenery(terrain, slot, SceneDraw()); }

    void beginActors();  // pushes the actor transform onto the modelview matrix
    void beginActors(const ActorTransform& xf);
    void endActors();
    // Parallax backdrop of the terrain's tileset over the given world rect
    // (no-op without a tileset). Draw before the terrain.
    void drawTerrainBackground(const TerrainDesign& terrain, double left, double right, double bottom, double top,
                               double alpha = 1.0);
    // 2.5D look for tileset terrains: set per view (world rect) before drawing it.
    // Enabled: walkway top faces / extruded obstacles toward a vanishing point at
    // the eye, layered parallax background, contact shadows and foreground props.
    void setDepthView(double left, double right, double bottom, double top, bool enabled);
    // Soft shadow on the walkway top face under a body (depth view only). Queue
    // before drawTerrain(), which draws them at floor depth (under obstacles and
    // step fronts) and clears the queue.
    void queueContactShadow(const Vec2& pos, double halfWidth, double alpha = 1.0);
    // Near-camera silhouettes, drawn after robots (depth view only).
    void drawTerrainForeground(const TerrainDesign& terrain, double left, double right, double bottom, double top,
                               double alpha = 1.0);

    GLFWwindow* window() const { return _window; }

    int width() const { return _width; }
    int height() const { return _height; }
    void setSize(int w, int h) {
        _width = w;
        _height = h;
    }

    // Push a sub-viewport (e.g. for a zoomed follow-camera corner). Clips drawing
    // to the given pixel rect and sets up an orthographic projection for it.
    void pushSubViewport(int x, int y, int w, int h, double left, double right, double bottom, double top);
    // Restore the full-framebuffer viewport and the main projection.
    void popSubViewport();

    // UI overlay helpers (pixel coordinates, origin bottom-left)
    void pushUI();
    void popUI();

    // Custom world projection (for editor camera)
    void beginFrameWithCamera(double left, double right, double bottom, double top);
    void setProjection(double left, double right, double bottom, double top);

private:
    void drawMarkerTick(double x, double groundY, int xi, double alpha);
    // Textured surfaces + obstacles; false if the terrain has no usable tileset.
    bool drawTerrainTextured(const TerrainDesign& terrain, double viewBottom, double alpha, bool front);
    void drawTerrainFlat(const TerrainDesign& terrain, double viewBottom, const Color& color);
    void drawTerrainMarkers(const TerrainDesign& terrain, double alpha);  // spawn + finish
    Vec2 depthBack(const Vec2& p, bool clampUp) const;  // back-edge point of a front point

    void resolveShadows(const TerrainDesign& terrain);  // queue -> _shadows (ground lookups once per frame)
    void drawQueuedShadows(const Tileset& ts, bool onObstacles, bool nearHalf);
    void drawTerrainDepth(const TerrainDesign& t, const Tileset& ts, double alpha, bool nearHalf);
    void drawObstacleExtrusions(const TerrainDesign& t, const Tileset& ts, double alpha, bool nearHalf);
    void drawTerrainDecor(const TerrainDesign& t, const Tileset& ts, double alpha, bool front);

    struct QueuedShadow {
        Vec2 pos;
        double halfWidth, alpha;
    };
    std::vector<QueuedShadow> _shadowQueue;
    struct ResolvedShadow {
        Vec2 c;
        double rx = 0, ry = 0, alpha = 0;
        bool onObstacle = false;
    };
    std::vector<ResolvedShadow> _shadows;
    bool _depthOn = false;
    bool _actorsMidDepth = false;  // set by drawTerrainBack
    double _eyeX = 0.0, _eyeY = 0.0;

    GLFWwindow* _window = nullptr;
    int _width = 0, _height = 0;

    // Current main-window orthographic projection (stored so sub-viewports can
    // restore it).
    double _projLeft = 0.0, _projRight = 0.0;
    double _projBottom = 0.0, _projTop = 0.0;
};

// The four corners of a scenery object as it is drawn through its layer's transform, counter-
// clockwise from its bottom left (`pos`: where it is now, in its layer's coordinates). The level
// designer picks and outlines objects with the same corners.
void sceneDecorCorners(const SceneDecor& d, const Vec2& pos, const SceneTransform& xf, Vec2 out[4]);

}  // namespace mech
