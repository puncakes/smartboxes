// Hand-placed scenery (terrain/level_scenery.h): one slot of layers at a time, between the passes
// of the terrain. Every view draws: sky and biome layers -> Backdrop -> drawTerrainBack -> Behind ->
// Actors -> the robots / characters -> drawTerrainFront -> Front -> level elements ->
// drawTerrainForeground -> Foreground.
#include "render/renderer.h"
#include "render/sprite.h"
#include "terrain/terrain.h"
#include <algorithm>
#include <cmath>

namespace mech {

void sceneDecorCorners(const SceneDecor& d, const Vec2& pos, const SceneTransform& xf, Vec2 out[4]) {
    double w = 1.0, h = 1.0;
    scenerySize(d.art, w, h);
    w *= d.scale * xf.size;
    h *= d.scale * xf.size;
    const Vec2 base = xf.apply(pos);
    const double c = std::cos(d.angle), s = std::sin(d.angle);
    const double local[4][2] = {{-w * 0.5, 0.0}, {w * 0.5, 0.0}, {w * 0.5, h}, {-w * 0.5, h}};
    for (int k = 0; k < 4; ++k)
        out[k] = Vec2(base.x + local[k][0] * c - local[k][1] * s, base.y + local[k][0] * s + local[k][1] * c);
}

void Renderer::drawScenery(const TerrainDesign& terrain, SceneLayer::Slot slot, const SceneDraw& how) {
    const Scenery& sc = terrain.scenery;
    if (sc.decor.empty() || how.alpha <= 0.0) return;
    for (const SceneLayer& layer : sc.layers) {
        if (layer.slot != slot) continue;
        if (how.hiddenLayers &&
            std::find(how.hiddenLayers->begin(), how.hiddenLayers->end(), layer.id) != how.hiddenLayers->end())
            continue;
        const SceneTransform xf = sceneTransform(layer);
        const double layerA = how.alpha * layer.opacity;
        if (layerA <= 0.0) continue;
        for (size_t i = 0; i < sc.decor.size(); ++i) {
            const SceneDecor& d = sc.decor[i];
            if (d.layer != layer.id) continue;
            const bool posed = how.poses && i < how.poses->size();
            const bool visible = !posed || (*how.poses)[i].visible;
            const double a = layerA * (visible ? 1.0 : how.ghostAlpha);
            if (a <= 0.0) continue;
            Vec2 q[4];
            sceneDecorCorners(d, posed ? (*how.poses)[i].pos : d.pos, xf, q);
            const Sprite* sprite = findScenery(d.art);
            if (!sprite) {  // a missing picture: a box of its size, so it can still be found and replaced
                glColor4d(0.75, 0.3, 0.7, 0.35 * a);
                glBegin(GL_QUADS);
                for (const Vec2& p : q) glVertex2d(p.x, p.y);
                glEnd();
                continue;
            }
            const double u0 = d.flip ? 1.0 : 0.0, u1 = 1.0 - u0;
            const double uv[4][2] = {{u0, 1.0}, {u1, 1.0}, {u1, 0.0}, {u0, 0.0}};  // image row 0 = the top
            glEnable(GL_TEXTURE_2D);
            glBindTexture(GL_TEXTURE_2D, sprite->tex);
            glColor4d(layer.shade, layer.shade, layer.shade, a);
            glBegin(GL_QUADS);
            for (int k = 0; k < 4; ++k) {
                glTexCoord2d(uv[k][0], uv[k][1]);
                glVertex2d(q[k].x, q[k].y);
            }
            glEnd();
            glBindTexture(GL_TEXTURE_2D, 0);
            glDisable(GL_TEXTURE_2D);
        }
    }
}

}  // namespace mech
