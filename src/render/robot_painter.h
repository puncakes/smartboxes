#pragma once
#include "render/color.h"
#include "render/renderer.h"
#include "render/sprite.h"
#include "render/render_settings.h"
#include "robot/robot.h"
#include "robot/robot_design.h"

namespace mech {

// Draws robots and design items the same way in every view (main canvas, preview window, session
// views): bodies, joints, thrusters and sensors go through one code path whether they belong to
// the edited design or to a simulated robot. What is shown follows the render settings.
class RobotPainter {
public:
    RobotPainter(Renderer& renderer, const RenderSettings& settings, const RobotDesign& design)
        : _renderer(renderer), _render(settings), _design(design) {}

    // ---- Shapes ----
    void drawBody(const Body& b, const Color& color);
    void drawBodyOutline(const Body& b, const Color& color, double thickness);
    void drawDesignPart(const DesignPart& p, const Color& color);
    void drawDesignPartOutline(const DesignPart& p, const Color& color, double thickness);

    // ---- Attachments and joints ----
    void drawJoint(Vec2 anchorA, Vec2 anchorB, const Color& color, double thickness = 1.0);
    void drawSliderJoint(Vec2 anchorA, Vec2 anchorB, double axisWorldAngle, bool wheel, double a);
    void drawThruster(Vec2 pos, Vec2 dir, double force, bool selected = false, double alphaMul = 1.0);
    // Gun: a barrel along its line of fire (dir), with a muzzle flash while `firing`.
    void drawGun(Vec2 pos, Vec2 dir, bool firing, bool selected = false, double alphaMul = 1.0);
    void drawSensor(Vec2 pos, double radius, const Color& color);
    void drawRaySensorGizmo(const DesignRaySensor& s, bool selected, double alpha);  // design-time fan
    void drawScannerGizmo(const DesignScanner& s, bool selected, double alpha);

    // ---- Items of the edited design (a selected item draws highlighted, at full alpha) ----
    void drawDesignPartItem(const DesignPart& p, bool selected);
    void drawDesignJoint(const DesignJoint& j, bool selected);
    void drawDesignThruster(const DesignThruster& t, bool selected);
    void drawDesignSensor(const DesignSensor& s, bool selected);
    // Where catalog parts snap on: every part's sockets (shown while one is being placed).
    void drawSockets(const RobotDesign& design);
    // A design fragment fitted into a size x size square around (cx, cy) of the current (UI) space:
    // its parts only, as their art where they have some. `skipPartId`: a part left out (a catalog
    // entry's "@host").
    static void drawThumbnail(Renderer& renderer, const RobotDesign& fragment, int skipPartId, double cx, double cy,
                              double size, double alpha = 1.0);

    // ---- Simulated robots; alphaMul fades the whole robot (non-leader "ghosts") ----
    // Bodies, coloured per RenderSettings::colorMode.
    void drawRobotBodies(const Robot& robot, bool highlight, double alphaMul, double fitNorm, int index,
                         bool replayTint = false, bool dead = false);
    // Joints, thrusters and contact sensors (green while touching).
    void drawRobotSimDetails(const Robot& robot, double alphaMul = 1.0);
    void drawRobotOverlays(const Robot& robot, double alphaMul);  // velocity / centre of mass
    void drawRobotRays(const Robot& robot, double alphaMul);  // live rays (VisionRays layer)
    void queueRobotShadow(const Robot& robot, double alphaMul);  // 2.5D contact shadows (before the terrain)

    // Robot no longer updating fitness (or fallen, if the render settings say so).
    bool isRobotDead(const Robot& r) const { return r.scoringStopped() || (_render.fallenIsDead && r.fallen()); }

private:
    // The sprite a part with this art is drawn with (null: its flat shape).
    const Sprite* artOf(const std::string& art) const;

    Renderer& _renderer;
    const RenderSettings& _render;
    const RobotDesign& _design;  // the edited design (hosts of design-time gizmos)
};

}  // namespace mech
