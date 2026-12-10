// Part-level pieces of a design: material and joint names, DesignPart geometry (hit test, area,
// bounds, polygon normalisation).
#include "robot/robot_design.h"
#include <cmath>
#include <algorithm>

namespace mech {

const char* partMaterialName(PartMaterial m) {
    switch (m) {
        case PartMaterial::Rubber: return "Rubber";
        case PartMaterial::Metal: return "Metal";
        case PartMaterial::Wood: return "Wood";
        case PartMaterial::Ice: return "Ice";
        default: return "Custom";
    }
}
PartMaterial partMaterialFromName(const std::string& s) {
    for (int i = 0; i < kPartMaterialCount; ++i)
        if (s == partMaterialName((PartMaterial)i)) return (PartMaterial)i;
    return PartMaterial::Custom;
}
bool partMaterialValues(PartMaterial m, double& f, double& r, double& d) {
    switch (m) {
        case PartMaterial::Rubber:
            f = 1.2;
            r = 0.6;
            d = 1.2;
            return true;
        case PartMaterial::Metal:
            f = 0.4;
            r = 0.05;
            d = 8.0;
            return true;
        case PartMaterial::Wood:
            f = 0.6;
            r = 0.15;
            d = 0.7;
            return true;
        case PartMaterial::Ice:
            f = 0.03;
            r = 0.05;
            d = 0.9;
            return true;
        default: return false;
    }
}
const char* jointTypeName(DesignJoint::Type t) {
    switch (t) {
        case DesignJoint::Type::Piston: return "Piston";
        case DesignJoint::Type::Wheel: return "Wheel";
        default: return "Hinge";
    }
}
const char* jointControlName(DesignJoint::Control c) {
    switch (c) {
        case DesignJoint::Control::Servo: return "Servo";
        case DesignJoint::Control::Spring: return "Spring";
        case DesignJoint::Control::Passive: return "Passive";
        default: return "Speed";
    }
}

static bool pointInConvex(const std::vector<Vec2>& v, Vec2 p) {
    if (v.size() < 3) return false;
    // Works for either winding: all cross products share a sign.
    int sign = 0;
    for (size_t i = 0; i < v.size(); ++i) {
        Vec2 a = v[i], b = v[(i + 1) % v.size()];
        double c = Vec2::cross(b - a, p - a);
        if (std::fabs(c) < 1e-9) continue;
        int sg = c > 0 ? 1 : -1;
        if (sign == 0)
            sign = sg;
        else if (sg != sign)
            return false;
    }
    return true;
}

bool DesignPart::contains(Vec2 wp) const {
    Vec2 local = (wp - pos).unrotated(angle);
    switch (shape) {
        case Box: return std::fabs(local.x) <= width * 0.5 + 1e-5 && std::fabs(local.y) <= height * 0.5 + 1e-5;
        case Circle: return local.length() <= radius + 1e-5;
        case Capsule: {
            const double r = height * 0.5, h = std::max(0.0, width * 0.5 - r);
            const double cx = std::clamp(local.x, -h, h);
            return (local - Vec2(cx, 0)).length() <= r + 1e-5;
        }
        case Polygon: return pointInConvex(verts, local);
    }
    return false;
}

double DesignPart::area() const {
    switch (shape) {
        case Box: return width * height;
        case Circle: return M_PI * radius * radius;
        case Capsule: {
            const double r = height * 0.5, len = std::max(0.0, width - height);
            return M_PI * r * r + len * height;
        }
        case Polygon: {
            double a = 0;
            for (size_t i = 0; i < verts.size(); ++i) a += Vec2::cross(verts[i], verts[(i + 1) % verts.size()]);
            return std::fabs(a) * 0.5;
        }
    }
    return 0.0;
}

double DesignPart::boundRadius() const {
    switch (shape) {
        case Circle: return radius;
        case Box: return 0.5 * std::sqrt(width * width + height * height);
        case Capsule: return width * 0.5;
        case Polygon: {
            double r = 0;
            for (auto& v : verts) r = std::max(r, v.length());
            return r;
        }
    }
    return 0.0;
}

Vec2 DesignPart::halfExtents() const {
    const double c = std::fabs(std::cos(angle)), s = std::fabs(std::sin(angle));
    switch (shape) {
        case Circle: return Vec2(radius, radius);
        case Box: return Vec2(c * width * 0.5 + s * height * 0.5, s * width * 0.5 + c * height * 0.5);
        case Capsule: {
            const double r = height * 0.5, h = std::max(0.0, width * 0.5 - r);
            return Vec2(c * h + r, s * h + r);
        }
        case Polygon: {
            Vec2 e(0, 0);
            for (auto& v : verts) {
                Vec2 w = v.rotated(angle);
                e.x = std::max(e.x, std::fabs(w.x));
                e.y = std::max(e.y, std::fabs(w.y));
            }
            return e;
        }
    }
    return Vec2(0, 0);
}

void DesignPart::cycleShape() {
    // Box -> Circle -> Capsule -> Polygon -> Box, keeping roughly the same size.
    switch (shape) {
        case DesignPart::Box:
            radius = std::max(width, height) * 0.5;
            shape = DesignPart::Circle;
            break;
        case DesignPart::Circle:
            width = radius * 2.0;
            height = std::max(0.05, radius * 0.8);
            shape = DesignPart::Capsule;
            break;
        case DesignPart::Capsule:
            shape = DesignPart::Polygon;
            height = std::max(height, width * 0.6);
            makeRegularPolygon(5);
            break;
        case DesignPart::Polygon:
            shape = DesignPart::Box;
            verts.clear();
            break;
    }
}

void DesignPart::normalizePolygon() {
    if (shape != Polygon) return;
    // Andrew's monotone chain.
    std::vector<Vec2> pts = verts;
    std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    pts.erase(std::unique(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return (a - b).length() < 1e-4; }), pts.end());
    std::vector<Vec2> hull;
    if (pts.size() >= 3) {
        hull.resize(pts.size() * 2);
        size_t k = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            while (k >= 2 && Vec2::cross(hull[k - 1] - hull[k - 2], pts[i] - hull[k - 2]) <= 1e-9) --k;
            hull[k++] = pts[i];
        }
        for (size_t i = pts.size() - 1, t = k + 1; i > 0; --i) {
            while (k >= t && Vec2::cross(hull[k - 1] - hull[k - 2], pts[i - 1] - hull[k - 2]) <= 1e-9) --k;
            hull[k++] = pts[i - 1];
        }
        hull.resize(k - 1);
    }
    if (hull.size() < 3) {
        makeRegularPolygon(std::max(3, (int)verts.size()));
        return;
    }
    while (hull.size() > 8) {
        // Drop the vertex whose removal loses the least area.
        size_t best = 0;
        double bestA = 1e300;
        for (size_t i = 0; i < hull.size(); ++i) {
            const Vec2 a = hull[(i + hull.size() - 1) % hull.size()], b = hull[i], c = hull[(i + 1) % hull.size()];
            const double area = std::fabs(Vec2::cross(b - a, c - a));
            if (area < bestA) {
                bestA = area;
                best = i;
            }
        }
        hull.erase(hull.begin() + best);
    }
    verts = hull;
    double mx = 0, my = 0;
    for (auto& v : verts) {
        mx = std::max(mx, std::fabs(v.x));
        my = std::max(my, std::fabs(v.y));
    }
    width = std::max(0.05, 2 * mx);
    height = std::max(0.05, 2 * my);
}

void DesignPart::makeRegularPolygon(int sides) {
    sides = std::clamp(sides, 3, 8);
    verts.clear();
    for (int i = 0; i < sides; ++i) {
        const double a = M_PI / 2 + 2.0 * M_PI * i / sides;  // point up, counter-clockwise
        verts.push_back(Vec2(std::cos(a) * width * 0.5, std::sin(a) * height * 0.5));
    }
}

}  // namespace mech
