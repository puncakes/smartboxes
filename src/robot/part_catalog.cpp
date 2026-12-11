#include "robot/part_catalog.h"
#include "util/mini_json.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace mech {

namespace {

// Library order of the known categories; others follow in the order they turn up.
int categoryRank(const std::string& c) {
    static const char* kOrder[] = {"Cores", "Heads", "Arms", "Weapons", "Legs", "Mobility", "Tails"};
    for (int i = 0; i < (int)(sizeof(kOrder) / sizeof(kOrder[0])); ++i)
        if (c == kOrder[i]) return i;
    return 100;
}

std::vector<CatalogEntry> loadCatalog() {
    namespace fs = std::filesystem;
    std::vector<CatalogEntry> out;
    std::error_code ec;
    // Next to the binary, or (run from a build folder) in the source tree.
    for (const char* dir : {"parts", "../parts", "../../parts"}) {
        std::vector<fs::path> files;
        for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
            if (it->is_regular_file(ec) && it->path().extension() == ".json") files.push_back(it->path());
        if (files.empty()) continue;
        std::sort(files.begin(), files.end());
        for (const fs::path& f : files) {
            CatalogEntry e;
            loadCatalogEntry(f.generic_string(), e);
            out.push_back(std::move(e));
        }
        break;
    }
    std::stable_sort(out.begin(), out.end(), [](const CatalogEntry& a, const CatalogEntry& b) {
        return categoryRank(a.category) < categoryRank(b.category);
    });
    return out;
}

}  // namespace

bool loadCatalogEntry(const std::string& path, CatalogEntry& e) {
    e = CatalogEntry();
    e.id = std::filesystem::path(path).stem().generic_string();
    e.label = e.id;
    e.category = "Parts";
    std::ifstream f(path);
    if (!f) {
        e.problem = "cannot read the file";
        return false;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    e.fragment.name.clear();
    e.fragment.fromJsonString(text);
    if (!e.fragment.name.empty()) e.label = e.fragment.name;
    if (const std::string c = json::extractValue(text, "catCategory"); !c.empty()) e.category = c;
    e.about = json::extractValue(text, "catAbout");
    e.orientAway = json::extractValue(text, "catOrient") == "away";

    for (const DesignPart& p : e.fragment.parts)
        if (p.name == kCatalogHostName) {
            e.hostId = p.id;
            break;
        }
    const size_t own = e.fragment.parts.size() - (e.root() ? 0 : 1);
    if (own == 0) {
        e.problem = "no parts";
        return false;
    }
    if (e.root()) {
        e.mount = e.fragment.parts.front().pos;
    } else {
        bool joined = false;
        for (const DesignJoint& j : e.fragment.joints)
            if (j.bodyA == e.hostId || j.bodyB == e.hostId) {
                e.mount = j.anchor;
                joined = true;
                break;
            }
        if (!joined) {
            e.problem = "no joint to @host";
            return false;
        }
    }
    e.cost = designCost(e.fragment, e.hostId);
    return true;
}

const std::vector<CatalogEntry>& partCatalog() {
    static const std::vector<CatalogEntry> catalog = loadCatalog();
    return catalog;
}

const CatalogEntry* findCatalogEntry(const std::string& id) {
    for (const CatalogEntry& e : partCatalog())
        if (e.id == id) return &e;
    return nullptr;
}

std::vector<int> placeCatalogEntry(RobotDesign& design, const CatalogEntry& e, int hostId, Vec2 at) {
    if (!e.problem.empty()) return {};
    if (e.root()) return design.attachFragment(e.fragment, -1, -1, at - e.mount);
    const DesignPart* host = design.findPart(hostId);
    if (!host) return {};
    double turn = 0.0;
    if (e.orientAway) {
        const Vec2 d = at - host->pos;
        if (d.length() > 1e-6) turn = std::atan2(d.y, d.x);
    }
    return design.attachFragment(e.fragment, e.hostId, hostId, at - e.mount, e.mount, turn);
}

bool applyCatalogRoot(RobotDesign& design, const CatalogEntry& e, int partId) {
    DesignPart* p = design.findPart(partId);
    if (!p || !e.problem.empty() || !e.root() || e.fragment.parts.size() != 1) return false;
    const DesignPart& src = e.fragment.parts.front();
    p->shape = src.shape;
    p->width = src.width;
    p->height = src.height;
    p->radius = src.radius;
    p->verts = src.verts;
    p->mass = src.mass;
    p->friction = src.friction;
    p->restitution = src.restitution;
    p->material = src.material;
    p->hp = src.hp;
    p->art = src.art;
    p->sockets = src.sockets;
    p->name = src.name;
    return true;
}

bool nearestSocket(const RobotDesign& design, Vec2 world, double maxDist, int& partId, Vec2& socket) {
    double best = maxDist;
    bool found = false;
    for (const DesignPart& p : design.parts)
        for (const Vec2& s : p.sockets) {
            const Vec2 w = p.pos + s.rotated(p.angle);
            const double d = (w - world).length();
            if (d <= best) {
                best = d;
                partId = p.id;
                socket = w;
                found = true;
            }
        }
    return found;
}

double designCost(const RobotDesign& d, int skipPartId) {
    double c = 0.0;
    for (const DesignPart& p : d.parts) {
        if (p.id == skipPartId) continue;
        const double autoHp = kPartHpBase + kPartHpPerKg * p.mass;
        c += 2.0 + 3.0 * p.mass + std::max(0.0, p.hitPoints() - autoHp) * 0.1;
    }
    for (const DesignJoint& j : d.joints) c += j.physicalMotor() ? 3.0 + 0.05 * std::fabs(j.maxForce) : 1.0;
    for (const DesignThruster& t : d.thrusters) {
        if (t.body == skipPartId) continue;
        switch (t.mode) {
            case DesignThruster::Mode::Continuous: c += 4.0 + 0.5 * std::fabs(t.maxForce); break;
            case DesignThruster::Mode::Impulse: c += 4.0 + 1.5 * t.impulse; break;
            case DesignThruster::Mode::Gun: c += 6.0 + 0.6 * t.damage / std::max(0.05, t.cooldown) + 0.5 * t.range; break;
        }
        if (t.gimbalRange > 0.0) c += 3.0;
    }
    for (const DesignSensor& s : d.sensors)
        if (s.body != skipPartId) c += 2.0 + s.extraInputs() + (s.grip != DesignSensor::Grip::None ? 4.0 : 0.0);
    for (const DesignRaySensor& s : d.raySensors)
        if (s.body != skipPartId) c += 2.0 + s.count * (1.0 + (s.senseHitType ? 1.0 : 0.0) + (s.senseEnemy ? 1.0 : 0.0));
    for (const DesignScanner& s : d.scanners)
        if (s.body != skipPartId) c += 2.0 + s.count;
    return std::round(c);
}

}  // namespace mech
