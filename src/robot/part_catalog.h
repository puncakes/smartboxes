#pragma once
#include "robot/robot_design.h"
#include <string>
#include <vector>

namespace mech {

// The part catalog: ready-made, art-backed robot parts, one file per entry in parts/ (copied next to
// the binary, like levels/). An entry file is a design file, so the editor opens and saves it, plus
// three header keys that the editor does not write (add them by hand after saving):
//   "catCategory": the library category, "catAbout": one short line,
//   "catOrient": "away" = turned so that its +x points away from the host's centre (default: as drawn).
// The design's name is the entry's label, the file's stem its id.
//
// A part named "@host" stands for the part the entry is mounted on: it is never placed, the joints
// and attachments on it go to the clicked part, and the anchor of its first joint is the mount point
// (what lands on the click, or on the socket the click snapped to). An entry without "@host" is a
// root (a torso core): placed freely, or dropped on an existing part, which then takes its shape,
// physics, art and sockets.
struct CatalogEntry {
    std::string id, label, about, category;
    bool orientAway = false;
    RobotDesign fragment;
    int hostId = -1;  // id of the "@host" part in `fragment` (-1 = a root)
    Vec2 mount;  // the mount point in fragment coordinates (a root: where its first part is)
    double cost = 0.0;  // designCost() of what gets placed
    std::string problem;  // why it cannot be placed ("" = fine)
    bool root() const { return hostId < 0; }
};

constexpr const char* kCatalogHostName = "@host";
constexpr double kSocketSnap = 0.22;  // a click this close to a socket (m) lands on it

// Every entry of parts/, by category (Cores, Heads, Arms, Weapons, Legs, Mobility, Tails, then the
// rest) and file name. Loaded on first use; broken files are listed with their `problem`.
const std::vector<CatalogEntry>& partCatalog();
const CatalogEntry* findCatalogEntry(const std::string& id);
bool loadCatalogEntry(const std::string& path, CatalogEntry& out);

// Adds the entry to the design: mounted on part `hostId` with its mount point at `at`, or (a root)
// freely with its first part at `at`. Returns the new part ids (empty = refused).
std::vector<int> placeCatalogEntry(RobotDesign& design, const CatalogEntry& entry, int hostId, Vec2 at);
// A single-part root dropped on an existing part: that part becomes the entry's (shape, physics, hit
// points, art, sockets); its id, place and joints stay.
bool applyCatalogRoot(RobotDesign& design, const CatalogEntry& entry, int partId);
// The socket nearest to `world` within `maxDist`, over every part: its part id and world position.
bool nearestSocket(const RobotDesign& design, Vec2 world, double maxDist, int& partId, Vec2& socket);

// What a design costs to build, in credits: every part (mass, extra hit points), joint (motor
// strength), thruster / gun (force, damage rate, range) and sensor (inputs) has a price, so it does
// not matter whether something came from the catalog or was shaped by hand. `skipPartId`: a part
// left out (a catalog entry's "@host").
double designCost(const RobotDesign& design, int skipPartId = -1);

}  // namespace mech
