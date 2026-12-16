#include "game/shop.h"
#include "game/campaign.h"
#include "robot/controller_layout.h"
#include "robot/part_catalog.h"
#include "robot/robot_design.h"
#include "robot/robot_pack.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace mech {

namespace fs = std::filesystem;

namespace {
constexpr int kSkillPrice = 40;

// The pack's design as it is inside the pack (its network links read "packfiles/<file>").
bool packDesign(const std::string& packName, RobotPack& pack, RobotDesign& design) {
    const std::string file = shopPackFile(packName);
    return !file.empty() && pack.loadFromFile(file) && design.fromJsonString(pack.designText);
}

// The controller that has a skill of that name; null = none.
const DesignSubsystem* subsystemWithSkill(const RobotDesign& d, const std::string& skill, const DesignSkill** found = nullptr) {
    const auto has = [&](const DesignSubsystem& s) {
        for (const DesignSkill& k : s.skills)
            if (k.name == skill) {
                if (found) *found = &k;
                return true;
            }
        return false;
    };
    if (has(d.mainSub)) return &d.mainSub;
    for (const DesignSubsystem& s : d.subsystems)
        if (has(s)) return &s;
    return nullptr;
}

std::string titled(std::string s) {
    std::replace(s.begin(), s.end(), '_', ' ');
    if (!s.empty()) s[0] = (char)std::toupper((unsigned char)s[0]);
    return s;
}

// Adds the pack's skill to the first of `candidates` that has the body it was trained on.
// True: `into` has it now (or had it already; then `wrote` stays false).
bool installSkill(const std::string& packName, const std::string& skill, const std::vector<std::string>& candidates,
                  std::string& into, bool& wrote, std::string& why) {
    wrote = false;
    RobotPack pack;
    RobotDesign src;
    if (!packDesign(packName, pack, src)) return why = "the robot pack '" + packName + "' is missing", false;
    const DesignSkill* sk = nullptr;
    const DesignSubsystem* from = subsystemWithSkill(src, skill, &sk);
    if (!from) return why = "'" + packName + "' has no skill '" + skill + "'", false;
    const std::string netName = fs::path(sk->network).filename().generic_string();
    const RobotPack::File* net = nullptr;
    for (const RobotPack::File& f : pack.files)
        if (f.name == netName) net = &f;
    if (!net) return why = "the skill '" + skill + "' of '" + packName + "' has no trained network", false;
    const uint32_t body = buildControllerLayout(src, from->id, ControllerRole::Driver).hash();

    for (const std::string& file : candidates) {
        RobotDesign d;
        DesignLinks links;
        if (!d.loadFromFile(file, &links)) continue;
        DesignSubsystem* to = from->id == 0 ? &d.mainSub : d.findSubsystem(from->id);
        if (!to || to->mode != DesignSubsystem::Mode::Switched) continue;
        if (buildControllerLayout(d, to->id, ControllerRole::Driver).hash() != body) continue;
        into = file;
        for (const DesignSkill& k : to->skills)
            if (k.name == skill) return true;  // it is there already
        // The network goes where a design's slot networks live: <name>_networks/ next to it.
        const fs::path dir = fs::path(file).parent_path() / (fs::path(file).stem().generic_string() + "_networks");
        std::error_code ec;
        fs::create_directories(dir, ec);
        fs::path netFile = dir / (skill + ".json");
        for (int n = 2; fs::exists(netFile, ec); ++n) netFile = dir / (skill + "_" + std::to_string(n) + ".json");
        {
            std::ofstream f(netFile, std::ios::binary);
            f << net->text;
            if (!f.good()) return why = "could not write " + netFile.generic_string(), false;
        }
        DesignSkill added = *sk;
        added.network = netFile.generic_string();
        to->skills.push_back(added);
        // Its test key comes along, unless that key already does something on this robot.
        for (const TestKey& key : src.testKeys) {
            if (key.subsystem != from->id || key.skill != skill) continue;
            bool taken = false;
            for (const TestKey& mine : d.testKeys) taken = taken || mine.key == key.key || mine.sameTarget(key);
            if (!taken) d.testKeys.push_back(key);
        }
        if (!d.saveToFile(file, &links)) return why = "could not write " + file, false;
        wrote = true;
        return true;
    }
    why = "none of your robots has the body it was trained on (the robot '" + titled(packName) + "')";
    return false;
}
}  // namespace

std::string shopPackFile(const std::string& pack) {
    if (pack.empty() || pack.find_first_of("/\\:") != std::string::npos) return "";
    std::error_code ec;
    for (const char* up : {"", "../", "../../"}) {
        const std::string file = std::string(up) + kStarterRobotDir + "/" + pack + kRobotPackExt;
        if (fs::is_regular_file(file, ec)) return file;
    }
    return "";
}

std::vector<std::string> shopPackNames() {
    std::vector<std::string> out;
    std::error_code ec;
    const std::string ext = kRobotPackExt;
    for (const char* up : {"", "../", "../../"}) {
        const std::string dir = std::string(up) + kStarterRobotDir;
        if (!fs::is_directory(dir, ec)) continue;
        for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
            const std::string name = it->path().filename().generic_string();
            if (name.size() > ext.size() && name.compare(name.size() - ext.size(), std::string::npos, ext) == 0)
                out.push_back(name.substr(0, name.size() - ext.size()));
        }
        break;
    }
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<std::string> shopPackSkills(const std::string& packName) {
    std::vector<std::string> out;
    RobotPack pack;
    RobotDesign d;
    if (!packDesign(packName, pack, d)) return out;
    for (const DesignSkill& k : d.mainSub.skills) out.push_back(k.name);
    for (const DesignSubsystem& s : d.subsystems)
        for (const DesignSkill& k : s.skills) out.push_back(k.name);
    return out;
}

int defaultShopPrice(const ShopItem& item) {
    switch (item.kind) {
        case ShopItem::Kind::Part: {
            const CatalogEntry* e = findCatalogEntry(item.id);
            return e ? std::max(1, (int)std::lround(e->cost)) : 0;
        }
        case ShopItem::Kind::Robot: {
            RobotPack pack;
            RobotDesign d;
            return packDesign(item.id, pack, d) ? std::max(1, (int)std::lround(designCost(d))) : 0;
        }
        case ShopItem::Kind::Skill: return kSkillPrice;
    }
    return 0;
}

std::vector<ShopOffer> shopOffers(const LevelShop& shop, const StorySave& story) {
    std::vector<ShopOffer> out;
    for (const ShopItem& item : parseShopStock(shop.stock)) {
        ShopOffer o;
        o.item = item;
        o.price = item.price >= 0 ? item.price : defaultShopPrice(item);
        o.owned = story.owns(item.key());
        switch (item.kind) {
            case ShopItem::Kind::Part: {
                const CatalogEntry* e = findCatalogEntry(item.id);
                o.label = e ? e->label : titled(item.id);
                o.about = e ? "Part (" + e->category + "): " + e->about : "";
                if (!e) o.problem = "there is no part '" + item.id + "'";
                break;
            }
            case ShopItem::Kind::Robot: {
                RobotPack pack;
                RobotDesign d;
                const bool ok = packDesign(item.id, pack, d);
                o.label = "Robot: " + titled(item.id);
                if (!ok)
                    o.problem = "there is no robot pack '" + item.id + "'";
                else {
                    size_t skills = d.mainSub.skills.size();
                    for (const DesignSubsystem& s : d.subsystems) skills += s.skills.size();
                    o.about = "A trained robot of " + std::to_string(d.parts.size()) + " parts" +
                              (skills ? ", " + std::to_string(skills) + " skills" : "") + ". Yours to open in the workshop.";
                }
                break;
            }
            case ShopItem::Kind::Skill: {
                RobotPack pack;
                RobotDesign d;
                o.label = "Skill: " + titled(item.skill);
                o.about = "A trained skill for the robot '" + titled(item.id) + "' (it fits that body only).";
                if (!packDesign(item.id, pack, d))
                    o.problem = "there is no robot pack '" + item.id + "'";
                else if (!subsystemWithSkill(d, item.skill))
                    o.problem = "'" + item.id + "' has no skill '" + item.skill + "'";
                break;
            }
        }
        out.push_back(o);
    }
    return out;
}

bool buyOffer(const ShopOffer& offer, StorySave& story, std::string* why) {
    const auto no = [&](const std::string& t) {
        if (why) *why = t;
        return false;
    };
    if (!offer.problem.empty()) return no("Not for sale: " + offer.problem);
    if (offer.owned || story.owns(offer.item.key())) return no("You have that already");
    if (story.credits() < offer.price)
        return no("Not enough credits: " + std::to_string(offer.price) + " needed, you have " + std::to_string(story.credits()));
    story.addCredits(-offer.price);
    switch (offer.item.kind) {
        case ShopItem::Kind::Part: story.own(offer.item.id); break;
        case ShopItem::Kind::Robot: story.ownRobot(offer.item.id); break;
        case ShopItem::Kind::Skill: story.ownSkill(offer.item.key()); break;
    }
    return true;
}

InstallReport installOwned(const StorySave& story, const std::string& robotsDir, const std::string& preferDesign) {
    InstallReport rep;
    std::error_code ec;
    for (const std::string& robot : story.robots()) {
        const std::string file = (fs::path(robotsDir) / (robot + ".json")).generic_string();
        if (fs::exists(file, ec)) continue;
        RobotPack pack;
        std::string err;
        const std::string src = shopPackFile(robot);
        if (src.empty() || !pack.loadFromFile(src, &err)) {
            rep.notes.push_back("Robot '" + robot + "': " + (src.empty() ? "its pack is missing" : err));
            continue;
        }
        fs::create_directories(robotsDir, ec);
        if (unpackRobot(pack, robotsDir, robot, &err).empty())
            rep.notes.push_back("Robot '" + robot + "': " + err);
        else
            rep.notes.push_back("The robot '" + titled(robot) + "' is among your robots (File > Open)");
    }
    if (story.skills().empty()) return rep;
    // Every design of the folder (packs are not designs), the preferred one first.
    std::vector<std::string> designs;
    if (!preferDesign.empty() && fs::is_regular_file(preferDesign, ec)) designs.push_back(fs::path(preferDesign).generic_string());
    std::vector<std::string> found;
    for (fs::directory_iterator it(robotsDir, ec), end; !ec && it != end; it.increment(ec)) {
        const std::string name = it->path().filename().generic_string();
        if (!it->is_regular_file(ec) || it->path().extension() != ".json") continue;
        if (name.size() >= std::string(kRobotPackExt).size() &&
            name.compare(name.size() - std::string(kRobotPackExt).size(), std::string::npos, kRobotPackExt) == 0)
            continue;
        found.push_back(it->path().generic_string());
    }
    std::sort(found.begin(), found.end());
    for (const std::string& f : found)
        if (std::find(designs.begin(), designs.end(), f) == designs.end()) designs.push_back(f);
    for (const std::string& key : story.skills()) {
        const size_t colon = key.find(':');
        if (colon == std::string::npos) continue;
        const std::string pack = key.substr(0, colon), skill = key.substr(colon + 1);
        std::string into, why;
        bool wrote = false;
        if (!installSkill(pack, skill, designs, into, wrote, why))
            rep.notes.push_back("Skill '" + skill + "' is yours but not on a robot yet: " + why);
        else if (wrote) {
            rep.notes.push_back("Skill '" + skill + "' added to " + fs::path(into).stem().generic_string());
            rep.changed.push_back(into);
        }
    }
    return rep;
}

}  // namespace mech
