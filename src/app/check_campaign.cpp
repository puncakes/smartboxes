// --check-campaign, --pack-robot, --unpack-robot: the campaign's file and robots as single files.
#include "app/modes.h"
#include "game/campaign.h"
#include "game/level_catalog.h"
#include "robot/robot_pack.h"
#include "util/profile.h"
#include <iostream>

namespace mech {

int checkCampaignFiles() {
    std::vector<std::string> lines;
    const bool ok = checkCampaign(kCampaignLevelDir, kStarterRobotDir, lines);
    for (const std::string& l : lines) std::cout << l << "\n";
    return ok ? 0 : 1;
}

int packRobotFile(const std::string& designPath, const std::string& outPath) {
    if (designPath.empty()) {
        std::cerr << "--pack-robot needs --design FILE\n";
        return 1;
    }
    RobotPack pack;
    std::string err;
    std::vector<std::string> notes;
    if (!packRobot(designPath, pack, &err, &notes) || !pack.saveToFile(outPath, &err)) {
        std::cerr << "Could not pack: " << err << "\n";
        return 1;
    }
    for (const std::string& n : notes) std::cout << "Note: " << n << "\n";
    std::cout << "Packed '" << pack.name << "' with " << pack.files.size() << " file"
              << (pack.files.size() == 1 ? "" : "s") << " into " << outPath << "\n";
    for (const RobotPack::File& f : pack.files) std::cout << "  " << f.name << " (" << f.text.size() << " bytes)\n";
    return 0;
}

int unpackRobotFile(const std::string& packPath) {
    RobotPack pack;
    std::string err;
    if (!pack.loadFromFile(packPath, &err)) {
        std::cerr << "Could not unpack: " << err << "\n";
        return 1;
    }
    const std::string dir = profile::path("robots");
    const std::string file = unpackRobot(pack, dir, freeRobotName(dir, pack.name), &err);
    if (file.empty()) {
        std::cerr << "Could not unpack: " << err << "\n";
        return 1;
    }
    std::cout << "Unpacked " << pack.files.size() << " file" << (pack.files.size() == 1 ? "" : "s") << " to " << file
              << "\n";
    return 0;
}

}  // namespace mech
