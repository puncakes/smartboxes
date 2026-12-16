#pragma once
#include "game/story_save.h"
#include "terrain/level_shop.h"
#include <string>
#include <vector>

namespace mech {

// One row of an open shop: an item of its stock as the player sees it.
struct ShopOffer {
    ShopItem item;
    std::string label;  // "Jump Jet", "Robot: Walker", "Skill: jump"
    std::string about;  // one line under it
    int price = 0;
    bool owned = false;
    std::string problem;  // why it cannot be sold at all (unknown part, no such pack or skill); "" = fine
};

// A shipped robot pack by name: robots/<name>.robot.json next to the binary ("" = there is none).
std::string shopPackFile(const std::string& pack);
// The shipped robot packs (robots/*.robot.json), sorted, and the skills one has, in design order.
std::vector<std::string> shopPackNames();
std::vector<std::string> shopPackSkills(const std::string& pack);
// What an item costs when its stock entry names no price: a part its catalog cost, a robot what
// its design costs to build, a skill a flat fee.
int defaultShopPrice(const ShopItem& item);
// The shop's stock, priced and labelled, with what the story owns marked.
std::vector<ShopOffer> shopOffers(const LevelShop& shop, const StorySave& story);
// Pays for it and makes it the story's. False + `why`: owned already, too few credits, not for sale.
// The files a robot or a skill brings are installOwned's job.
bool buyOffer(const ShopOffer& offer, StorySave& story, std::string* why = nullptr);

// Brings the player's robots folder (`robotsDir`: the profile's robots/) in line with what the
// story owns. A robot that is owned but has no copy there is unpacked (a copy that exists is the
// player's and is left alone). A skill that is owned but not in any robot yet is added to a robot
// that has the body it was trained on (the same controller layout: a network fits nothing else),
// `preferDesign` first: the skill entry, its network file and its test key.
struct InstallReport {
    std::vector<std::string> notes;  // what was done / could not be, one line each (for toasts and logs)
    std::vector<std::string> changed;  // design files written (a robot that is open has to be loaded again)
};
InstallReport installOwned(const StorySave& story, const std::string& robotsDir, const std::string& preferDesign = "");

}  // namespace mech
