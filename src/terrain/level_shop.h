#pragma once
#include <string>
#include <vector>

namespace mech {

// One thing a shop sells. As text (how a shop's stock is stored and typed): "part:ID",
// "robot:PACK", "skill:PACK:SKILL", each with an optional "=PRICE" ("part:jump_jet=40").
//   Part:  a part-catalog entry; owning it opens it in the workshop's Parts Library.
//   Robot: a robot pack of robots/ (design + trained networks); buying it puts a copy among the
//          player's robots.
//   Skill: one trained skill of a robot pack, added to a robot of the player's that has the body
//          it was trained on.
struct ShopItem {
    enum class Kind { Part, Robot, Skill };
    Kind kind = Kind::Part;
    std::string id;  // catalog id / pack name
    std::string skill;  // Skill: its name in the pack's design
    int price = -1;  // credits; -1 = the default for what it is (game/shop.h)

    // What the story owns it as: "jump_jet", "walker", "walker:jump".
    std::string key() const { return kind == Kind::Skill ? id + ":" + skill : id; }
    std::string text() const;  // back to "part:jump_jet=40"
};
// False (and `why`, when given) for a term that is not an item.
bool parseShopItem(const std::string& term, ShopItem& out, std::string* why = nullptr);
// A stock list: items separated by commas. Terms that do not parse are left out.
std::vector<ShopItem> parseShopStock(const std::string& stock);
std::string shopStockText(const std::vector<ShopItem>& items);
// "" when every term of the list parses, else what is wrong with the first that does not.
std::string checkShopStock(const std::string& stock);

// A shop of a location (LevelData::shops): opened by the story effect "shop:ID" (a conversation,
// an event, a door). It has no place of its own: the actor or door that opens it is the shop.
struct LevelShop {
    std::string id;  // what "shop:ID" names
    std::string name;  // its title ("Otto's Parts")
    std::string stock;  // see ShopItem
};

// JSON "lvShops" ("shId", "shName", "shStock"), written only when there are shops.
std::string shopsToJson(const std::vector<LevelShop>& shops);
void shopsFromJson(const std::string& levelJson, std::vector<LevelShop>& shops);

}  // namespace mech
