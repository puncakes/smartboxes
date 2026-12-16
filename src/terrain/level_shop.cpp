#include "terrain/level_shop.h"
#include "terrain/story_script.h"
#include "util/mini_json.h"
#include <cstdlib>
#include <sstream>

namespace mech {

namespace {
bool nameOk(const std::string& s) {
    if (s.empty()) return false;
    for (char c : s)
        if (c == ',' || c == ':' || c == '=' || c == '"' || c == ' ') return false;
    return true;
}
}  // namespace

std::string ShopItem::text() const {
    std::string s = kind == Kind::Part ? "part:" + id : kind == Kind::Robot ? "robot:" + id : "skill:" + id + ":" + skill;
    if (price >= 0) s += "=" + std::to_string(price);
    return s;
}

bool parseShopItem(const std::string& term, ShopItem& out, std::string* why) {
    const auto fail = [&](const std::string& what) {
        if (why) *why = what;
        return false;
    };
    out = ShopItem();
    std::string t = term;
    while (!t.empty() && t.front() == ' ') t.erase(t.begin());
    while (!t.empty() && t.back() == ' ') t.pop_back();
    const size_t eq = t.rfind('=');
    if (eq != std::string::npos) {
        const std::string n = t.substr(eq + 1);
        if (n.empty() || n.find_first_not_of("0123456789") != std::string::npos)
            return fail("'" + t + "': the price after '=' must be a number");
        out.price = std::atoi(n.c_str());
        t.erase(eq);
    }
    const size_t colon = t.find(':');
    const std::string kind = t.substr(0, colon), rest = colon == std::string::npos ? "" : t.substr(colon + 1);
    if (kind == "part" || kind == "robot") {
        out.kind = kind == "part" ? ShopItem::Kind::Part : ShopItem::Kind::Robot;
        out.id = rest;
        if (!nameOk(out.id)) return fail("'" + t + "': " + kind + ":NAME");
        return true;
    }
    if (kind == "skill") {
        const size_t c2 = rest.find(':');
        out.kind = ShopItem::Kind::Skill;
        out.id = rest.substr(0, c2);
        out.skill = c2 == std::string::npos ? "" : rest.substr(c2 + 1);
        if (!nameOk(out.id) || !nameOk(out.skill)) return fail("'" + t + "': skill:PACK:SKILL");
        return true;
    }
    return fail("'" + t + "' is not an item (part:ID, robot:PACK or skill:PACK:SKILL, each with an optional =PRICE)");
}

std::vector<ShopItem> parseShopStock(const std::string& stock) {
    std::vector<ShopItem> out;
    for (const std::string& term : splitStoryList(stock)) {
        ShopItem it;
        if (parseShopItem(term, it)) out.push_back(it);
    }
    return out;
}

std::string shopStockText(const std::vector<ShopItem>& items) {
    std::string s;
    for (const ShopItem& it : items) s += (s.empty() ? "" : ", ") + it.text();
    return s;
}

std::string checkShopStock(const std::string& stock) {
    for (const std::string& term : splitStoryList(stock)) {
        ShopItem it;
        std::string why;
        if (!parseShopItem(term, it, &why)) return why;
    }
    return "";
}

std::string shopsToJson(const std::vector<LevelShop>& shops) {
    if (shops.empty()) return "";
    std::ostringstream o;
    o << ",\n  \"lvShops\": [\n";
    for (size_t i = 0; i < shops.size(); ++i) {
        const LevelShop& s = shops[i];
        o << "    {\"shId\": \"" << json::escape(s.id) << "\", \"shName\": \"" << json::escape(s.name)
          << "\", \"shStock\": \"" << json::escape(s.stock) << "\"}" << (i + 1 < shops.size() ? "," : "") << "\n";
    }
    o << "  ]";
    return o.str();
}

void shopsFromJson(const std::string& levelJson, std::vector<LevelShop>& shops) {
    shops.clear();
    json::forEachArrayObject(levelJson, "lvShops", [&](const std::string& obj) {
        LevelShop s;
        s.id = json::extractValue(obj, "shId");
        s.name = json::extractValue(obj, "shName");
        s.stock = json::extractValue(obj, "shStock");
        if (!s.id.empty()) shops.push_back(s);
    });
}

}  // namespace mech
