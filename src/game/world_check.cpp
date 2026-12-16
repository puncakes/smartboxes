// --check-campaign, the world's half: the locations of the campaign folder and what leads where.
#include "game/campaign.h"
#include "game/shop.h"
#include "robot/part_catalog.h"
#include "robot/robot_pack.h"
#include "terrain/level_check.h"
#include "terrain/story_script.h"
#include "terrain/terrain.h"
#include <algorithm>
#include <filesystem>
#include <map>

namespace mech {

bool checkWorld(const Campaign& c, const std::string& campaignDir, std::vector<std::string>& lines) {
    namespace fs = std::filesystem;
    bool ok = true;
    const auto problem = [&](const std::string& t) {
        lines.push_back("problem: " + t);
        ok = false;
    };
    const auto remark = [&](const std::string& t) { lines.push_back("remark: " + t); };

    // Every location file of the folder, by file stem.
    std::map<std::string, TerrainDesign> places;
    std::error_code ec;
    for (fs::directory_iterator it(campaignDir, ec), end; !ec && it != end; it.increment(ec)) {
        if (it->path().extension() != ".json" || it->path().filename() == kCampaignFile) continue;
        TerrainDesign t;
        if (t.loadFromFile(it->path().generic_string()) && t.level.location) places[it->path().stem().generic_string()] = t;
    }
    if (places.empty() && c.start.empty() && c.quests.empty()) return true;  // a campaign without a world

    std::map<std::string, std::vector<std::string>> leadsTo;  // place -> the places its doors and effects lead to
    std::vector<std::string> levelsLed, questsStarted, questsNamed;
    for (const auto& [name, t] : places) {
        const LevelData& lv = t.level;
        int doors = 0;
        for (const LevelZone& z : lv.zones) doors += z.kind == LevelZone::Kind::Exit;
        lines.push_back("place | " + name + " | " + t.name + " | doors " + std::to_string(doors) + " | actors " +
                        std::to_string(lv.npcs.size()) + " | talks " + std::to_string(lv.talks.size()) + " | shops " +
                        std::to_string(lv.shops.size()));
        const std::string at = name + ": ";
        // Where an effect or a door sends the player, and what an effect hands out.
        const auto effect = [&](const StoryTerm& st, const std::string& from) {
            switch (st.verb) {
                case StoryTerm::Verb::Goto: {
                    leadsTo[name].push_back(st.arg);
                    const auto to = places.find(st.arg);
                    if (to == places.end()) {
                        problem(at + from + " leads to '" + st.arg + "', which is not a location of " + campaignDir + "/");
                        break;
                    }
                    bool door = st.value.empty();
                    for (const LevelZone& z : to->second.level.zones) door = door || (z.kind == LevelZone::Kind::Exit && z.name == st.value);
                    if (!door) problem(at + from + " leads to the door '" + st.value + "' of '" + st.arg + "', which has no such door");
                    break;
                }
                case StoryTerm::Verb::Level:
                    levelsLed.push_back(st.arg);
                    if (st.arg.rfind("campaign/", 0) != 0 || !c.find(st.arg.substr(9)))
                        problem(at + from + " opens the level '" + st.arg + "', which the campaign does not list (campaign/<file>)");
                    break;
                case StoryTerm::Verb::Shop:
                    if (!lv.findShop(st.arg)) problem(at + from + " opens the shop '" + st.arg + "', which this location does not have");
                    break;
                case StoryTerm::Verb::QuestStart: questsStarted.push_back(st.arg);  // fall through
                case StoryTerm::Verb::QuestDone:
                    if (!c.findQuest(st.arg)) problem(at + from + " names the quest '" + st.arg + "', which campaign.json does not have");
                    break;
                case StoryTerm::Verb::Part:
                    if (!findCatalogEntry(st.arg)) problem(at + from + " gives the part '" + st.arg + "', which is not in the catalog");
                    break;
                case StoryTerm::Verb::Robot:
                    if (shopPackFile(st.arg).empty()) problem(at + from + " gives the robot '" + st.arg + "', but there is no robots/" + st.arg + kRobotPackExt);
                    break;
                default: break;
            }
        };
        const auto effects = [&](const std::string& list, const std::string& from) {
            for (const std::string& term : splitStoryList(list)) {
                StoryTerm st;
                if (parseStoryEffect(term, st)) effect(st, from);
            }
        };
        const auto conds = [&](const std::string& list, const std::string& from) {
            for (const std::string& term : splitStoryList(list)) {
                StoryTerm st;
                if (!parseStoryCond(term, st)) continue;
                if (st.verb == StoryTerm::Verb::Won && (st.arg.rfind("campaign/", 0) != 0 || !c.find(st.arg.substr(9))))
                    remark(at + from + " asks about the level '" + st.arg + "', which the campaign does not list");
                if (st.verb == StoryTerm::Verb::Quest) {
                    questsNamed.push_back(st.arg);
                    if (!c.findQuest(st.arg)) problem(at + from + " asks about the quest '" + st.arg + "', which campaign.json does not have");
                }
            }
        };
        for (const LevelZone& z : lv.zones) {
            StoryTerm st;
            if (z.kind == LevelZone::Kind::Exit && parseExitTarget(z.target, st)) effect(st, "the door '" + z.name + "'");
        }
        for (const LevelTalk& tk : lv.talks) {
            const std::string from = "conversation " + std::to_string(tk.id);
            for (const TalkNode& n : tk.nodes) {
                effects(n.effects, from);
                conds(n.cond, from);
                for (const TalkChoice& ch : n.choices) conds(ch.cond, from);
            }
        }
        for (const LevelEvent& e : lv.events) {
            const std::string from = "event " + std::to_string(e.id);
            conds(e.cond, from);
            for (const LevelAction& a : e.actions)
                if (a.type == LevelAction::Type::Effect) effects(a.text, from);
        }
        for (const LevelShop& s : lv.shops)
            for (const ShopOffer& o : shopOffers(s, StorySave())) {
                lines.push_back("shop | " + name + " | " + s.id + " | " + o.item.text() + " | " + o.label + " | " + std::to_string(o.price));
                if (!o.problem.empty()) problem(at + "shop '" + s.id + "': " + o.problem);
            }
        for (const LevelProblem& p : checkLevel(t))
            if (p.blocks) problem(at + p.text);
    }

    // Quests: script that parses, something that starts them.
    for (const StoryQuest& q : c.quests) {
        lines.push_back("quest | " + q.id + " | " + q.title + " | goal " + (q.goal.empty() ? "-" : q.goal) + " | reward " +
                        (q.reward.empty() ? "-" : q.reward));
        const std::string at = "quest '" + q.id + "': ";
        if (const std::string bad = checkStoryConds(q.goal); !bad.empty()) problem(at + "goal: " + bad);
        if (const std::string bad = checkStoryEffects(q.reward); !bad.empty()) problem(at + "reward: " + bad);
        for (const std::string& term : splitStoryList(q.goal)) {
            StoryTerm st;
            if (parseStoryCond(term, st) && st.verb == StoryTerm::Verb::Won) {
                levelsLed.push_back(st.arg);
                if (st.arg.rfind("campaign/", 0) != 0 || !c.find(st.arg.substr(9)))
                    problem(at + "its goal asks for the level '" + st.arg + "', which the campaign does not list");
            }
        }
        if (q.title.empty()) remark(at + "no title");
        if (std::find(questsStarted.begin(), questsStarted.end(), q.id) == questsStarted.end())
            remark(at + "nothing starts it (the effect quest:start:" + q.id + ")");
    }

    // The start, and what can be reached from it.
    if (c.start.empty()) {
        if (!places.empty()) remark("campaign.json names no \"start\" location: there is no story mode, the locations are never entered");
        return ok;
    }
    if (!places.count(c.start)) {
        problem("the start location '" + c.start + "' is not a location file of " + campaignDir + "/");
        return ok;
    }
    std::vector<std::string> reached{c.start};
    for (size_t i = 0; i < reached.size(); ++i)
        for (const std::string& to : leadsTo[reached[i]])
            if (places.count(to) && std::find(reached.begin(), reached.end(), to) == reached.end()) reached.push_back(to);
    for (const auto& [name, t] : places)
        if (std::find(reached.begin(), reached.end(), name) == reached.end())
            problem("the location '" + name + "' cannot be reached from the start ('" + c.start + "')");
    for (const CampaignLevel& lv : c.levels)
        if (std::find(levelsLed.begin(), levelsLed.end(), lv.id()) == levelsLed.end())
            remark("level " + lv.file + ": no door, conversation or quest of the world leads to it (Free Play only)");
    return ok;
}

}  // namespace mech
