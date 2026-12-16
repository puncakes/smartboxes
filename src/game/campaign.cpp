#include "game/campaign.h"
#include "evolution/fitness_config.h"
#include "game/progress.h"
#include "robot/part_catalog.h"
#include "robot/robot_pack.h"
#include "terrain/level_check.h"
#include "terrain/terrain_generator.h"
#include "util/mini_json.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace mech {

namespace {
bool gUnlockAll = false;

// "a, b ,c" -> {"a", "b", "c"}
std::vector<std::string> splitList(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    for (std::string tok; std::getline(ss, tok, ',');) {
        const size_t a = tok.find_first_not_of(" \t"), b = tok.find_last_not_of(" \t");
        if (a != std::string::npos) out.push_back(tok.substr(a, b - a + 1));
    }
    return out;
}
}  // namespace

void setCampaignUnlockAll(bool on) {
    gUnlockAll = on;
}
bool campaignUnlockAll() {
    return gUnlockAll;
}

bool Campaign::loadFromFile(const std::string& path, std::string* err) {
    chapters.clear();
    levels.clear();
    quests.clear();
    start.clear();
    std::ifstream f(path);
    if (!f) return true;  // no campaign file: no structure
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    if (json::extractValue(text, "format") != "neuralmech-campaign") {
        if (err) *err = path + " is not a neuralmech-campaign file";
        return false;
    }
    json::forEachArrayObject(text, "chapters", [&](const std::string& ch) {
        const int chapter = (int)chapters.size();
        chapters.push_back(CampaignChapter{json::extractValue(ch, "chapter"), json::extractValue(ch, "chapterAbout")});
        json::forEachArrayObject(ch, "levels", [&](const std::string& obj) {
            CampaignLevel lv;
            lv.file = json::extractValue(obj, "file");
            if (lv.file.empty() || indexOf(lv.file) >= 0) return;  // unnamed, or listed twice
            lv.chapter = chapter;
            lv.lesson = json::extractValue(obj, "lesson");
            lv.starter = json::extractValue(obj, "starter");
            lv.needStars = std::max(0, json::toInt(json::extractValue(obj, "needStars"), 0));
            lv.rewards = splitList(json::extractValue(obj, "rewards"));
            lv.credits = std::max(0, json::toInt(json::extractValue(obj, "credits"), 0));
            lv.starCredits = std::max(0, json::toInt(json::extractValue(obj, "starCredits"), 0));
            json::forEachArrayObject(obj, "courses", [&](const std::string& c) {
                CampaignCourse course;
                course.name = json::extractValue(c, "course");
                course.gen = json::extractValue(c, "gen");
                course.fitness = json::extractValue(c, "fitness");
                course.random = json::toInt(json::extractValue(c, "random"), 0) != 0;
                course.tip = json::extractValue(c, "tip");
                if (!course.gen.empty()) lv.courses.push_back(std::move(course));
            });
            levels.push_back(std::move(lv));
        });
    });
    start = json::extractValue(text, "start");
    json::forEachArrayObject(text, "quests", [&](const std::string& obj) {
        StoryQuest q;
        q.id = json::extractValue(obj, "quest");
        q.title = json::extractValue(obj, "questTitle");
        q.text = json::extractValue(obj, "questText");
        q.goal = json::extractValue(obj, "questGoal");
        q.reward = json::extractValue(obj, "questReward");
        if (!q.id.empty() && !findQuest(q.id)) quests.push_back(std::move(q));
    });
    return true;
}

int Campaign::indexOf(const std::string& file) const {
    for (size_t i = 0; i < levels.size(); ++i)
        if (levels[i].file == file) return (int)i;
    return -1;
}

const CampaignLevel* Campaign::find(const std::string& file) const {
    const int i = indexOf(file);
    return i < 0 ? nullptr : &levels[i];
}

int Campaign::stars(const Progress& progress) const {
    int n = 0;
    for (const CampaignLevel& lv : levels)
        if (const LevelRecord* r = progress.find(lv.id())) n += r->stars;
    return n;
}

bool Campaign::unlocked(int index, const Progress& progress, std::string* why) const {
    if (index < 0 || index >= (int)levels.size() || gUnlockAll) return true;
    if (index > 0) {
        const LevelRecord* prev = progress.find(levels[index - 1].id());
        if (!prev || prev->wins == 0) {
            if (why) *why = "win the level before it";
            return false;
        }
    }
    const int have = stars(progress), need = levels[index].needStars;
    if (have < need) {
        if (why) *why = "needs " + std::to_string(need) + " stars (you have " + std::to_string(have) + ")";
        return false;
    }
    return true;
}

int Campaign::nextLevel(const Progress& progress) const {
    for (size_t i = 0; i < levels.size(); ++i) {
        const LevelRecord* r = progress.find(levels[i].id());
        if (r && r->wins > 0) continue;
        return unlocked((int)i, progress) ? (int)i : -1;
    }
    return -1;
}

int Campaign::rewardLevel(const std::string& partId) const {
    for (size_t i = 0; i < levels.size(); ++i)
        if (std::find(levels[i].rewards.begin(), levels[i].rewards.end(), partId) != levels[i].rewards.end())
            return (int)i;
    return -1;
}

bool Campaign::partLocked(const std::string& partId, const Progress& progress) const {
    if (gUnlockAll) return false;
    const int i = rewardLevel(partId);
    if (i < 0) return false;
    const LevelRecord* r = progress.find(levels[i].id());
    return !r || r->wins == 0;
}

bool checkCampaign(const std::string& campaignDir, const std::string& starterDir, std::vector<std::string>& lines) {
    namespace fs = std::filesystem;
    bool ok = true;
    auto problem = [&](const std::string& t) {
        lines.push_back("problem: " + t);
        ok = false;
    };
    Campaign c;
    std::string err;
    const std::string file = (fs::path(campaignDir) / kCampaignFile).generic_string();
    if (!c.loadFromFile(file, &err)) {
        problem(err);
        return false;
    }
    if (c.empty()) {
        lines.push_back("remark: no " + file + " (or no levels in it): every level is open, in file-name order");
        return true;
    }
    const auto& presets = FitnessConfig::presetNames();
    std::vector<std::string> rewarded;
    for (size_t i = 0; i < c.levels.size(); ++i) {
        const CampaignLevel& lv = c.levels[i];
        const std::string path = (fs::path(campaignDir) / (lv.file + ".json")).generic_string();
        TerrainDesign t;
        std::string title = "?", control = "?";
        std::string terr;
        const bool loaded = t.loadFromFile(path, &terr);
        if (loaded) {
            title = t.name;
            control = levelControlName(t.level.control);
        }
        std::string rewards, courses;
        for (const std::string& r : lv.rewards) rewards += (rewards.empty() ? "" : ",") + r;
        for (const CampaignCourse& co : lv.courses) courses += (courses.empty() ? "" : "; ") + co.name;
        lines.push_back(std::to_string(i + 1) + " | " + c.chapters[lv.chapter].name + " | " + lv.file + " | " + title +
                        " | " + control + " | stars " + std::to_string(lv.needStars) + " | rewards " +
                        (rewards.empty() ? "-" : rewards) + " | starter " + (lv.starter.empty() ? "-" : lv.starter) +
                        " | courses " + (courses.empty() ? "-" : courses));
        const std::string at = lv.file + ": ";
        if (!loaded)
            problem(at + "cannot read " + path + (terr.empty() ? "" : " (" + terr + ")"));
        else {
            if (t.level.requiredCount() == 0) problem(at + "nothing to win (no required objective)");
            for (const LevelProblem& p : checkLevel(t))
                if (p.blocks)
                    problem(at + p.text);
                else
                    lines.push_back("remark: " + at + p.text);
            if (t.level.brief.empty()) lines.push_back("remark: " + at + "no briefing text");
        }
        if (lv.needStars > 3 * (int)i)
            problem(at + "needs " + std::to_string(lv.needStars) + " stars, the levels before it give at most " +
                    std::to_string(3 * i));
        for (const std::string& r : lv.rewards) {
            const CatalogEntry* e = findCatalogEntry(r);
            if (!e)
                problem(at + "reward '" + r + "' is not in the part catalog");
            else if (std::find(rewarded.begin(), rewarded.end(), r) != rewarded.end())
                lines.push_back("remark: " + at + "reward '" + r + "' is already given by an earlier level");
            rewarded.push_back(r);
        }
        for (const CampaignCourse& co : lv.courses) {
            GeneratorParams gp;
            std::string gerr;
            if (!parseGeneratorSpec(co.gen, gp, &gerr)) problem(at + "course '" + co.name + "': " + gerr);
            if (!co.fitness.empty() && std::find(presets.begin(), presets.end(), co.fitness) == presets.end())
                problem(at + "course '" + co.name + "': no fitness preset '" + co.fitness + "'");
            if (co.name.empty()) problem(at + "a course without a name");
        }
        if (lv.courses.empty()) lines.push_back("remark: " + at + "suggests no training course");
        if (lv.lesson.empty()) lines.push_back("remark: " + at + "no lesson text");
        if (!lv.starter.empty()) {
            const std::string pack = (fs::path(starterDir) / (lv.starter + kRobotPackExt)).generic_string();
            RobotPack rp;
            std::string perr;
            if (!rp.loadFromFile(pack, &perr)) problem(at + "starter robot: " + perr);
        }
    }
    // Level files of the folder the campaign does not list are still playable (after the campaign, open).
    std::error_code ec;
    for (fs::directory_iterator it(campaignDir, ec), end; !ec && it != end; it.increment(ec)) {
        const fs::path p = it->path();
        if (p.extension() != ".json" || p.filename() == kCampaignFile) continue;
        if (TerrainDesign place; place.loadFromFile(p.generic_string()) && place.level.location) continue;  // (checkWorld)
        if (c.indexOf(p.stem().generic_string()) < 0)
            lines.push_back("remark: " + p.filename().generic_string() + " is not listed in the campaign (shown after it, always open)");
    }
    if (!checkWorld(c, campaignDir, lines)) ok = false;
    return ok;
}

}  // namespace mech
