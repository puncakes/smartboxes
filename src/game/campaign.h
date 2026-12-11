#pragma once

#include <string>
#include <vector>

namespace mech {

class Progress;

// A training course a campaign level suggests: what the workshop is set up with so the player can
// train for the skill the level tests. Never the level itself: levels are attempted, not trained on.
struct CampaignCourse {
    std::string name;  // "Scattered scrap"
    std::string gen;  // generator spec (parseGeneratorSpec): "flat,length=30,items=4,goal=1"
    std::string fitness;  // a FitnessConfig preset name ("" = keep the workshop's)
    bool random = false;  // a new seed every generation
    std::string tip;  // one or two lines on what the robot needs for it
};

// One campaign level: a terrain file of the campaign folder plus what the campaign adds to it.
struct CampaignLevel {
    std::string file;  // file stem ("01_first_steps"); its level id is "campaign/<file>"
    int chapter = 0;  // index in Campaign::chapters
    std::string lesson;  // what this level teaches, shown in the briefing
    std::string starter;  // starter robot offered in the briefing: robots/<starter>.robot.json ("" = none)
    int needStars = 0;  // campaign stars needed to open it, besides winning the level before it
    std::vector<std::string> rewards;  // part catalog ids unlocked by winning it
    std::vector<CampaignCourse> courses;
    std::string id() const { return "campaign/" + file; }
};

struct CampaignChapter {
    std::string name, about;
};

// The campaign: chapters of levels in play order, what opens them and what winning them unlocks.
// Read from <campaign folder>/campaign.json. Without that file there is no campaign structure:
// every level of the folder is open, in file-name order, and no part is locked.
//
// campaign.json (keys differ per nesting level because mini_json lookups are first-match):
//   {"format": "neuralmech-campaign", "version": 1, "chapters": [
//     {"chapter": "Boot Camp", "chapterAbout": "...", "levels": [
//       {"file": "01_first_steps", "lesson": "...", "starter": "starter_walker", "needStars": 0,
//        "rewards": "jump_jet, foot_spring", "courses": [
//          {"course": "Flat ground", "gen": "flat,length=30", "fitness": "Walk 1m/s", "random": 0, "tip": "..."}
//        ]}]}]}
struct Campaign {
    std::vector<CampaignChapter> chapters;
    std::vector<CampaignLevel> levels;  // in play order

    bool empty() const { return levels.empty(); }
    // False + err: the file is there but is not a campaign. A missing file is an empty campaign (true).
    bool loadFromFile(const std::string& path, std::string* err = nullptr);
    int indexOf(const std::string& file) const;  // by file stem; -1 = not a campaign level
    const CampaignLevel* find(const std::string& file) const;

    // Open to attempt: the first level always, a later one once the level before it is won and the
    // player has `needStars` stars on campaign levels. `why` (optional) says what is missing.
    bool unlocked(int index, const Progress& progress, std::string* why = nullptr) const;
    int stars(const Progress& progress) const;  // on campaign levels only
    // The first open level that is not won yet (-1 = all won, or no campaign).
    int nextLevel(const Progress& progress) const;
    // The level whose win unlocks catalog part `id` (-1 = the part is free from the start).
    int rewardLevel(const std::string& partId) const;
    bool partLocked(const std::string& partId, const Progress& progress) const;
};

constexpr const char* kCampaignFile = "campaign.json";  // inside the campaign level folder
constexpr const char* kStarterRobotDir = "robots";  // next to the binary, like levels/ and parts/

// --unlock-all: every level open and every part free, whatever the progress file says.
void setCampaignUnlockAll(bool on);
bool campaignUnlockAll();

// --check-campaign: one line per level plus `problem: …` / `remark: …` lines (a listed level file
// that is missing or has nothing to win, an unknown reward part, a bad course, a starter robot that
// is not there, a level that needs more stars than the levels before it can give). False = a problem.
bool checkCampaign(const std::string& campaignDir, const std::string& starterDir, std::vector<std::string>& lines);

}  // namespace mech
