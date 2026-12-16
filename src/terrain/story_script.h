#pragma once

#include <string>
#include <vector>

namespace mech {

// The small language of story scripting: conditions ("may this happen?") and effects ("what does
// it change?"), each a list of terms separated by commas. One place parses, checks and describes
// them; the game's story save (game/story_save.h) answers conditions and applies effects.
//
// Conditions (all must hold; "!" in front negates a term):
//   flag:NAME             the flag is set
//   won:LEVEL             the level is won ("campaign/01_first_steps")
//   quest:ID=new|active|done
//   credits>=N
//   owns:PART             a catalog part that was bought or rewarded
// Effects (in order):
//   set:NAME  clear:NAME  a flag
//   credits:+N  credits:-N
//   quest:start:ID  quest:done:ID
//   part:ID               the player now owns the catalog part
//   robot:PACK            a robot of robots/ is unpacked into the player's robots
//   shop:ID  level:ID  goto:LOCATION#DOOR  workshop     requests: where the player goes next
//
// A robot level never asks or applies any of this: its runs must not depend on a player's story.

enum class QuestState { New, Active, Done };
const char* questStateName(QuestState s);  // "new", "active", "done"

struct StoryTerm {
    enum class Verb {
        // conditions
        Flag, Won, Quest, Credits, Owns,
        // effects
        Set, Clear, AddCredits, QuestStart, QuestDone, Part, Robot, Shop, Level, Goto, Workshop
    };
    Verb verb = Verb::Flag;
    bool negate = false;  // conditions
    std::string arg;  // the name / id (Goto: the location)
    std::string value;  // Goto: the door
    int number = 0;  // Credits, AddCredits; Quest: a QuestState
    // An effect that sends the player somewhere instead of changing the story.
    bool request() const { return verb == Verb::Shop || verb == Verb::Level || verb == Verb::Goto || verb == Verb::Workshop; }
};

// What conditions ask about.
struct StoryFacts {
    virtual ~StoryFacts() = default;
    virtual bool flag(const std::string& name) const = 0;
    virtual bool won(const std::string& levelId) const = 0;
    virtual QuestState quest(const std::string& id) const = 0;
    virtual int credits() const = 0;
    virtual bool owns(const std::string& part) const = 0;
};

// The terms of a list: split at commas, trimmed, empty ones dropped.
std::vector<std::string> splitStoryList(const std::string& list);

// One term. False (and `why`, when given) for something that is not in the language.
bool parseStoryCond(const std::string& term, StoryTerm& out, std::string* why = nullptr);
bool parseStoryEffect(const std::string& term, StoryTerm& out, std::string* why = nullptr);
// Where a door (an Exit zone's target) leads: an effect that sends the player somewhere
// ("goto:town#gate", "level:ID", "workshop", "shop:ID") or just "LOCATION#DOOR". False for
// anything else.
bool parseExitTarget(const std::string& target, StoryTerm& out);

// "" when every term of the list parses, else what is wrong with the first that does not.
std::string checkStoryConds(const std::string& list);
std::string checkStoryEffects(const std::string& list);

// Every term holds ("" = always). A term that does not parse never holds.
bool storyHolds(const std::string& list, const StoryFacts& facts);

// What the script editor's help shows.
const char* storyCondHelp();
const char* storyEffectHelp();

}  // namespace mech
