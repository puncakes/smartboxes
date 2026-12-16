#pragma once

#include "terrain/story_script.h"
#include <string>
#include <vector>

namespace mech {
class Progress;

// A quest: something the player is asked to do. It is declared once (the campaign lists them),
// started by an effect ("quest:start:ID") and completes itself when its goal holds.
struct StoryQuest {
    std::string id, title, text;
    std::string goal;  // story conditions; empty = only an effect completes it ("quest:done:ID")
    std::string reward;  // story effects applied when it completes
};

// An effect that sends the player somewhere instead of changing the story.
struct StoryRequest {
    enum class Kind { None, Shop, Level, Goto, Workshop };
    Kind kind = Kind::None;
    std::string arg;  // shop id / level id / location
    std::string door;  // Goto: the door to arrive at ("" = the location's start)
};

// The player's story: what conditions ask about and effects change (terrain/story_script.h).
// Flags, quest states, credits, the parts and robots the player owns and where the character is.
// Kept in the profile's story.json, rewritten atomically by save(). A StorySave without a file is
// a scratch story (the level designer's playtests and previews): it works the same and is never written.
class StorySave : public StoryFacts {
public:
    // Reads `file` if it is there; save() writes it. "" = a scratch story.
    void open(const std::string& file);
    void clear();  // a new story (the file is kept until the next save)
    // Whose wins `won:` asks about (the profile's Progress); null = nothing is won.
    void setProgress(const Progress* progress) { _progress = progress; }

    bool flag(const std::string& name) const override { return has(_flags, name); }
    bool won(const std::string& levelId) const override;
    QuestState quest(const std::string& id) const override;
    int credits() const override { return _credits; }
    bool owns(const std::string& what) const override {
        return has(_parts, what) || has(_robots, what) || has(_skills, what);
    }

    // Applies one effect term. A request (shop, level, goto, workshop) changes nothing and is
    // handed back in `request` (when given). False: the term is not an effect.
    bool apply(const std::string& effect, StoryRequest* request = nullptr);
    // A whole list, in order. Of several requests the last one counts.
    void applyAll(const std::string& effects, StoryRequest* request = nullptr);
    // Completes every active quest whose goal holds and applies its reward (which may complete
    // more: repeated until nothing changes). Returns the ids completed, in order.
    std::vector<std::string> updateQuests(const std::vector<StoryQuest>& quests);

    void addCredits(int n) { _credits = _credits + n < 0 ? 0 : _credits + n; }
    void setFlag(const std::string& name, bool on = true);
    void own(const std::string& part) { add(_parts, part); }
    void ownRobot(const std::string& pack) { add(_robots, pack); }
    void ownSkill(const std::string& packAndSkill) { add(_skills, packAndSkill); }  // "PACK:SKILL" (a shop's)
    const std::vector<std::string>& skills() const { return _skills; }
    const std::vector<std::string>& flags() const { return _flags; }
    const std::vector<std::string>& parts() const { return _parts; }
    const std::vector<std::string>& robots() const { return _robots; }
    const std::vector<std::string>& activeQuests() const { return _active; }
    const std::vector<std::string>& doneQuests() const { return _done; }

    // Where the player's character is: a location's file stem and the door it came in by.
    std::string location, door;

    bool scratch() const { return _file.empty(); }
    bool save() const;  // false: could not write (a scratch story: true, nothing is written)
    // One line for scripts and logs: "flags=a,b credits=30 quests=x:active,y:done parts=p robots=r".
    std::string summary() const;

private:
    static bool has(const std::vector<std::string>& list, const std::string& name);
    static void add(std::vector<std::string>& list, const std::string& name);
    static void drop(std::vector<std::string>& list, const std::string& name);
    std::string _file;
    const Progress* _progress = nullptr;
    int _credits = 0;
    std::vector<std::string> _flags, _active, _done, _parts, _robots, _skills;  // in the order they came
};

}  // namespace mech
