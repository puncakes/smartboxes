#pragma once

#include "game/avatar.h"
#include "game/shop.h"
#include "game/story_save.h"
#include "terrain/level_progress.h"
#include "terrain/level_story.h"
#include "terrain/level_talk.h"
#include "terrain/terrain.h"
#include <iosfwd>
#include <string>
#include <vector>

namespace mech {

// What the player asks for in one step of a location.
struct ExploreInput {
    AvatarInput walk;
    bool use = false;  // [E]: talk to / use / enter what is in reach
    bool next = false;  // a conversation: on to the next line
    int choose = 0;  // a conversation: the reply taken (1-based; 0 = none)
};

// The player's character walking around a location: the explore runtime, without any drawing or
// input code (the game shell, the level designer's playtest and --explore all drive this).
//
// A location is a terrain whose level data is its content: story actors, conversations, doors
// (Exit zones), spots to use, pickups, trigger zones, events. The level's own machinery runs it:
// a LevelProgress is stepped with the character where a robot's chest would be, so trigger zones,
// timers, pickups, Show / Hide and cues work exactly as in a robot level. What a location adds is
// judged here: story conditions (events are allowed or not), using things (Interact events, an
// actor's conversation, doors), conversations with replies and their effects on the story.
class ExploreSession {
public:
    // What [E] would use now.
    struct Usable {
        LevelAction::Target kind = LevelAction::Target::None;  // Npc, Zone or Decor; None = nothing in reach
        int id = 0;
        std::string prompt;  // "Talk to Mara", "Enter the workshop", "Read the notice"
        Vec2 pos;  // where the prompt belongs (above it)
    };

    // Starts in `location` (copied) with the character at the exit named `door` ("" or unknown: the
    // spawn marker). `story`: the player's (or a scratch one); it outlives the session.
    // `quests`: what the story's quests are (they complete themselves); may be null.
    void open(const TerrainDesign& location, const std::string& name, StorySave* story, const std::string& door,
              const std::vector<StoryQuest>* quests = nullptr);
    bool isOpen() const { return _story != nullptr; }
    void step(const ExploreInput& input);  // Avatar::kStep seconds

    const std::string& name() const { return _name; }  // the location's file stem
    const TerrainDesign& terrain() const { return _terrain; }
    const Avatar& avatar() const { return _avatar; }
    const LevelProgress& progress() const { return _progress; }
    StorySave& story() { return *_story; }
    // Actors, scenery, camera and the dialog line of a Dialog action, as the story has them now.
    StoryState storyNow() const;
    const Usable& usable() const { return _usable; }
    // A conversation is on: the character stands still and the world waits.
    bool talking() const { return _talk.active(); }
    const TalkRunner& talk() const { return _talk; }
    std::string speakerName(int speaker) const;  // of a conversation line ("You", "" for the narrator)
    // A shop of this location is open (an effect or a door asked for it, the conversation is over):
    // the world waits. Buying changes the story only; the files a robot or a skill brings are the
    // owner's to install (installOwned, game/shop.h).
    bool shopOpen() const { return _shop >= 0; }
    const LevelShop* shop() const { return _shop >= 0 ? &_terrain.level.shops[_shop] : nullptr; }
    const std::vector<ShopOffer>& offers() const { return _offers; }
    bool buy(size_t offer, std::string* why = nullptr);
    void closeShop() { _shop = -1; }
    // Where an effect or a door sends the player; the owner goes there and calls clearRequest().
    // (A shop of this location never shows up here: it opens.)
    const StoryRequest& request() const { return _request; }
    void clearRequest() { _request = StoryRequest(); }
    // The story changed outside (a level was won meanwhile): quests and event conditions catch up.
    void refresh() { afterStoryChange(); }
    // Something of the story changed since the last call (the owner saves it).
    bool takeStoryChanged();
    // Quests completed since the last call, in order (for a toast).
    std::vector<std::string> takeCompletedQuests();
    double time() const { return _time; }  // s walked here (conversations included)
    // One line for scripts: "Explore: location=town pos=3.20,-0.10 ground=1 talk=0 use=Talk to Mara ...".
    std::string status() const;

private:
    void findUsable(const StoryState& now);
    void use();
    void startTalk(int talkId);
    void applyEffects(const std::string& effects);
    void consumeCues();
    void afterStoryChange();

    std::string _name;
    TerrainDesign _terrain;
    StorySave* _story = nullptr;
    const std::vector<StoryQuest>* _quests = nullptr;
    Avatar _avatar;
    LevelProgress _progress;
    TalkRunner _talk;
    Usable _usable;
    StoryRequest _request;
    size_t _cuesSeen = 0;
    bool _changed = false;
    bool _useHeld = false, _nextHeld = false;
    int _chooseHeld = 0;
    std::vector<std::string> _completed;
    int _shop = -1;  // index into the location's shops
    std::vector<ShopOffer> _offers;
    double _time = 0.0;
};

// An Exit zone's target as a request: a story effect ("goto:town#gate", "level:ID", "workshop",
// "shop:ID") or just "LOCATION#DOOR". Kind::None when it is neither.
StoryRequest exitRequest(const std::string& target);

// Drives a session by script: ops separated by ';' (right:S / left:S = walk for S seconds,
// run:right:S, jump, jump:right:S, wait:S, use, next, choose:K, print = the status line now,
// shop = list the open shop's offers, buy:K, leave = close the shop).
// Each conversation line goes to `out` once, as it comes up ("Name: text", then its replies).
// False + `err`: an op it does not know.
bool runExploreScript(ExploreSession& s, const std::string& script, std::ostream* out, std::string* err = nullptr);

}  // namespace mech
