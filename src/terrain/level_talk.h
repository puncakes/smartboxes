#pragma once

#include <functional>
#include <string>
#include <vector>

namespace mech {

// Conversations: what a story actor says when the player talks to it, with replies to choose from.
//
// A conversation is a list of lines. A line is said by an actor, the player or nobody (a
// narrator's box), may wait for a condition, may change the story (effects) and either offers
// replies or goes on to another line. Conditions and effects are story script
// (terrain/story_script.h). A conversation is only shown: nothing in it can change a robot's run.
constexpr int kTalkNext = 0;  // `next`: the line after this one in the list
constexpr int kTalkEnd = -1;  // `next`: the conversation is over
constexpr int kTalkNarrator = 0;  // `speaker`: nobody (the box)
constexpr int kTalkPlayer = -1;  // `speaker`: the player's character

struct TalkChoice {
    std::string text;
    int next = kTalkNext;  // a line's id, kTalkNext or kTalkEnd
    std::string cond;  // offered only while this holds
};

struct TalkNode {
    int id = 0;
    int speaker = kTalkNarrator;  // a story actor's id, kTalkNarrator or kTalkPlayer
    std::string text;  // empty = nothing is shown: its effects apply and the conversation goes on
    int next = kTalkNext;  // where it goes without replies
    std::string cond;  // unless this holds the line is skipped: the line below it gets its turn
    std::string effects;  // applied when the line comes up
    std::vector<TalkChoice> choices;
};

struct LevelTalk {
    int id = 0;
    std::string name;
    std::vector<TalkNode> nodes;

    int nodeIndex(int nodeId) const;  // -1 = none
    int nextNodeId() const;
    // The index of the line that `next` (of line `from`, or of one of its replies) leads to; -1 =
    // the end (also for an id that is not there).
    int follow(int from, int next) const;
};

// Level JSON: ",\n  \"lvTalks\": [...]" ("" without conversations). Keys "tl*", lines "tn*", replies "tc*".
std::string talksToJson(const std::vector<LevelTalk>& talks);
void talksFromJson(const std::string& levelJson, std::vector<LevelTalk>& talks);

// How long a line stays up when nobody clicks it away (a robot level plays conversations by itself).
double talkLineSeconds(const std::string& text);

// The lines a robot level shows of a conversation: the path of every first choice, conditions and
// effects ignored (indices into `nodes`, lines without text left out).
std::vector<int> talkFirstPath(const LevelTalk& talk);

// Plays one conversation: the single place that knows how lines follow each other. Used by the
// game, the dialog editor's preview and headless scripts alike.
class TalkRunner {
public:
    using Holds = std::function<bool(const std::string& cond)>;  // null = everything holds
    using Apply = std::function<void(const std::string& effect)>;  // one term at a time; null = ignored

    void start(const LevelTalk& talk, Holds holds, Apply apply);
    void stop() { _at = -1; }
    bool active() const { return _at >= 0; }
    int talkId() const { return _talk.id; }
    const TalkNode* line() const { return active() ? &_talk.nodes[_at] : nullptr; }
    // The replies on offer (indices into line()->choices); empty = advance() goes on.
    const std::vector<int>& choices() const { return _offered; }
    void advance();
    void choose(int k);  // the k-th reply on offer

private:
    void enter(int index);
    LevelTalk _talk;  // a copy: the level may be edited while a preview runs
    Holds _holds;
    Apply _apply;
    int _at = -1;
    std::vector<int> _offered;
};

}  // namespace mech
