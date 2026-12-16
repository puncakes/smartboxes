#include "terrain/level_talk.h"
#include "terrain/story_script.h"
#include "util/mini_json.h"
#include <algorithm>
#include <sstream>

namespace mech {

int LevelTalk::nodeIndex(int nodeId) const {
    for (size_t i = 0; i < nodes.size(); ++i)
        if (nodes[i].id == nodeId) return (int)i;
    return -1;
}

int LevelTalk::nextNodeId() const {
    int id = 1;
    for (const TalkNode& n : nodes) id = std::max(id, n.id + 1);
    return id;
}

int LevelTalk::follow(int from, int next) const {
    if (next == kTalkEnd) return -1;
    if (next == kTalkNext) return from + 1 < (int)nodes.size() ? from + 1 : -1;
    return nodeIndex(next);
}

std::string talksToJson(const std::vector<LevelTalk>& talks) {
    if (talks.empty()) return "";
    std::ostringstream o;
    o << ",\n  \"lvTalks\": [\n";
    for (size_t i = 0; i < talks.size(); ++i) {
        const LevelTalk& t = talks[i];
        o << "    {\"tlId\": " << t.id;
        if (!t.name.empty()) o << ", \"tlName\": \"" << json::escape(t.name) << "\"";
        o << ", \"tlNodes\": [";
        for (size_t k = 0; k < t.nodes.size(); ++k) {
            const TalkNode& n = t.nodes[k];
            o << (k ? ",\n      " : "\n      ") << "{\"tnId\": " << n.id;
            if (n.speaker != kTalkNarrator) o << ", \"tnSpeaker\": " << n.speaker;
            if (!n.text.empty()) o << ", \"tnText\": \"" << json::escape(n.text) << "\"";
            if (n.next != kTalkNext) o << ", \"tnNext\": " << n.next;
            if (!n.cond.empty()) o << ", \"tnIf\": \"" << json::escape(n.cond) << "\"";
            if (!n.effects.empty()) o << ", \"tnDo\": \"" << json::escape(n.effects) << "\"";
            if (!n.choices.empty()) {
                o << ", \"tnChoices\": [";
                for (size_t c = 0; c < n.choices.size(); ++c) {
                    const TalkChoice& ch = n.choices[c];
                    o << (c ? ", " : "") << "{\"tcText\": \"" << json::escape(ch.text) << "\"";
                    if (ch.next != kTalkNext) o << ", \"tcNext\": " << ch.next;
                    if (!ch.cond.empty()) o << ", \"tcIf\": \"" << json::escape(ch.cond) << "\"";
                    o << "}";
                }
                o << "]";
            }
            o << "}";
        }
        o << (t.nodes.empty() ? "]}" : "\n    ]}") << (i + 1 < talks.size() ? "," : "") << "\n";
    }
    o << "  ]";
    return o.str();
}

void talksFromJson(const std::string& text, std::vector<LevelTalk>& talks) {
    using namespace json;
    talks.clear();
    forEachArrayObject(text, "lvTalks", [&](const std::string& obj) {
        LevelTalk t;
        int nextId = 1;
        for (const LevelTalk& other : talks) nextId = std::max(nextId, other.id + 1);
        t.id = toInt(extractValue(obj, "tlId"), nextId);
        t.name = extractValue(obj, "tlName");
        forEachArrayObject(obj, "tlNodes", [&](const std::string& node) {
            TalkNode n;
            n.id = toInt(extractValue(node, "tnId"), t.nextNodeId());
            n.speaker = toInt(extractValue(node, "tnSpeaker"), kTalkNarrator);
            n.text = extractValue(node, "tnText");
            n.next = toInt(extractValue(node, "tnNext"), kTalkNext);
            n.cond = extractValue(node, "tnIf");
            n.effects = extractValue(node, "tnDo");
            forEachArrayObject(node, "tnChoices", [&](const std::string& choice) {
                TalkChoice c;
                c.text = extractValue(choice, "tcText");
                c.next = toInt(extractValue(choice, "tcNext"), kTalkNext);
                c.cond = extractValue(choice, "tcIf");
                n.choices.push_back(c);
            });
            t.nodes.push_back(n);
        });
        talks.push_back(t);
    });
}

double talkLineSeconds(const std::string& text) {
    return std::clamp(1.5 + 0.055 * (double)text.size(), 2.0, 8.0);
}

std::vector<int> talkFirstPath(const LevelTalk& talk) {
    std::vector<int> path;
    std::vector<char> seen(talk.nodes.size(), 0);
    int at = talk.nodes.empty() ? -1 : 0;
    while (at >= 0 && !seen[at]) {  // a loop back ends it
        seen[at] = 1;
        const TalkNode& n = talk.nodes[at];
        if (!n.text.empty()) path.push_back(at);
        at = talk.follow(at, n.choices.empty() ? n.next : n.choices[0].next);
    }
    return path;
}

void TalkRunner::start(const LevelTalk& talk, Holds holds, Apply apply) {
    _talk = talk;
    _holds = std::move(holds);
    _apply = std::move(apply);
    _at = -1;
    _offered.clear();
    enter(_talk.nodes.empty() ? -1 : 0);
}

// Comes to rest on the next line that has something to show: lines whose condition fails are
// passed over, lines without text only apply their effects.
void TalkRunner::enter(int index) {
    _offered.clear();
    int steps = 0;
    const int limit = (int)_talk.nodes.size() * 4 + 4;  // lines that only lead to each other end it
    while (index >= 0 && index < (int)_talk.nodes.size() && steps++ < limit) {
        const TalkNode& n = _talk.nodes[index];
        if (!n.cond.empty() && _holds && !_holds(n.cond)) {
            index = _talk.follow(index, kTalkNext);  // skipped: the line below it gets its turn
            continue;
        }
        if (_apply)
            for (const std::string& effect : splitStoryList(n.effects)) _apply(effect);
        for (size_t c = 0; c < n.choices.size(); ++c)
            if (n.choices[c].cond.empty() || !_holds || _holds(n.choices[c].cond)) _offered.push_back((int)c);
        if (n.text.empty() && _offered.empty()) {
            index = _talk.follow(index, n.next);
            continue;
        }
        _at = index;
        return;
    }
    _at = -1;
    _offered.clear();
}

void TalkRunner::advance() {
    if (!active() || !_offered.empty()) return;
    enter(_talk.follow(_at, _talk.nodes[_at].next));
}

void TalkRunner::choose(int k) {
    if (!active() || k < 0 || k >= (int)_offered.size()) return;
    enter(_talk.follow(_at, _talk.nodes[_at].choices[_offered[k]].next));
}

}  // namespace mech
