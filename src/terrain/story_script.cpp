#include "terrain/story_script.h"
#include <cctype>
#include <cstdlib>

namespace mech {

namespace {
std::string trimmed(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace((unsigned char)s[a])) ++a;
    while (b > a && std::isspace((unsigned char)s[b - 1])) --b;
    return s.substr(a, b - a);
}

// A name or id: letters, digits and _ - / . (level ids are "campaign/01_first_steps").
bool isName(const std::string& s) {
    if (s.empty()) return false;
    for (unsigned char c : s)
        if (!std::isalnum(c) && c != '_' && c != '-' && c != '/' && c != '.') return false;
    return true;
}

bool isNumber(const std::string& s) {
    if (s.empty() || s.size() > 9) return false;
    for (unsigned char c : s)
        if (!std::isdigit(c)) return false;
    return true;
}

bool fail(std::string* why, const std::string& text) {
    if (why) *why = text;
    return false;
}

// "verb:rest" -> rest, when the term starts with the verb.
bool after(const std::string& term, const char* verb, std::string& rest) {
    const std::string v = std::string(verb) + ":";
    if (term.compare(0, v.size(), v) != 0) return false;
    rest = trimmed(term.substr(v.size()));
    return true;
}

bool named(StoryTerm& out, StoryTerm::Verb verb, const std::string& rest, const char* what, std::string* why) {
    if (!isName(rest)) return fail(why, std::string(what) + " needs a name (letters, digits, _ - / .)");
    out.verb = verb;
    out.arg = rest;
    return true;
}
}  // namespace

const char* questStateName(QuestState s) {
    return s == QuestState::Active ? "active" : s == QuestState::Done ? "done" : "new";
}

std::vector<std::string> splitStoryList(const std::string& list) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= list.size()) {
        size_t end = list.find(',', start);
        if (end == std::string::npos) end = list.size();
        const std::string term = trimmed(list.substr(start, end - start));
        if (!term.empty()) out.push_back(term);
        start = end + 1;
    }
    return out;
}

bool parseStoryCond(const std::string& text, StoryTerm& out, std::string* why) {
    out = StoryTerm();
    std::string term = trimmed(text), rest;
    if (!term.empty() && term[0] == '!') {
        out.negate = true;
        term = trimmed(term.substr(1));
    }
    if (after(term, "flag", rest)) return named(out, StoryTerm::Verb::Flag, rest, "flag:", why);
    if (after(term, "won", rest)) return named(out, StoryTerm::Verb::Won, rest, "won:", why);
    if (after(term, "owns", rest)) return named(out, StoryTerm::Verb::Owns, rest, "owns:", why);
    if (after(term, "quest", rest)) {
        const size_t eq = rest.find('=');
        const std::string id = trimmed(rest.substr(0, eq)), state = eq == std::string::npos ? "" : trimmed(rest.substr(eq + 1));
        if (!isName(id)) return fail(why, "quest: needs a quest id (quest:ID=active)");
        out.verb = StoryTerm::Verb::Quest;
        out.arg = id;
        if (state == "new")
            out.number = (int)QuestState::New;
        else if (state == "active")
            out.number = (int)QuestState::Active;
        else if (state == "done")
            out.number = (int)QuestState::Done;
        else
            return fail(why, "quest:" + id + " needs =new, =active or =done");
        return true;
    }
    if (term.compare(0, 7, "credits") == 0) {
        rest = trimmed(term.substr(7));
        if (rest.compare(0, 2, ">=") != 0 || !isNumber(trimmed(rest.substr(2)))) return fail(why, "write credits>=N");
        out.verb = StoryTerm::Verb::Credits;
        out.number = std::atoi(trimmed(rest.substr(2)).c_str());
        return true;
    }
    return fail(why, "'" + term + "' is not a condition (flag: won: quest: credits>= owns:)");
}

bool parseExitTarget(const std::string& target, StoryTerm& out) {
    if (target.empty() || target.find(',') != std::string::npos) return false;
    return (parseStoryEffect(target, out) || parseStoryEffect("goto:" + target, out)) && out.request();
}

bool parseStoryEffect(const std::string& text, StoryTerm& out, std::string* why) {
    out = StoryTerm();
    const std::string term = trimmed(text);
    std::string rest;
    if (term == "workshop") {
        out.verb = StoryTerm::Verb::Workshop;
        return true;
    }
    if (after(term, "set", rest)) return named(out, StoryTerm::Verb::Set, rest, "set:", why);
    if (after(term, "clear", rest)) return named(out, StoryTerm::Verb::Clear, rest, "clear:", why);
    if (after(term, "part", rest)) return named(out, StoryTerm::Verb::Part, rest, "part:", why);
    if (after(term, "robot", rest)) return named(out, StoryTerm::Verb::Robot, rest, "robot:", why);
    if (after(term, "shop", rest)) return named(out, StoryTerm::Verb::Shop, rest, "shop:", why);
    if (after(term, "level", rest)) return named(out, StoryTerm::Verb::Level, rest, "level:", why);
    if (after(term, "credits", rest)) {
        const bool minus = !rest.empty() && rest[0] == '-';
        const std::string digits = !rest.empty() && (rest[0] == '+' || rest[0] == '-') ? rest.substr(1) : rest;
        if (!isNumber(digits)) return fail(why, "write credits:+N or credits:-N");
        out.verb = StoryTerm::Verb::AddCredits;
        out.number = std::atoi(digits.c_str()) * (minus ? -1 : 1);
        return true;
    }
    if (after(term, "quest", rest)) {
        std::string id;
        if (after(rest, "start", id)) return named(out, StoryTerm::Verb::QuestStart, id, "quest:start:", why);
        if (after(rest, "done", id)) return named(out, StoryTerm::Verb::QuestDone, id, "quest:done:", why);
        return fail(why, "write quest:start:ID or quest:done:ID");
    }
    if (after(term, "goto", rest)) {
        const size_t hash = rest.find('#');
        const std::string place = trimmed(rest.substr(0, hash)), door = hash == std::string::npos ? "" : trimmed(rest.substr(hash + 1));
        if (!isName(place) || (!door.empty() && !isName(door))) return fail(why, "write goto:LOCATION or goto:LOCATION#DOOR");
        out.verb = StoryTerm::Verb::Goto;
        out.arg = place;
        out.value = door;
        return true;
    }
    return fail(why, "'" + term + "' is not an effect (set: clear: credits: quest: part: robot: shop: level: goto: workshop)");
}

std::string checkStoryConds(const std::string& list) {
    StoryTerm t;
    std::string why;
    for (const std::string& term : splitStoryList(list))
        if (!parseStoryCond(term, t, &why)) return why;
    return "";
}

std::string checkStoryEffects(const std::string& list) {
    StoryTerm t;
    std::string why;
    for (const std::string& term : splitStoryList(list))
        if (!parseStoryEffect(term, t, &why)) return why;
    return "";
}

bool storyHolds(const std::string& list, const StoryFacts& facts) {
    for (const std::string& term : splitStoryList(list)) {
        StoryTerm t;
        if (!parseStoryCond(term, t)) return false;
        bool is = false;
        switch (t.verb) {
            case StoryTerm::Verb::Flag: is = facts.flag(t.arg); break;
            case StoryTerm::Verb::Won: is = facts.won(t.arg); break;
            case StoryTerm::Verb::Owns: is = facts.owns(t.arg); break;
            case StoryTerm::Verb::Quest: is = (int)facts.quest(t.arg) == t.number; break;
            case StoryTerm::Verb::Credits: is = facts.credits() >= t.number; break;
            default: break;
        }
        if (is == t.negate) return false;
    }
    return true;
}

const char* storyCondHelp() {
    return "Conditions, separated by commas (all must hold; ! in front = not): flag:NAME, won:LEVEL, "
           "quest:ID=new|active|done, credits>=N, owns:PART. Example: flag:met_mechanic, !quest:first_steps=done";
}

const char* storyEffectHelp() {
    return "Effects, separated by commas, in order: set:NAME, clear:NAME, credits:+N, quest:start:ID, quest:done:ID, "
           "part:ID, robot:PACK, and where the player goes next: shop:ID, level:ID, goto:LOCATION#DOOR, workshop. "
           "Example: set:met_mechanic, quest:start:first_steps";
}

}  // namespace mech
