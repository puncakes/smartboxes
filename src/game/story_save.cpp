#include "game/story_save.h"
#include "game/progress.h"
#include "util/mini_json.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace mech {

namespace {
std::string joined(const std::vector<std::string>& list, const char* sep) {
    std::string s;
    for (const std::string& x : list) s += (s.empty() ? "" : sep) + x;
    return s;
}
}  // namespace

bool StorySave::has(const std::vector<std::string>& list, const std::string& name) {
    return std::find(list.begin(), list.end(), name) != list.end();
}

void StorySave::add(std::vector<std::string>& list, const std::string& name) {
    if (!name.empty() && !has(list, name)) list.push_back(name);
}

void StorySave::drop(std::vector<std::string>& list, const std::string& name) {
    list.erase(std::remove(list.begin(), list.end(), name), list.end());
}

void StorySave::clear() {
    _credits = 0;
    _flags.clear();
    _active.clear();
    _done.clear();
    _parts.clear();
    _robots.clear();
    _skills.clear();
    location.clear();
    door.clear();
}

void StorySave::open(const std::string& file) {
    clear();
    _file = file;
    if (file.empty()) return;
    std::ifstream f(file);
    if (!f) return;
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    _credits = std::max(0, json::toInt(json::extractValue(text, "credits"), 0));
    location = json::extractValue(text, "location");
    door = json::extractValue(text, "door");
    // Names never hold a comma (terrain/story_script.h), so a list is one string.
    _flags = splitStoryList(json::extractValue(text, "flags"));
    _active = splitStoryList(json::extractValue(text, "questsActive"));
    _done = splitStoryList(json::extractValue(text, "questsDone"));
    _parts = splitStoryList(json::extractValue(text, "parts"));
    _robots = splitStoryList(json::extractValue(text, "robots"));
    _skills = splitStoryList(json::extractValue(text, "skills"));
}

bool StorySave::won(const std::string& levelId) const {
    return _progress && _progress->won(levelId);
}

QuestState StorySave::quest(const std::string& id) const {
    return has(_done, id) ? QuestState::Done : has(_active, id) ? QuestState::Active : QuestState::New;
}

void StorySave::setFlag(const std::string& name, bool on) {
    if (on)
        add(_flags, name);
    else
        drop(_flags, name);
}

bool StorySave::apply(const std::string& effect, StoryRequest* request) {
    StoryTerm t;
    if (!parseStoryEffect(effect, t)) return false;
    using Verb = StoryTerm::Verb;
    switch (t.verb) {
        case Verb::Set: setFlag(t.arg, true); break;
        case Verb::Clear: setFlag(t.arg, false); break;
        case Verb::AddCredits: addCredits(t.number); break;
        case Verb::QuestStart:
            if (quest(t.arg) == QuestState::New) _active.push_back(t.arg);  // a quest runs once
            break;
        case Verb::QuestDone:
            drop(_active, t.arg);
            add(_done, t.arg);
            break;
        case Verb::Part: own(t.arg); break;
        case Verb::Robot: ownRobot(t.arg); break;
        case Verb::Shop:
        case Verb::Level:
        case Verb::Goto:
        case Verb::Workshop:
            if (request) {
                request->kind = t.verb == Verb::Shop    ? StoryRequest::Kind::Shop
                                : t.verb == Verb::Level ? StoryRequest::Kind::Level
                                : t.verb == Verb::Goto  ? StoryRequest::Kind::Goto
                                                        : StoryRequest::Kind::Workshop;
                request->arg = t.arg;
                request->door = t.value;
            }
            break;
        default: return false;  // a condition's verb
    }
    return true;
}

void StorySave::applyAll(const std::string& effects, StoryRequest* request) {
    for (const std::string& term : splitStoryList(effects)) apply(term, request);
}

std::vector<std::string> StorySave::updateQuests(const std::vector<StoryQuest>& quests) {
    std::vector<std::string> completed;
    bool changed = true;
    while (changed) {  // ends: each pass completes a quest for good
        changed = false;
        for (const StoryQuest& q : quests) {
            if (q.goal.empty() || quest(q.id) != QuestState::Active || !storyHolds(q.goal, *this)) continue;
            drop(_active, q.id);
            add(_done, q.id);
            applyAll(q.reward);  // a reward never sends the player anywhere
            completed.push_back(q.id);
            changed = true;
        }
    }
    return completed;
}

bool StorySave::save() const {
    if (_file.empty()) return true;
    std::error_code ec;
    const std::filesystem::path target(_file);
    if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path(), ec);
    // Temp file + rename: a crash while writing never leaves half a story.
    const std::string tmp = _file + ".tmp";
    {
        std::ofstream f(tmp);
        if (!f) return false;
        f << "{\n  \"format\": \"neuralmech-story\",\n  \"version\": 1,\n  \"credits\": " << _credits
          << ",\n  \"location\": \"" << json::escape(location) << "\",\n  \"door\": \"" << json::escape(door)
          << "\",\n  \"flags\": \"" << json::escape(joined(_flags, ", ")) << "\",\n  \"questsActive\": \""
          << json::escape(joined(_active, ", ")) << "\",\n  \"questsDone\": \"" << json::escape(joined(_done, ", "))
          << "\",\n  \"parts\": \"" << json::escape(joined(_parts, ", ")) << "\",\n  \"robots\": \""
          << json::escape(joined(_robots, ", ")) << "\"";
        if (!_skills.empty()) f << ",\n  \"skills\": \"" << json::escape(joined(_skills, ", ")) << "\"";
        f << "\n}\n";
        if (!f.good()) return false;
    }
    std::filesystem::rename(tmp, target, ec);
    if (ec) {  // some filesystems refuse to rename over a file
        std::filesystem::remove(target, ec);
        std::filesystem::rename(tmp, target, ec);
    }
    return !ec;
}

std::string StorySave::summary() const {
    std::string quests;
    for (const std::string& q : _active) quests += (quests.empty() ? "" : ",") + q + ":active";
    for (const std::string& q : _done) quests += (quests.empty() ? "" : ",") + q + ":done";
    const auto orDash = [](const std::string& s) { return s.empty() ? std::string("-") : s; };
    return "flags=" + orDash(joined(_flags, ",")) + " credits=" + std::to_string(_credits) + " quests=" + orDash(quests) +
           " parts=" + orDash(joined(_parts, ",")) + " robots=" + orDash(joined(_robots, ",")) +
           (_skills.empty() ? "" : " skills=" + joined(_skills, ","));
}

}  // namespace mech
