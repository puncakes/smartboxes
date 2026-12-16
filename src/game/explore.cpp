#include "game/explore.h"
#include "terrain/level_events.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ostream>
#include <sstream>

namespace mech {

namespace {
constexpr double kReach = 1.3;  // m sideways from the character to what it can use
constexpr double kReachUp = 2.0;  // m up or down
}  // namespace

StoryRequest exitRequest(const std::string& target) {
    StoryRequest req;
    StoryTerm t;
    if (!parseExitTarget(target, t)) return req;
    req.kind = t.verb == StoryTerm::Verb::Shop    ? StoryRequest::Kind::Shop
               : t.verb == StoryTerm::Verb::Level ? StoryRequest::Kind::Level
               : t.verb == StoryTerm::Verb::Goto  ? StoryRequest::Kind::Goto
                                                  : StoryRequest::Kind::Workshop;
    req.arg = t.arg;
    req.door = t.value;
    return req;
}

void ExploreSession::open(const TerrainDesign& location, const std::string& name, StorySave* story,
                          const std::string& door, const std::vector<StoryQuest>* quests) {
    *this = ExploreSession();
    _name = name;
    _terrain = location;
    _story = story;
    _quests = quests;
    // The level machinery runs the place, minus what belongs to a robot's exam: nothing here can
    // be won or lost.
    LevelData level = _terrain.level;
    level.objectives.clear();
    level.timeLimit = 0.0;
    level.zones.erase(std::remove_if(level.zones.begin(), level.zones.end(),
                                     [](const LevelZone& z) { return z.kind == LevelZone::Kind::Hazard; }),
                      level.zones.end());
    level.eventSeed = 1;
    expandEvents(level, &_terrain);
    // The character arrives at the door it was sent to, else at the spawn marker.
    double x = _terrain.spawnX, y = _terrain.heightAt(_terrain.spawnX) + 0.5;
    for (const LevelZone& z : _terrain.level.zones)
        if (z.kind == LevelZone::Kind::Exit && !door.empty() && z.name == door) {
            x = z.pos.x;
            y = z.pos.y;
        }
    _avatar.place(_terrain, x, y);
    _progress.begin(level, -1e9, _avatar.centre());
    _story->location = name;
    _story->door = door;
    _changed = true;
    afterStoryChange();
    findUsable(storyNow());
}

StoryState ExploreSession::storyNow() const {
    return storyAt(_progress.level(), _progress.cues(), _progress.time(), -1.0, &_terrain.scenery);
}

std::string ExploreSession::speakerName(int speaker) const {
    if (speaker == kTalkPlayer) return "You";
    const LevelNpc* c = speaker > 0 ? _terrain.level.findNpc(speaker) : nullptr;
    return c ? c->name : std::string();
}

bool ExploreSession::takeStoryChanged() {
    const bool was = _changed;
    _changed = false;
    return was;
}

std::vector<std::string> ExploreSession::takeCompletedQuests() {
    std::vector<std::string> out;
    out.swap(_completed);
    return out;
}

// The story moved: quests that are now fulfilled complete, and events are allowed or not by their
// conditions.
void ExploreSession::afterStoryChange() {
    if (_quests)
        for (const std::string& id : _story->updateQuests(*_quests)) {
            _completed.push_back(id);
            _changed = true;  // (its reward was paid: the story is to be saved)
        }
    const auto& events = _progress.level().events;
    for (size_t i = 0; i < events.size(); ++i)
        _progress.setEventAllowed(i, events[i].cond.empty() || storyHolds(events[i].cond, *_story));
}

void ExploreSession::applyEffects(const std::string& effects) {
    if (effects.empty()) return;
    _story->applyAll(effects, &_request);
    _changed = true;
    afterStoryChange();
}

void ExploreSession::startTalk(int talkId) {
    const LevelTalk* talk = _terrain.level.findTalk(talkId);
    if (!talk || _talk.active()) return;
    _talk.start(*talk, [this](const std::string& cond) { return storyHolds(cond, *_story); },
                [this](const std::string& effect) {
                    _story->apply(effect, &_request);
                    _changed = true;
                });
    afterStoryChange();  // (its first line may already have changed the story)
}

// What the events did that only a location acts on: a Talk action starts its conversation (here
// the player answers), an Effect action changes the story.
void ExploreSession::consumeCues() {
    const auto& cues = _progress.cues();
    const auto& events = _progress.level().events;
    for (; _cuesSeen < cues.size(); ++_cuesSeen) {
        const LevelProgress::Cue& c = cues[_cuesSeen];
        if (c.event < 0 || c.event >= (int)events.size()) continue;
        if (c.action < 0 || c.action >= (int)events[c.event].actions.size()) continue;
        const LevelAction& a = events[c.event].actions[c.action];
        if (a.type == LevelAction::Type::Talk)
            startTalk(a.target);
        else if (a.type == LevelAction::Type::Effect)
            applyEffects(a.text);
    }
}

// The nearest thing in reach that using does something with: an actor with a conversation or an
// event waiting for it, a door, a spot, a scenery object an event waits for.
void ExploreSession::findUsable(const StoryState& now) {
    _usable = Usable();
    const LevelData& lv = _progress.level();
    const Vec2 me = _avatar.centre();
    const auto waited = [&](LevelAction::Target kind, int id) {
        for (size_t i = 0; i < lv.events.size(); ++i) {
            const LevelEvent& e = lv.events[i];
            if (e.when == LevelEvent::When::Interact && e.refKind == kind && e.ref == id &&
                (e.cond.empty() || storyHolds(e.cond, *_story)))
                return true;
        }
        return false;
    };
    double best = 1e9;
    const auto offer = [&](LevelAction::Target kind, int id, Vec2 at, double dist, const std::string& prompt) {
        if (dist >= best) return;
        best = dist;
        _usable.kind = kind;
        _usable.id = id;
        _usable.pos = at;
        _usable.prompt = prompt;
    };
    for (size_t i = 0; i < lv.npcs.size() && i < now.actors.size(); ++i) {
        const LevelNpc& c = lv.npcs[i];
        if (!now.actors[i].visible) continue;
        const Vec2 at = now.actors[i].pos;
        const double dx = std::fabs(at.x - me.x);
        if (dx > kReach || std::fabs(at.y + c.height * 0.5 - me.y) > kReachUp) continue;
        const bool talks = c.talk != 0 && lv.findTalk(c.talk);
        if (!talks && !waited(LevelAction::Target::Npc, c.id)) continue;
        offer(LevelAction::Target::Npc, c.id, at + Vec2(0.0, c.height), dx, "Talk to " + (c.name.empty() ? "them" : c.name));
    }
    for (const LevelZone& z : lv.zones) {
        if (!z.contains(me)) continue;
        const double dx = std::fabs(z.pos.x - me.x) + 0.01;  // (an actor at the same spot comes first)
        const Vec2 at = z.pos + Vec2(0.0, z.h * 0.5);
        if (z.kind == LevelZone::Kind::Exit && exitRequest(z.target).kind != StoryRequest::Kind::None) {
            const StoryRequest req = exitRequest(z.target);
            offer(LevelAction::Target::Zone, z.id, at, dx,
                  req.kind == StoryRequest::Kind::Workshop ? "Enter the workshop"
                  : req.kind == StoryRequest::Kind::Level  ? "Robot level: " + req.arg.substr(req.arg.find('/') + 1)
                  : req.kind == StoryRequest::Kind::Shop   ? "Enter the shop"
                                                           : "Go to " + req.arg);
        } else if (waited(LevelAction::Target::Zone, z.id)) {
            offer(LevelAction::Target::Zone, z.id, at, dx, z.name.empty() ? "Use" : z.name);
        }
    }
    for (size_t i = 0; i < _terrain.scenery.decor.size() && i < now.decor.size(); ++i) {
        const SceneDecor& d = _terrain.scenery.decor[i];
        if (!now.decor[i].visible || !waited(LevelAction::Target::Decor, d.id)) continue;
        const double dx = std::fabs(now.decor[i].pos.x - me.x) + 0.02;
        if (dx > kReach) continue;
        offer(LevelAction::Target::Decor, d.id, Vec2(now.decor[i].pos.x, me.y + Avatar::kHeight * 0.5), dx,
              d.name.empty() ? "Use" : d.name);
    }
}

void ExploreSession::use() {
    if (_usable.kind == LevelAction::Target::None) return;
    const LevelData& lv = _progress.level();
    // Events that wait for it come first; without any, an actor says its piece and a door opens.
    const int fired = _progress.interact(_usable.kind, _usable.id);
    consumeCues();
    if (_usable.kind == LevelAction::Target::Npc) {
        const LevelNpc* c = lv.findNpc(_usable.id);
        if (fired == 0 && c && c->talk != 0) startTalk(c->talk);
    } else if (_usable.kind == LevelAction::Target::Zone) {
        const LevelZone* z = lv.findZone(_usable.id);
        // (An event that fired instead keeps the door shut: a locked gate is a door with a
        // "When used" event that has a condition and says why.)
        if (fired == 0 && z && z->kind == LevelZone::Kind::Exit && _request.kind == StoryRequest::Kind::None)
            _request = exitRequest(z->target);
    }
}

bool ExploreSession::buy(size_t offer, std::string* why) {
    if (!shopOpen() || offer >= _offers.size()) {
        if (why) *why = "There is no such offer";
        return false;
    }
    if (!buyOffer(_offers[offer], *_story, why)) return false;
    _changed = true;
    _offers = shopOffers(*shop(), *_story);
    afterStoryChange();
    return true;
}

void ExploreSession::step(const ExploreInput& in) {
    if (!isOpen()) return;
    _time += Avatar::kStep;
    // A shop this location has opens once the conversation that asked for it is over.
    if (!_talk.active() && _request.kind == StoryRequest::Kind::Shop) {
        const auto& shops = _terrain.level.shops;
        for (size_t i = 0; i < shops.size(); ++i)
            if (shops[i].id == _request.arg) {
                _shop = (int)i;
                _offers = shopOffers(shops[i], *_story);
                _request = StoryRequest();
            }
    }
    if (shopOpen()) {  // the world waits
        _useHeld = in.use;
        _nextHeld = in.next;
        _chooseHeld = in.choose;
        _avatar.step(_terrain, AvatarInput());
        return;
    }
    // Keys act once per press.
    const bool usePressed = in.use && !_useHeld, nextPressed = in.next && !_nextHeld;
    const int choosePressed = in.choose != _chooseHeld ? in.choose : 0;
    _useHeld = in.use;
    _nextHeld = in.next;
    _chooseHeld = in.choose;

    if (_talk.active()) {  // the world waits while people talk
        _avatar.step(_terrain, AvatarInput());
        if (!_talk.choices().empty()) {
            if (choosePressed >= 1 && choosePressed <= (int)_talk.choices().size()) _talk.choose(choosePressed - 1);
        } else if (nextPressed || usePressed) {
            _talk.advance();
        }
        afterStoryChange();
        return;
    }
    _avatar.step(_terrain, in.walk);
    const std::vector<LevelProbe> body{LevelProbe{_avatar.centre(), Avatar::kHeight * 0.5}};
    _progress.step(Avatar::kStep, _avatar.centre(), body);
    consumeCues();
    findUsable(storyNow());
    if (usePressed) use();
}

std::string ExploreSession::status() const {
    char buf[160];
    std::snprintf(buf, sizeof buf, "Explore: location=%s pos=%.2f,%.2f ground=%d falls=%d items=%d talk=%d", _name.c_str(),
                  _avatar.pos.x, _avatar.pos.y, _avatar.grounded ? 1 : 0, _avatar.falls, _progress.itemsCollected(),
                  _talk.active() ? _talk.talkId() : 0);
    std::string s = buf;
    s += " use=" + (_usable.prompt.empty() ? std::string("-") : _usable.prompt);
    if (shopOpen()) s += " shop=" + shop()->id;
    if (_request.kind != StoryRequest::Kind::None)
        s += std::string(" request=") +
             (_request.kind == StoryRequest::Kind::Shop    ? "shop:"
              : _request.kind == StoryRequest::Kind::Level ? "level:"
              : _request.kind == StoryRequest::Kind::Goto  ? "goto:"
                                                           : "workshop") +
             _request.arg + (_request.door.empty() ? "" : "#" + _request.door);
    return s + " " + _story->summary();
}

bool runExploreScript(ExploreSession& s, const std::string& script, std::ostream* out, std::string* err) {
    // A conversation line is printed once, when it comes up.
    int shownTalk = 0;
    const TalkNode* shownLine = nullptr;
    std::string shownCue;  // (an event's Dialog line, shown for a while: printed once as "Says: ...")
    const auto say = [&]() {
        const StoryState now = s.storyNow();
        const std::string cue = now.line && !now.lineOfTalk && !s.talking() ? now.lineText : std::string();
        if (cue != shownCue && !cue.empty() && out) *out << "Says: " << cue << "\n";
        shownCue = cue;
        const TalkNode* line = s.talking() ? s.talk().line() : nullptr;
        if (line == shownLine && (!line || shownTalk == s.talk().talkId())) return;
        shownLine = line;
        shownTalk = line ? s.talk().talkId() : 0;
        if (!line || !out) return;
        const std::string who = s.speakerName(line->speaker);
        if (!line->text.empty()) *out << (who.empty() ? "-" : who) << ": " << line->text << "\n";
        for (size_t k = 0; k < s.talk().choices().size(); ++k)
            *out << "  " << k + 1 << ") " << line->choices[s.talk().choices()[k]].text << "\n";
    };
    const auto run = [&](double seconds, const ExploreInput& held, const ExploreInput& first) {
        const int steps = std::max(1, (int)std::lround(seconds / Avatar::kStep));
        for (int i = 0; i < steps; ++i) {
            s.step(i == 0 ? first : held);
            say();
        }
        s.step(ExploreInput());  // keys up
        say();
    };
    say();
    std::stringstream ops(script);
    std::string op;
    while (std::getline(ops, op, ';')) {
        if (op.empty()) continue;
        std::vector<std::string> f;
        std::stringstream fields(op);
        for (std::string x; std::getline(fields, x, ':');) f.push_back(x);
        if (f.empty()) continue;
        size_t at = 0;
        ExploreInput held, first;
        const std::string& k = f[0];
        bool timed = true;
        if (k == "run" || k == "jump") {
            held.walk.run = k == "run";
            first.walk.jump = k == "jump";
            at = 1;
        }
        const std::string dir = at < f.size() ? f[at] : "";
        if (dir == "right" || dir == "left") {
            held.walk.move = dir == "right" ? 1.0 : -1.0;
            ++at;
        } else if (k == "wait") {
            at = 1;
        } else if (k == "shop" || k == "buy" || k == "leave") {  // the open shop
            if (k == "leave") {
                s.closeShop();
            } else if (!s.shopOpen()) {
                if (out) *out << "Shop: none is open\n";
            } else if (k == "shop") {
                if (out) *out << "Shop: " << s.shop()->id << " | " << s.shop()->name << " | credits=" << s.story().credits() << "\n";
                for (size_t i = 0; out && i < s.offers().size(); ++i) {
                    const ShopOffer& o = s.offers()[i];
                    *out << "  " << i + 1 << ") " << o.item.text() << " | " << o.label << " | " << o.price << " | "
                         << (!o.problem.empty() ? "problem: " + o.problem : o.owned ? "owned" : "for sale") << "\n";
                }
            } else {
                const size_t n = f.size() > 1 ? (size_t)std::atoi(f[1].c_str()) : 0;
                std::string why;
                const std::string label = n >= 1 && n <= s.offers().size() ? s.offers()[n - 1].label : "?";
                const bool ok = n >= 1 && s.buy(n - 1, &why);
                if (out) *out << (ok ? "Bought: " + label + " (credits left " + std::to_string(s.story().credits()) + ")" : "Refused: " + why) << "\n";
            }
            continue;
        } else if (k == "use" || k == "next" || k == "choose" || k == "print") {
            timed = false;
        } else if (k != "jump") {
            if (err) *err = "could not do \"" + op + "\"";
            return false;
        }
        first.walk.move = held.walk.move;
        first.walk.run = held.walk.run;
        if (timed) {
            run(at < f.size() ? std::atof(f[at].c_str()) : k == "jump" ? 0.9 : 1.0, held, first);
        } else if (k == "print") {
            if (out) *out << s.status() << "\n";
        } else {
            first.use = k == "use";
            first.next = k == "next";
            first.choose = k == "choose" && f.size() > 1 ? std::atoi(f[1].c_str()) : 0;
            if (k == "choose" && out) *out << "  > " << first.choose << "\n";
            run(Avatar::kStep, ExploreInput(), first);
        }
    }
    return true;
}

}  // namespace mech
