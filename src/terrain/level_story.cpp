#include "terrain/level_story.h"
#include <algorithm>
#include <cmath>

namespace mech {

namespace {
// One actor's walk: from `from` to `to` between `start` and `start + seconds`.
struct Walk {
    Vec2 from, to;
    double start = 0.0, seconds = 0.0;
    bool any = false;
    Vec2 at(double time) const {
        if (seconds <= 1e-9 || time >= start + seconds) return to;
        const double t = std::max(0.0, (time - start) / seconds);
        return from + (to - from) * t;
    }
    bool moving(double time) const { return any && seconds > 1e-9 && time < start + seconds; }
};

double smooth(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
}  // namespace

StoryState storyAtRest(const LevelData& level) {
    StoryState s;
    s.actors.resize(level.npcs.size());
    for (size_t i = 0; i < level.npcs.size(); ++i) s.actors[i].pos = level.npcs[i].pos;
    return s;
}

StoryState storyAt(const LevelData& level, const std::vector<LevelProgress::Cue>& cues, double time,
                   double skipBefore) {
    StoryState s = storyAtRest(level);
    std::vector<Walk> walks(level.npcs.size());
    for (size_t i = 0; i < level.npcs.size(); ++i) {
        walks[i].from = walks[i].to = level.npcs[i].pos;
        // Not there at the start exactly when some event shows it, as for enemies.
        s.actors[i].visible = !level.shownByEvent(LevelAction::Target::Npc, level.npcs[i].id);
    }
    for (const LevelProgress::Cue& c : cues) {
        if (c.time > time || c.event < 0 || c.event >= (int)level.events.size()) continue;
        const auto& actions = level.events[c.event].actions;
        if (c.action < 0 || c.action >= (int)actions.size()) continue;
        const LevelAction& a = actions[c.action];
        const int who = a.kind == LevelAction::Target::Npc ? level.npcIndex(a.target) : -1;
        switch (a.type) {
            case LevelAction::Type::Show:
            case LevelAction::Type::Hide:
                if (who >= 0) s.actors[who].visible = a.type == LevelAction::Type::Show;
                break;
            case LevelAction::Type::MoveNpc:
                if (who >= 0) {
                    Walk& w = walks[who];
                    w = Walk{w.at(c.time), a.pos, c.time, a.seconds, true};
                    if (std::fabs(w.to.x - w.from.x) > 1e-6) s.actors[who].facing = w.to.x > w.from.x ? 1 : -1;
                }
                break;
            case LevelAction::Type::Camera: {
                if (c.time < skipBefore) break;
                const double hold = a.seconds > 0.0 ? a.seconds : kStoryCamHold;
                const double t = time - c.time, end = kStoryCamGlide * 2.0 + hold;
                if (t >= end) {  // over: a later one may still be on
                    if (s.camera && s.camStart <= c.time) s.camera = false;
                    break;
                }
                s.camera = true;
                s.camPos = a.pos;
                s.camZoom = a.zoom;
                s.camStart = c.time;
                s.camBlend = t < kStoryCamGlide ? smooth(t / kStoryCamGlide)
                             : t > kStoryCamGlide + hold ? smooth((end - t) / kStoryCamGlide)
                                                         : 1.0;
                break;
            }
            case LevelAction::Type::Dialog:
                if (!a.text.empty() && time <= c.time + (a.seconds > 0.0 ? a.seconds : kStoryLineSeconds)) {
                    s.line = &a;  // the newest one that is still up
                    s.speaker = who;
                }
                break;
            default: break;
        }
    }
    for (size_t i = 0; i < walks.size(); ++i) {
        s.actors[i].pos = walks[i].at(time);
        s.actors[i].walking = walks[i].moving(time);
    }
    // A line spoken by someone who is not there falls back to the box.
    if (s.line && s.speaker >= 0 && !s.actors[s.speaker].visible) s.speaker = -1;
    return s;
}

}  // namespace mech
