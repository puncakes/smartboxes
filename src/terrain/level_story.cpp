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

StoryState storyAtRest(const LevelData& level, const Scenery* scenery) {
    StoryState s;
    s.actors.resize(level.npcs.size());
    for (size_t i = 0; i < level.npcs.size(); ++i) s.actors[i].pos = level.npcs[i].pos;
    if (scenery) {
        s.decor.resize(scenery->decor.size());
        for (size_t i = 0; i < scenery->decor.size(); ++i) {
            s.decor[i].pos = scenery->decor[i].pos;
            // Not there at the start exactly when some event shows it, as for story actors.
            s.decor[i].visible = !level.shownByEvent(LevelAction::Target::Decor, scenery->decor[i].id);
        }
    }
    return s;
}

bool storyMovesScenery(const LevelData& level) {
    for (const LevelEvent& e : level.events)
        for (const LevelAction& a : e.actions)
            if (a.kind == LevelAction::Target::Decor) return true;
    return false;
}

std::vector<DecorPose> sceneryPoses(const LevelData& authored, const Scenery& scenery, const LevelProgress* watched) {
    if (scenery.decor.empty() || !storyMovesScenery(watched ? watched->level() : authored)) return {};
    if (!watched) return storyAtRest(authored, &scenery).decor;
    return storyAt(watched->level(), watched->cues(), watched->time(), -1.0, &scenery).decor;
}

StoryState storyAt(const LevelData& level, const std::vector<LevelProgress::Cue>& cues, double time,
                   double skipBefore, const Scenery* scenery) {
    StoryState s = storyAtRest(level, scenery);
    std::vector<Walk> decorWalks(s.decor.size());
    for (size_t i = 0; i < s.decor.size(); ++i) decorWalks[i].from = decorWalks[i].to = s.decor[i].pos;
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
        const int thing = a.kind == LevelAction::Target::Decor && scenery ? scenery->decorIndex(a.target) : -1;
        switch (a.type) {
            case LevelAction::Type::Show:
            case LevelAction::Type::Hide:
                if (who >= 0) s.actors[who].visible = a.type == LevelAction::Type::Show;
                if (thing >= 0) s.decor[thing].visible = a.type == LevelAction::Type::Show;
                break;
            case LevelAction::Type::MoveNpc:
                if (thing >= 0) {
                    Walk& w = decorWalks[thing];
                    w = Walk{w.at(c.time), a.pos, c.time, a.seconds, true};
                }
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
                    s.line = true;  // the newest one that is still up
                    s.lineOfTalk = false;
                    s.lineText = a.text;
                    s.speaker = who;
                }
                break;
            // A conversation in a robot's run: nobody answers, so its first path plays by itself.
            case LevelAction::Type::Talk: {
                const LevelTalk* talk = level.findTalk(a.target);
                if (!talk) break;
                double at = c.time;
                for (int k : talkFirstPath(*talk)) {
                    const TalkNode& n = talk->nodes[k];
                    const double len = talkLineSeconds(n.text);
                    if (time >= at && time <= at + len) {
                        s.line = true;
                        s.lineOfTalk = true;
                        s.lineText = n.text;
                        s.speaker = n.speaker > 0 ? level.npcIndex(n.speaker) : -1;
                    }
                    at += len;
                }
                break;
            }
            default: break;
        }
    }
    for (size_t i = 0; i < decorWalks.size(); ++i) s.decor[i].pos = decorWalks[i].at(time);
    for (size_t i = 0; i < walks.size(); ++i) {
        s.actors[i].pos = walks[i].at(time);
        s.actors[i].walking = walks[i].moving(time);
    }
    // A line spoken by someone who is not there falls back to the box.
    if (s.line && s.speaker >= 0 && !s.actors[s.speaker].visible) s.speaker = -1;
    return s;
}

}  // namespace mech
