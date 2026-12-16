#pragma once

#include "terrain/level_progress.h"
#include "terrain/level_scenery.h"
#include <vector>

namespace mech {

// Playing back a level's presentation actions (camera moves, story actors, dialog).
//
// They never change a run: LevelProgress only records them as cues (which action came due, when).
// storyAt turns the cues of the robot being watched into what to show at a level time. It is a
// pure function, so every view of the same robot shows the same thing and nothing is stored.
struct StoryState {
    struct Actor {
        Vec2 pos;  // feet, design coordinates
        bool visible = true;
        bool walking = false;
        int facing = 1;  // +1 right, -1 left
    };
    std::vector<Actor> actors;  // parallel to LevelData::npcs
    // Scenery objects (parallel to Scenery::decor; empty unless storyAt was given the scenery):
    // events can show, hide and move them like story actors.
    std::vector<DecorPose> decor;

    // A camera move: the view is `camBlend` of the way from the robot to camPos (0..1: it glides
    // there, stays, glides back). camZoom = metres above and below the point; 0 = unchanged.
    bool camera = false;
    Vec2 camPos;
    double camZoom = 0.0;
    double camBlend = 0.0;
    double camStart = 0.0;  // level time the move began (what a skip compares against)

    // The dialog line that is up; speaker = index into npcs (its speech bubble), -1 = the box.
    bool line = false;
    bool lineOfTalk = false;  // it is a conversation playing by itself (a Talk action), not a Dialog action
    std::string lineText;
    int speaker = -1;
};

constexpr double kStoryCamGlide = 0.6;  // s into and out of a camera move
constexpr double kStoryCamHold = 3.0;  // s it stays when the action gives no time
constexpr double kStoryLineSeconds = 4.0;  // s a dialog line is up when the action gives no time

// `level`: the watched robot's own LevelProgress::level() (the cues index its events). Camera
// moves that began before `skipBefore` are ignored (the player skipped them).
// `scenery`: the terrain's, when the view draws it (fills StoryState::decor).
StoryState storyAt(const LevelData& level, const std::vector<LevelProgress::Cue>& cues, double time,
                   double skipBefore = -1.0, const Scenery* scenery = nullptr);

// Without a run (the level designer): every actor where it was placed, nothing playing.
StoryState storyAtRest(const LevelData& level, const Scenery* scenery = nullptr);

// True when some event shows, hides or moves a scenery object: only then does a view need
// StoryState::decor (otherwise everything is drawn as placed).
bool storyMovesScenery(const LevelData& level);
// What a view draws the scenery with (Renderer::SceneDraw::poses): empty when no event touches it.
// `watched`: the robot or character whose run is shown; null = as the level starts.
std::vector<DecorPose> sceneryPoses(const LevelData& authored, const Scenery& scenery, const LevelProgress* watched);

}  // namespace mech
