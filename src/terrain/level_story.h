#pragma once

#include "terrain/level_progress.h"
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

    // A camera move: the view is `camBlend` of the way from the robot to camPos (0..1: it glides
    // there, stays, glides back). camZoom = metres above and below the point; 0 = unchanged.
    bool camera = false;
    Vec2 camPos;
    double camZoom = 0.0;
    double camBlend = 0.0;
    double camStart = 0.0;  // level time the move began (what a skip compares against)

    // The dialog line that is up; speaker = index into npcs (its speech bubble), -1 = the box.
    const LevelAction* line = nullptr;
    int speaker = -1;
};

constexpr double kStoryCamGlide = 0.6;  // s into and out of a camera move
constexpr double kStoryCamHold = 3.0;  // s it stays when the action gives no time
constexpr double kStoryLineSeconds = 4.0;  // s a dialog line is up when the action gives no time

// `level`: the watched robot's own LevelProgress::level() (the cues index its events). Camera
// moves that began before `skipBefore` are ignored (the player skipped them).
StoryState storyAt(const LevelData& level, const std::vector<LevelProgress::Cue>& cues, double time,
                   double skipBefore = -1.0);

// Without a run (the level designer): every actor where it was placed, nothing playing.
StoryState storyAtRest(const LevelData& level);

}  // namespace mech
