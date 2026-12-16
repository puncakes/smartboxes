#pragma once
// The program's modes; main() picks one from the command line. Each returns the process exit code.
#include "app/cli_options.h"
#include "robot/controller_layout.h"
#include "terrain/terrain.h"
#include <string>
#include <vector>

namespace mech {

class RobotDesign;
struct AssistEvent;

// --check-design F: a design's network channels and controllers (stderr) and its re-saved JSON (stdout).
int checkDesign(const std::string& path);
// --check-level F: what is wrong with a terrain file's level ("problem: ..." cannot be won like
// this, "remark: ...") and "verified: yes|no|stale". Exit code 0 fine / 1 a problem / 2 not readable.
int checkLevelFile(const std::string& path);

// --check-catalog: one line per entry of the part catalog (parts/*.json) plus "problem: ..." lines
// (unusable entry, art without a file). Exit code 0 fine / 1 a problem.
int checkCatalog();

// --check-biomes: one line per tileset of gfx/ (atlas, descriptor, sky, layers, decor) plus "problem: ..."
// lines (unreadable atlas, a picture outside it, a bad descriptor entry). Exit code 0 fine / 1 a problem.
int checkBiomes();

// --explore: a location (a terrain file) walked by script with a scratch story, no window. Script
// ops, separated by ';': right:S / left:S (walk for S seconds), run:right:S, jump (on the spot),
// jump:right:S, wait:S, use ([E]), next, choose:K, print (the status line now). Prints each
// conversation line as it comes up ("Name: text", then its replies) and ends with the status line
// "Explore: location=… pos=x,y ground=0|1 falls=n items=n talk=id use=PROMPT [request=…] flags=… …".
// `door`: the exit to arrive at; `story`: effects applied first. Exit code 0 / 2 could not start.
// `profileStory`: the profile's story.json instead of a scratch story; it is written at the end,
// and what was bought is installed into the profile's robots/ (one `Install: …` line each).
int runExplore(const std::string& file, const std::string& script, const std::string& door, const std::string& story,
               bool profileStory = false);

// --check-art: one line per scenery picture of gfx/scenery (pixels, size in metres) plus "problem: ..."
// (unreadable file) / "remark: ..." lines. Exit code 0 fine / 1 a problem.
int checkArt();

// --play-talk: a conversation of a level file played as text with a scratch story (`story`: effects
// applied first; `choices`: "2,1" = the reply taken at each choice, 1-based, default the first).
// Prints one line per line said ("Name: text"), the replies on offer, then "Talk: ended lines=n" and
// "Story: ..." (StorySave::summary). Exit code 0 / 2 could not start.
int playTalk(const std::string& levelFile, int talkId, const std::string& choices, const std::string& story);

// --check-campaign: one line per campaign level (chapter, file, title, control, unlock, rewards, starter
// robot, training courses) plus "problem: ..." / "remark: ..." lines. Exit code 0 fine / 1 a problem.
int checkCampaignFiles();

// --pack-robot OUT / --unpack-robot PACK: a robot as one file (robot/robot_pack.h). Exit code 0 / 1.
int packRobotFile(const std::string& designPath, const std::string& outPath);
int unpackRobotFile(const std::string& packPath);

// --headless: train without a window, then save the champion (or run the --bench-sessions benchmark).
int runHeadless(CliOptions& o, const TerrainDesign& terrain);

// --attempt: one judged run of the design's saved networks on the terrain's objectives (a level it
// was not trained on, typically). Exit code 0 = won, 1 = lost, 2 = could not start.
int runAttempt(CliOptions& o, const TerrainDesign& terrain);
// --attempt-assists "TIME:waypoint:X:Y,TIME:recover,TIME:extra_time": the assists to spend, sorted
// by time. False (err) on a malformed list. Also used by --screenshot-attempt.
bool parseAssistPlan(const std::string& spec, std::vector<AssistEvent>& out, std::string& err);

// --bench-sessions N: how fast N concurrent training sessions (the editor's Skills & Sessions,
// Fast) simulate, against one runner with their total population.
int benchSessions(const RobotDesign& design, const TrainTarget& target, EvolutionConfig cfg,
                  const TerrainDesign& terrain, int sessions, double seconds);

// Default: the robot editor (also drives the --screenshot* flags).
int runEditor(const CliOptions& o, const TerrainDesign& terrain);

}  // namespace mech
