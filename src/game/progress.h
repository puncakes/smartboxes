#pragma once

#include "sim/simulation_runner.h"
#include <string>
#include <vector>

namespace mech {

// The player's record on one level.
struct LevelRecord {
    std::string level;  // LevelEntry::id
    int attempts = 0, wins = 0;
    int stars = 0;  // best
    double bestTime = 0.0;  // of the best-star win (fastest among those); 0 = never won
    AttemptHelp help = AttemptHelp::None;  // of that win
};

// Progress of a profile: one record per level attempted, kept in a JSON file that is rewritten
// (atomically) after every finished attempt.
class Progress {
public:
    // Reads `file` if it is there; later saves go to it.
    void open(const std::string& file);
    const LevelRecord* find(const std::string& level) const;
    bool won(const std::string& level) const;
    // Counts a finished attempt. True if it is the level's new best (more stars, or as many faster).
    bool record(const std::string& level, const AttemptResult& result);
    bool save() const;  // false: could not write
    int totalStars() const;
    const std::string& file() const { return _file; }

private:
    std::string _file;
    std::vector<LevelRecord> _records;
};

}  // namespace mech
