#include "game/progress.h"
#include "util/mini_json.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace mech {

void Progress::open(const std::string& file) {
    _file = file;
    _records.clear();
    std::ifstream f(file);
    if (!f) return;
    std::stringstream ss;
    ss << f.rdbuf();
    json::forEachArrayObject(ss.str(), "levels", [&](const std::string& obj) {
        LevelRecord r;
        r.level = json::extractValue(obj, "level");
        if (r.level.empty()) return;
        r.attempts = std::max(0, json::toInt(json::extractValue(obj, "attempts"), 0));
        r.wins = std::max(0, json::toInt(json::extractValue(obj, "wins"), 0));
        r.stars = std::clamp(json::toInt(json::extractValue(obj, "stars"), 0), 0, 3);
        r.bestTime = std::max(0.0, json::toDouble(json::extractValue(obj, "time"), 0.0));
        const std::string help = json::extractValue(obj, "help");
        for (AttemptHelp h : {AttemptHelp::None, AttemptHelp::Assisted, AttemptHelp::Piloted})
            if (help == attemptHelpName(h)) r.help = h;
        _records.push_back(r);
    });
}

const LevelRecord* Progress::find(const std::string& level) const {
    for (const LevelRecord& r : _records)
        if (r.level == level) return &r;
    return nullptr;
}

bool Progress::won(const std::string& level) const {
    const LevelRecord* r = find(level);
    return r && r->wins > 0;
}

bool Progress::record(const std::string& level, const AttemptResult& result) {
    if (!result.finished) return false;
    LevelRecord* rec = nullptr;
    for (LevelRecord& r : _records)
        if (r.level == level) rec = &r;
    if (!rec) {
        _records.push_back(LevelRecord{});
        rec = &_records.back();
        rec->level = level;
    }
    ++rec->attempts;
    if (!result.won()) return false;
    ++rec->wins;
    const bool best = result.stars > rec->stars ||
                      (result.stars == rec->stars && (rec->bestTime <= 0.0 || result.time < rec->bestTime));
    if (best) {
        rec->stars = result.stars;
        rec->bestTime = result.time;
        rec->help = result.help;
    }
    return best;
}

int Progress::totalStars() const {
    int n = 0;
    for (const LevelRecord& r : _records) n += r.stars;
    return n;
}

bool Progress::save() const {
    if (_file.empty()) return false;
    std::error_code ec;
    const std::filesystem::path target(_file);
    if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path(), ec);
    // Temp file + rename: a crash while writing never leaves half a progress file.
    const std::string tmp = _file + ".tmp";
    {
        std::ofstream f(tmp);
        if (!f) return false;
        f.precision(9);
        f << "{\n  \"format\": \"neuralmech-progress\",\n  \"version\": 1,\n  \"levels\": [\n";
        for (size_t i = 0; i < _records.size(); ++i) {
            const LevelRecord& r = _records[i];
            f << "    {\"level\": \"" << json::escape(r.level) << "\", \"attempts\": " << r.attempts
              << ", \"wins\": " << r.wins << ", \"stars\": " << r.stars << ", \"time\": " << r.bestTime
              << ", \"help\": \"" << attemptHelpName(r.help) << "\"}" << (i + 1 < _records.size() ? "," : "") << "\n";
        }
        f << "  ]\n}\n";
        if (!f.good()) return false;
    }
    std::filesystem::rename(tmp, target, ec);
    if (ec) {  // some filesystems refuse to rename over a file
        std::filesystem::remove(target, ec);
        std::filesystem::rename(tmp, target, ec);
    }
    return !ec;
}

}  // namespace mech
