#include "robot/robot_pack.h"
#include "robot/robot_design.h"
#include "util/mini_json.h"
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

namespace mech {

namespace {
namespace fs = std::filesystem;
constexpr const char* kPackFormat = "neuralmech-robot-pack";
constexpr const char* kPackDir = "packfiles";  // folder of the design text's links inside a pack

bool readFile(const std::string& path, std::string& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::stringstream ss;
    ss << f.rdbuf();
    out = ss.str();
    return true;
}

// Temp file + rename, like every other file the game writes more than once.
bool writeFile(const fs::path& path, const std::string& text) {
    std::error_code ec;
    if (path.has_parent_path()) fs::create_directories(path.parent_path(), ec);
    const fs::path tmp = fs::path(path).concat(".tmp");
    {
        std::ofstream f(tmp, std::ios::binary);
        if (!f) return false;
        f << text;
        if (!f.good()) return false;
    }
    fs::rename(tmp, path, ec);
    if (ec) {
        fs::remove(path, ec);
        fs::rename(tmp, path, ec);
    }
    return !ec;
}

// A name that is safe as a file name on its own: no folders, nothing but letters, digits, . _ -
std::string safeName(const std::string& s) {
    std::string out;
    for (char c : fs::path(s).filename().generic_string())
        out += (std::isalnum((unsigned char)c) || c == '.' || c == '_' || c == '-') ? c : '_';
    while (!out.empty() && out.front() == '.') out.erase(out.begin());
    return out.empty() ? "file" : out;
}
}  // namespace

bool isRobotPack(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::string head(256, '\0');
    f.read(&head[0], (std::streamsize)head.size());
    head.resize((size_t)f.gcount());
    return head.find(kPackFormat) != std::string::npos;
}

std::string robotPackStem(const std::string& path) {
    std::string stem = fs::path(path).filename().generic_string();
    for (const char* ext : {kRobotPackExt, ".json"}) {
        const std::string e = ext;
        if (stem.size() > e.size() && stem.compare(stem.size() - e.size(), e.size(), e) == 0) {
            stem.resize(stem.size() - e.size());
            break;
        }
    }
    return safeName(stem);
}

bool RobotPack::loadFromFile(const std::string& path, std::string* err) {
    *this = RobotPack();
    std::string text;
    if (!readFile(path, text)) {
        if (err) *err = "cannot read " + path;
        return false;
    }
    if (json::extractValue(text, "format") != kPackFormat) {
        if (err) *err = path + " is not a robot pack";
        return false;
    }
    name = safeName(json::extractValue(text, "packName"));
    designText = json::extractValue(text, "packDesign");
    json::forEachArrayObject(text, "packFiles", [&](const std::string& obj) {
        File f{safeName(json::extractValue(obj, "packFile")), json::extractValue(obj, "packText")};
        files.push_back(std::move(f));
    });
    RobotDesign probe;
    if (!probe.fromJsonString(designText)) {
        if (err) *err = path + ": the pack's design cannot be read";
        return false;
    }
    return true;
}

bool RobotPack::saveToFile(const std::string& path, std::string* err) const {
    std::ostringstream o;
    o << "{\n  \"format\": \"" << kPackFormat << "\",\n  \"version\": 1,\n  \"packName\": \"" << json::escape(name)
      << "\",\n  \"packDesign\": \"" << json::escape(designText) << "\",\n  \"packFiles\": [\n";
    for (size_t i = 0; i < files.size(); ++i)
        o << "    {\"packFile\": \"" << json::escape(files[i].name) << "\", \"packText\": \""
          << json::escape(files[i].text) << "\"}" << (i + 1 < files.size() ? "," : "") << "\n";
    o << "  ]\n}\n";
    if (!writeFile(path, o.str())) {
        if (err) *err = "cannot write " + path;
        return false;
    }
    return true;
}

bool packRobot(const std::string& designFile, RobotPack& out, std::string* err, std::vector<std::string>* notes) {
    out = RobotPack();
    std::string text;
    RobotDesign design;
    DesignLinks links;
    if (!readFile(designFile, text) || !design.loadFromText(text, designFile, &links)) {
        if (err) *err = "cannot read the design " + designFile;
        return false;
    }
    out.name = robotPackStem(designFile);
    // Every linked file once, under a bare name; the links then point into the pack's folder.
    const fs::path packDir = fs::path(designFile).parent_path() / kPackDir;
    std::map<std::string, std::string> packed;  // absolute source path -> name in the pack
    auto take = [&](std::string& link) {
        if (link.empty()) return;
        std::error_code ec;
        const std::string src = fs::absolute(link, ec).lexically_normal().generic_string();
        auto it = packed.find(src);
        if (it == packed.end()) {
            RobotPack::File f;
            if (!readFile(link, f.text)) {
                if (notes) notes->push_back("missing, left out: " + link);
                link.clear();
                return;
            }
            const std::string base = safeName(link);
            f.name = base;
            for (int n = 2; std::any_of(out.files.begin(), out.files.end(),
                                        [&](const RobotPack::File& o) { return o.name == f.name; });
                 ++n)
                f.name = std::to_string(n) + "_" + base;
            it = packed.emplace(src, f.name).first;
            out.files.push_back(std::move(f));
        }
        link = (packDir / it->second).generic_string();
    };
    design.forEachNetworkPath(take);
    take(links.network);
    take(links.terrain);
    out.designText = design.fileText(designFile, &links);
    return true;
}

std::string unpackRobot(const RobotPack& pack, const std::string& dir, const std::string& nameIn, std::string* err) {
    const std::string name = safeName(nameIn.empty() ? pack.name : nameIn);
    const fs::path designFile = fs::path(dir) / (name + ".json");
    const fs::path filesDir = fs::path(dir) / (name + "_networks");
    RobotDesign design;
    DesignLinks links;
    if (!design.loadFromText(pack.designText, designFile.generic_string(), &links)) {
        if (err) *err = "the pack's design cannot be read";
        return "";
    }
    for (const RobotPack::File& f : pack.files)
        if (!writeFile(filesDir / safeName(f.name), f.text)) {
            if (err) *err = "cannot write " + (filesDir / safeName(f.name)).generic_string();
            return "";
        }
    // The design's links: from the pack's folder to where the files were just written.
    auto move = [&](std::string& link) {
        if (!link.empty()) link = (filesDir / safeName(link)).generic_string();
    };
    design.forEachNetworkPath(move);
    move(links.network);
    move(links.terrain);
    if (!writeFile(designFile, design.fileText(designFile.generic_string(), &links))) {
        if (err) *err = "cannot write " + designFile.generic_string();
        return "";
    }
    return designFile.generic_string();
}

std::string freeRobotName(const std::string& dir, const std::string& nameIn) {
    const std::string name = safeName(nameIn);
    std::error_code ec;
    auto taken = [&](const std::string& n) {
        return fs::exists(fs::path(dir) / (n + ".json"), ec) || fs::exists(fs::path(dir) / (n + "_networks"), ec);
    };
    if (!taken(name)) return name;
    for (int n = 2;; ++n)
        if (!taken(name + "_" + std::to_string(n))) return name + "_" + std::to_string(n);
}

}  // namespace mech
