#include "util/profile.h"
#include <cstdlib>
#include <filesystem>

namespace mech {
namespace profile {

namespace {
std::string g_dir;

std::string env(const char* name) {
    const char* v = std::getenv(name);
    return v ? std::string(v) : std::string();
}

std::string defaultDir() {
    namespace fs = std::filesystem;
#if defined(_WIN32)
    const std::string base = env("APPDATA");
    if (!base.empty()) return (fs::path(base) / "NeuralMech").generic_string();
#elif defined(__APPLE__)
    const std::string home = env("HOME");
    if (!home.empty()) return (fs::path(home) / "Library" / "Application Support" / "NeuralMech").generic_string();
#else
    const std::string xdg = env("XDG_DATA_HOME"), home = env("HOME");
    if (!xdg.empty()) return (fs::path(xdg) / "neuralmech").generic_string();
    if (!home.empty()) return (fs::path(home) / ".local" / "share" / "neuralmech").generic_string();
#endif
    return "profile";
}
}  // namespace

void setDir(const std::string& d) {
    g_dir = std::filesystem::path(d).generic_string();
}

const std::string& dir() {
    if (g_dir.empty()) g_dir = defaultDir();
    return g_dir;
}

std::string path(const std::string& rel, bool create) {
    const std::filesystem::path p = std::filesystem::path(dir()) / rel;
    if (create) {
        std::error_code ec;  // a failure shows up when the file is written
        std::filesystem::create_directories(p.parent_path(), ec);
    }
    return p.generic_string();
}

}  // namespace profile
}  // namespace mech
