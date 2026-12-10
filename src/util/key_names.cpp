#include "util/key_names.h"
#include <cctype>

namespace mech {

namespace {
// GLFW key codes.
constexpr int kKey0 = 48, kKey9 = 57, kKeyA = 65, kKeyZ = 90;
constexpr int kRight = 262, kLeft = 263, kDown = 264, kUp = 265;
constexpr int kF1 = 290, kF12 = 301;
constexpr int kKp0 = 320, kKp9 = 329;
}  // namespace

std::string keyName(int key) {
    if ((key >= kKey0 && key <= kKey9) || (key >= kKeyA && key <= kKeyZ)) return std::string(1, (char)key);
    switch (key) {
        case kRight: return "RIGHT";
        case kLeft: return "LEFT";
        case kDown: return "DOWN";
        case kUp: return "UP";
        default: break;
    }
    if (key >= kF1 && key <= kF12) return "F" + std::to_string(key - kF1 + 1);
    if (key >= kKp0 && key <= kKp9) return "KP" + std::to_string(key - kKp0);
    return "";
}

int parseKeyName(const std::string& name) {
    std::string n;
    for (char c : name) n += (char)std::toupper((unsigned char)c);
    if (n.size() == 1 && (std::isdigit((unsigned char)n[0]) || (n[0] >= 'A' && n[0] <= 'Z'))) return n[0];
    if (n == "RIGHT") return kRight;
    if (n == "LEFT") return kLeft;
    if (n == "DOWN") return kDown;
    if (n == "UP") return kUp;
    auto num = [&](size_t from) {
        if (n.size() <= from || n.size() > from + 2) return -1;
        int v = 0;
        for (size_t i = from; i < n.size(); ++i) {
            if (!std::isdigit((unsigned char)n[i])) return -1;
            v = v * 10 + (n[i] - '0');
        }
        return v;
    };
    if (n.rfind("KP", 0) == 0) {
        int v = num(2);
        return v >= 0 && v <= 9 ? kKp0 + v : 0;
    }
    if (n[0] == 'F') {
        int v = num(1);
        return v >= 1 && v <= 12 ? kF1 + v - 1 : 0;
    }
    return 0;
}

}  // namespace mech
