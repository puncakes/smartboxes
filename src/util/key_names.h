#pragma once
// Names of the keys a test-drive hotkey may use ("1", "Q", "LEFT", "F3",
// "KP5"). Codes are GLFW key codes, kept here without including GLFW so the
// design JSON can use them.

#include <string>

namespace mech {

// "" for a key that cannot be bound.
std::string keyName(int key);
// 0 for an unknown name (case-insensitive).
int parseKeyName(const std::string& name);
// Digits, letters, arrows, F1-F12 and the keypad digits.
inline bool bindableKey(int key) {
    return !keyName(key).empty();
}

}  // namespace mech
