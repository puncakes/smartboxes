#pragma once
#include <string>
#include <functional>

namespace mech {
namespace json {

// Minimal helpers for the flat, hand-written JSON files used by the project.
// Not a general parser: finds the first occurrence of "key" in obj.
std::string extractValue(const std::string& obj, const std::string& key);
double toDouble(const std::string& s, double def = 0);
int toInt(const std::string& s, int def = 0);
// Calls cb with the text of each {...} object inside the array named key.
void forEachArrayObject(const std::string& json, const std::string& key,
                        const std::function<void(const std::string&)>& cb);
// Escape a string for writing inside double quotes.
std::string escape(const std::string& s);

} // namespace json
} // namespace mech
