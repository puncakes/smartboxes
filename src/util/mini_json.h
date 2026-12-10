#pragma once
#include <string>
#include <functional>
#include <vector>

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
// Parses the flat numeric array named key (e.g. "params": [1, 2.5, -3]).
// Returns an empty vector if the key is missing or the array is malformed.
std::vector<double> parseNumberArray(const std::string& json, const std::string& key);
// Text of the {...} object named key (braces included), or "" if missing.
std::string extractObject(const std::string& json, const std::string& key);
// Escape a string for writing inside double quotes.
std::string escape(const std::string& s);

}  // namespace json
}  // namespace mech
