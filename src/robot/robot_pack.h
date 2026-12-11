#pragma once
#include <string>
#include <vector>

namespace mech {

// A robot as one file, for sharing: the design file plus every file it refers to (the networks of
// its controllers and skills, networks of test keys / defaults, the linked network and terrain,
// slot course terrains). Unpacking writes them back as "<name>.json" + "<name>_networks/…", which is
// where a design's slot networks live by default, so training the unpacked robot keeps writing there.
//
// File: {"format": "neuralmech-robot-pack", "version": 1, "packName": …, "packDesign": "<design file
// text>", "packFiles": [{"packFile": "main.json", "packText": "<file text>"}]}. Texts are JSON strings
// (not nested objects), so mini_json's first-match key lookups never see the keys inside them. The
// design text's file links are "packfiles/<packFile>".
struct RobotPack {
    struct File {
        std::string name, text;
    };
    std::string name;  // suggested file stem
    std::string designText;
    std::vector<File> files;

    bool loadFromFile(const std::string& path, std::string* err = nullptr);
    bool saveToFile(const std::string& path, std::string* err = nullptr) const;
};

constexpr const char* kRobotPackExt = ".robot.json";

// True if the file says it is a robot pack (cheap: reads its head only).
bool isRobotPack(const std::string& path);
// "dir/my_bot.robot.json" -> "my_bot"
std::string robotPackStem(const std::string& path);

// Packs the design file as it is on disk. `notes`: linked files that are missing (their links are
// left out of the pack).
bool packRobot(const std::string& designFile, RobotPack& out, std::string* err = nullptr,
               std::vector<std::string>* notes = nullptr);
// Writes the pack into `dir` as `name` ("" = the pack's own name), replacing files of that name.
// Returns the design file's path, "" + err when something could not be written or read.
std::string unpackRobot(const RobotPack& pack, const std::string& dir, const std::string& name,
                        std::string* err = nullptr);
// A stem no design in `dir` uses yet: `name`, else name_2, name_3, …
std::string freeRobotName(const std::string& dir, const std::string& name);

}  // namespace mech
