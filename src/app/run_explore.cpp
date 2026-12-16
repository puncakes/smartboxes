// --explore: a location walked by script, without a window.
#include "app/modes.h"
#include "game/campaign.h"
#include "game/explore.h"
#include "game/progress.h"
#include "game/shop.h"
#include "util/profile.h"
#include <filesystem>
#include <iostream>

namespace mech {

int runExplore(const std::string& file, const std::string& script, const std::string& door, const std::string& storyEffects,
               bool profileStory) {
    TerrainDesign location;
    std::string err;
    if (!location.loadFromFile(file, &err)) {
        std::cerr << "Could not read " << file << ": " << err << "\n";
        return 2;
    }
    StorySave story;  // a scratch story unless the profile's is asked for
    Progress progress;
    if (profileStory) {

        story.open(profile::path("story.json"));
        progress.open(profile::path("progress.json"));
        story.setProgress(&progress);
    }
    story.applyAll(storyEffects);
    // The quests of the campaign the location belongs to (the campaign.json next to it), if any.
    Campaign campaign;
    const bool world = campaign.loadFromFile((std::filesystem::path(file).parent_path() / kCampaignFile).generic_string());
    ExploreSession s;
    s.open(location, std::filesystem::path(file).stem().string(), &story, door, world ? &campaign.quests : nullptr);
    const auto questsDone = [&] {
        for (const std::string& id : s.takeCompletedQuests()) std::cout << "Quest done: " << id << "\n";
    };
    questsDone();
    if (!runExploreScript(s, script, &std::cout, &err)) {
        std::cerr << "--explore-script: " << err << "\n";
        return 2;
    }
    questsDone();
    if (profileStory) {
        for (const std::string& note : installOwned(story, profile::path("robots")).notes) std::cout << "Install: " << note << "\n";
        if (!story.save()) std::cerr << "Could not write " << profile::path("story.json") << "\n";
    }
    std::cout << s.status() << "\n";
    return 0;
}

}  // namespace mech
