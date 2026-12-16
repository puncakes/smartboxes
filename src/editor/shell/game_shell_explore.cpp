// GameShell, Screen::Explore: the player's character walks a location (game/explore.h).
// The session does everything that matters; this file feeds it the keys, draws the world around the
// character and the HUD (prompt, dialog box, place name), and goes where doors and effects send
// the player.
#include "editor/shell/game_shell.h"
#include "editor/editor.h"
#include "editor/ui/ui_menu_bar.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include "render/character_sprite.h"
#include "game/shop.h"
#include "util/profile.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <filesystem>

namespace mech {

namespace {
constexpr const char* kPlayerSheet = "player";
const Color kShade{0.05, 0.06, 0.08, 0.80};
const Color kGold{1.0, 0.82, 0.22};
const Color kBackdropDim{0.03, 0.04, 0.06, 0.55};

// A location's file: the campaign's levels folder first, then the player's own levels.
std::string locationFile(const std::string& name) {
    if (name.empty() || name.find_first_of("/\\:") != std::string::npos) return "";
    std::error_code ec;
    for (const std::string& dir : {std::string(kCampaignLevelDir), profile::path("levels")}) {
        const std::string file = dir + "/" + name + ".json";
        if (std::filesystem::is_regular_file(file, ec)) return file;
    }
    return "";
}

const char* animName(Avatar::Anim a) {
    switch (a) {
        case Avatar::Anim::Walk: return "walk";
        case Avatar::Anim::Run: return "run";
        case Avatar::Anim::Jump: return "jump";
        case Avatar::Anim::Fall: return "fall";
        default: return "idle";
    }
}

std::string placeTitle(const ExploreSession& s) {
    const std::string& n = s.terrain().name;
    return n.empty() || n == "Flat" ? s.name() : n;
}
}  // namespace

StorySave& GameShell::story() {
    if (!_storyOpen) {
        _story.open(profile::path("story.json"));
        _storyOpen = true;
    }
    _story.setProgress(&progress());
    return _story;
}

std::string GameShell::worldName() const {
    return inWorld() ? placeTitle(_explore) : std::string();
}

bool GameShell::enterLocation(const std::string& name, const std::string& door) {
    const std::string file = locationFile(name);
    TerrainDesign t;
    if (file.empty() || !t.loadFromFile(file)) return false;
    if (!_scanned) scan();
    _playtest = false;
    _explore.open(t, name, &story(), door, &_campaign.quests);
    _camValid = false;
    _halfH = 3.6;
    if (!_story.save()) _ed.showToast("Could not write " + profile::path("story.json"));
    _explore.takeStoryChanged();
    open(Screen::Explore);
    return true;
}

void GameShell::playtestLocation(const TerrainDesign& location, const std::string& name) {
    _playtest = true;
    _scratch = StorySave();  // every playtest starts a new story
    _explore.open(location, name.empty() ? "location" : name, &_scratch, "");
    _camValid = false;
    _halfH = 3.6;
    open(Screen::Explore);
}

void GameShell::backToWorld() {
    if (!_explore.isOpen() || _playtest) return open(Screen::MainMenu);
    if (_ed.testDrive().isAttempt()) _ed.stopSimulation();
    story();  // (wins made meanwhile count)
    _explore.refresh();
    open(Screen::Explore);
    MenuBar::backTo.clear();
}

void GameShell::leaveExplore() {
    if (_playtest) {  // back to the designer, where it was started
        _explore = ExploreSession();
        _playtest = false;
        open(Screen::Workshop);
        return;
    }
    if (_explore.takeStoryChanged()) _story.save();
    open(Screen::MainMenu);
}

// Where a door or an effect sends the player (once the conversation that said so is over).
void GameShell::exploreRequest() {
    const StoryRequest req = _explore.request();
    if (req.kind == StoryRequest::Kind::None || _explore.talking()) return;
    _explore.clearRequest();
    const std::string where = req.arg + (req.door.empty() ? "" : "#" + req.door);
    if (_playtest) {  // a playtest stays in its location and says where it would have gone
        _ed.showToast(req.kind == StoryRequest::Kind::Goto       ? "Leads to the location '" + where + "'"
                      : req.kind == StoryRequest::Kind::Level    ? "Opens the briefing of level '" + req.arg + "'"
                      : req.kind == StoryRequest::Kind::Workshop ? "Opens the robot workshop"
                                                                 : "Opens the shop '" + req.arg + "'");
        return;
    }
    switch (req.kind) {
        case StoryRequest::Kind::Goto:
            if (!enterLocation(req.arg, req.door)) _ed.showToast("This way is closed: there is no location '" + req.arg + "'");
            break;
        case StoryRequest::Kind::Level:
            if (_explore.takeStoryChanged()) _story.save();
            _worldLevel = req.arg;
            if (openBriefing(req.arg))
                _fromWorld = true;
            else
                _ed.showToast("There is no level '" + req.arg + "'");
            break;
        case StoryRequest::Kind::Workshop:
            if (_explore.takeStoryChanged()) _story.save();
            if (_ed.terrainEditor().editMode()) _ed.terrainEditor().toggleEditMode();
            open(Screen::Workshop);
            _fromWorld = true;
            MenuBar::backTo = placeTitle(_explore);
            _ed.showToast("The workshop. File > Back to " + MenuBar::backTo + " when you are done");
            break;
        case StoryRequest::Kind::Shop: _ed.showToast("The shop '" + req.arg + "' is closed"); break;
        case StoryRequest::Kind::None: break;
    }
}

void GameShell::updateExplore() {
    if (!_explore.isOpen()) return open(Screen::MainMenu);
    GLFWwindow* win = _renderer.window();
    const auto down = [&](int key) { return glfwGetKey(win, key) == GLFW_PRESS; };
    ExploreInput in;
    in.walk.move = (down(GLFW_KEY_D) || down(GLFW_KEY_RIGHT) ? 1.0 : 0.0) - (down(GLFW_KEY_A) || down(GLFW_KEY_LEFT) ? 1.0 : 0.0);
    in.walk.run = down(GLFW_KEY_LEFT_SHIFT) || down(GLFW_KEY_RIGHT_SHIFT);
    const bool jumpKey = down(GLFW_KEY_SPACE) || down(GLFW_KEY_W) || down(GLFW_KEY_UP);
    // The key that answered a conversation does not also jump: it has to come up first.
    if (_explore.talking()) _jumpLock = true;
    if (!jumpKey) _jumpLock = false;
    in.walk.jump = jumpKey && !_jumpLock;

    // Real time -> fixed steps (a slow frame catches up, a stall does not run away).
    const double now = glfwGetTime();
    _exploreAcc += std::clamp(now - _exploreLast, 0.0, 0.1);
    _exploreLast = now;
    while (_exploreAcc >= Avatar::kStep) {
        _exploreAcc -= Avatar::kStep;
        in.use = _usePressed;
        in.next = _nextPressed;
        in.choose = _choosePressed;
        _explore.step(in);
        if (_usePressed || _nextPressed || _choosePressed) {  // a press is one step long
            _usePressed = _nextPressed = false;
            _choosePressed = 0;
            _explore.step(ExploreInput{in.walk});
        }
    }
    for (const std::string& id : _explore.takeCompletedQuests()) {
        std::string title = id;
        for (const StoryQuest& q : _campaign.quests)
            if (q.id == id && !q.title.empty()) title = q.title;
        _ed.showToast("Quest done: " + title);
    }
    if (!_playtest && !_explore.talking() && _explore.takeStoryChanged() && !_story.save())
        _ed.showToast("Could not write " + profile::path("story.json"));
    exploreRequest();
}

// What the story owns becomes files: bought robots are unpacked among the player's robots, bought
// skills are added to a robot they fit. A playtest's scratch story installs nothing.
void GameShell::afterPurchase() {
    if (_playtest) return;
    const InstallReport rep = installOwned(_story, profile::path("robots"), _ed.designFileOnDisk());
    for (const std::string& note : rep.notes) _ed.showToast(note);
    // The robot that is open got a skill: load it again (the workshop asks first if it has unsaved changes).
    for (const std::string& file : rep.changed) {
        std::error_code ec;
        if (!_ed.designFileOnDisk().empty() && std::filesystem::equivalent(file, _ed.designFileOnDisk(), ec))
            _ed.requestOpenDesign(file);
    }
    _explore.takeStoryChanged();
    if (!_story.save()) _ed.showToast("Could not write " + profile::path("story.json"));
}

bool GameShell::exploreKey(int key) {
    const bool enter = key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER;
    if (_explore.shopOpen()) {  // a shop takes the keys: Esc leaves it
        if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_E) _explore.closeShop();
        return true;
    }
    if (_questLog && (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_J)) {
        _questLog = false;
        return true;
    }
    if (key == GLFW_KEY_J)
        _questLog = true;
    else if (key == GLFW_KEY_ESCAPE)
        leaveExplore();
    else if (key == GLFW_KEY_E)
        _usePressed = true;
    else if (enter || key == GLFW_KEY_SPACE) {
        if (_explore.talking()) _nextPressed = true;
    } else if (key >= GLFW_KEY_1 && key <= GLFW_KEY_4)
        _choosePressed = key - GLFW_KEY_1 + 1;
    else if (key >= GLFW_KEY_KP_1 && key <= GLFW_KEY_KP_4)
        _choosePressed = key - GLFW_KEY_KP_1 + 1;
    return true;
}

// ---------------------------------------------------------------------------
// World pass
// ---------------------------------------------------------------------------

void GameShell::renderExploreWorld() {
    if (!_explore.isOpen()) return;
    const UIRect w = window();
    const Avatar& av = _explore.avatar();
    const TerrainDesign& t = _explore.terrain();
    double halfH = _halfH;
    // The character a little below the middle, the view leading the way it faces.
    const Vec2 want = av.pos + Vec2(av.facing * 0.9, halfH * 0.42);
    _cam = _camValid ? _cam + (want - _cam) * 0.10 : want;
    _camValid = true;
    double cx = _cam.x, cy = _cam.y;
    const StoryState now = _explore.storyNow();
    if (now.camera) {  // an event's camera move
        cx += (now.camPos.x - cx) * now.camBlend;
        cy += (now.camPos.y - cy) * now.camBlend;
        if (now.camZoom > 0.0) halfH += (now.camZoom - halfH) * now.camBlend;
    }
    const double halfW = halfH * (w.w / std::max(1.0, w.h));
    double minX, maxX;  // the view stops at the ends of the world
    if (!now.camera && t.walkRangeX(minX, maxX) && maxX - minX > 2.0 * halfW)
        cx = std::clamp(cx, minX + halfW, maxX - halfW);

    Renderer::StoryView sv;
    sv.clock = _explore.time();
    sv.answered = true;
    sv.watch = true;
    sv.watchX = av.pos.x;
    const TalkNode* line = _explore.talking() ? _explore.talk().line() : nullptr;
    if (line && line->speaker > 0) sv.speaker = _explore.progress().level().npcIndex(line->speaker);
    _renderer.storyView = sv;

    WorldExtras extras;
    extras.progress = &_explore.progress();
    extras.courseMarkers = false;
    extras.actors = [&]() {
        // What [E] would use: a marker over it.
        const ExploreSession::Usable& u = _explore.usable();
        if (u.kind != LevelAction::Target::None && !_explore.talking()) {
            const double bob = 0.06 * std::sin(_explore.time() * 5.0);
            const Vec2 p(u.pos.x, u.pos.y + 0.38 + bob);
            _renderer.drawBox(p, M_PI * 0.25, 0.20, 0.20, Color{0.10, 0.11, 0.14, 0.9});
            _renderer.drawBox(p, M_PI * 0.25, 0.13, 0.13, Color{1.0, 0.86, 0.30, 1.0});
        }
        const bool speaks = line && line->speaker == kTalkPlayer;
        if (const CharacterSheet* sheet = findCharacter(kPlayerSheet)) {
            _renderer.drawCharacter(*sheet, speaks ? "talk" : animName(av.anim), speaks ? _explore.time() : av.animTime,
                                    av.pos, av.facing, Avatar::kHeight / kNpcStandardHeight, Color{1.0, 1.0, 1.0, 1.0});
        } else {  // no sheet: a plain figure
            const Color body{0.30, 0.55, 0.85, 1.0};
            _renderer.drawCapsule(av.pos + Vec2(0.0, 0.62), M_PI * 0.5, 0.9, 0.36, body);
            _renderer.drawCircle(av.pos + Vec2(0.0, 1.40), 0.2, body);
            _renderer.drawCircle(av.pos + Vec2(av.facing * 0.09, 1.42), 0.04, Color{0.1, 0.1, 0.12, 1.0});
        }
    };
    _ed.preview().drawWorldView(t, nullptr, 0, false, w, cx - halfW, cx + halfW, cy - halfH, cy + halfH, &_view, &extras);
    _renderer.storyView = Renderer::StoryView();
}

// ---------------------------------------------------------------------------
// UI pass
// ---------------------------------------------------------------------------

void GameShell::drawExplore() {
    if (!_explore.isOpen()) return;
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const double fs = lm.fontBody(), fsS = lm.fontSmall(), fsT = lm.fontTiny(), m = lm.wPct(14);
    const Color shade = kShade;

    // Where the player is, and what they have.
    {
        const std::string place = placeTitle(_explore);
        const std::string credits = "Credits: " + std::to_string(_explore.story().credits());
        const double fsP = lm.fontTitle() * 1.3;
        const double bw = std::max(measureText(place, fsP), measureText(credits, fsS)) + 24.0, bh = 7.0 * fsP + 7.0 * fsS + 26.0;
        const UIRect box{m, w.h - m - bh, bw, bh};
        drawUIRect(_renderer, box, shade);
        drawText(_renderer, box.x + 12.0, box.y + bh - 10.0 - 7.0 * fsP, fsP, place, Theme::TitleText);
        drawText(_renderer, box.x + 12.0, box.y + 8.0, fsS, credits, kGold);
        if (_playtest) {
            const std::string note = "Playtest: a scratch story, nothing is saved";
            drawText(_renderer, box.x + bw + 12.0, box.y + bh - 10.0 - 7.0 * fsS, fsS, note, Theme::CaptionText);
        }
    }
    if (!_explore.shopOpen() && !_questLog)
    button("leaveExplore", _playtest ? "Back to the Designer  (Esc)" : "Menu  (Esc)",
           UIRect{w.w - m - lm.wPct(_playtest ? 230 : 110), w.h - m - lm.hPct(30), lm.wPct(_playtest ? 230 : 110), lm.hPct(30)},
           _playtest ? "End the playtest and go back to the level designer."
                     : "Back to the main menu. The story is saved: Continue Story brings you back to this place.");

    // The dialog box: a conversation (the player answers), else a line an event shows.
    const TalkNode* line = _explore.talking() ? _explore.talk().line() : nullptr;
    const StoryState now = _explore.storyNow();
    const bool shown = !line && now.line && !now.lineOfTalk;
    if (line || shown) {
        std::string who, text;
        if (line) {
            who = _explore.speakerName(line->speaker);
            text = line->text;
        } else {
            const auto& npcs = _explore.progress().level().npcs;
            if (now.speaker >= 0 && now.speaker < (int)npcs.size()) who = npcs[now.speaker].name;
            text = now.lineText;
        }
        const std::vector<int> replies = line ? _explore.talk().choices() : std::vector<int>();
        const double bw = std::min(w.w - 2.0 * m, lm.wPct(760)), pad = 14.0, lineH = 7.0 * fs + 6.0;
        const std::vector<std::string> wrapped = ui::wrapText(text, fs, bw - 2.0 * pad);
        const double replyH = lm.hPct(30), replyGap = 6.0;
        const double bh = pad * 2.0 + (who.empty() ? 0.0 : 7.0 * fsS + 10.0) + lineH * std::max<size_t>(1, wrapped.size()) +
                          (replies.empty() ? 7.0 * fsT + 10.0 : replies.size() * (replyH + replyGap) + 6.0);
        const UIRect box{(w.w - bw) * 0.5, lm.hPct(54), bw, bh};
        drawUIRect(_renderer, box, Theme::DialogBg.withAlpha(0.96));
        drawUIRectOutline(_renderer, box, Theme::DialogBorder);
        double y = box.y + bh - pad;
        if (!who.empty()) {
            y -= 7.0 * fsS;
            drawText(_renderer, box.x + pad, y, fsS, who, who == "You" ? Color{0.55, 0.80, 1.0} : kGold);
            y -= 10.0;
        }
        for (const std::string& l : wrapped) {
            y -= 7.0 * fs;
            drawText(_renderer, box.x + pad, y, fs, l, Theme::TitleText);
            y -= 6.0;
        }
        if (!replies.empty()) {
            y -= 6.0;
            for (size_t k = 0; k < replies.size(); ++k) {
                y -= replyH;
                button("reply:" + std::to_string(k + 1), std::to_string(k + 1) + ".  " + line->choices[replies[k]].text,
                       UIRect{box.x + pad, y, bw - 2.0 * pad, replyH}, "Answer this (or press " + std::to_string(k + 1) + ").");
                y -= replyGap;
            }
        } else if (line) {
            const std::string hint = "Enter / Space: go on";
            drawText(_renderer, box.x + bw - pad - measureText(hint, fsT), box.y + 8.0, fsT, hint, Theme::HintText);
        }
    } else if (!_explore.usable().prompt.empty() && !_explore.shopOpen() && !_questLog) {
        // What [E] does here.
        std::string prompt = _explore.usable().prompt;
        // (The session knows a door's location by its file; the shell knows what the place is called.)
        if (prompt.rfind("Go to ", 0) == 0 && !placeName(prompt.substr(6)).empty()) prompt = "Go to " + placeName(prompt.substr(6));
        const std::string text = "[E]  " + prompt;
        const double bw = measureText(text, fs) + 28.0, bh = 7.0 * fs + 16.0;
        const UIRect box{(w.w - bw) * 0.5, lm.hPct(64), bw, bh};
        drawUIRect(_renderer, box, shade);
        drawUIRectOutline(_renderer, box, kGold.withAlpha(0.7));
        drawText(_renderer, box.x + 14.0, box.y + 8.0, fs, text, Theme::TitleText);
    }

    const std::string keys = "A / D: walk     Shift: run     Space: jump     E: use / talk     J: quests     Wheel: zoom";
    drawText(_renderer, m, lm.hPct(14), fsT, ui::fitText(keys, fsT, w.w - 2.0 * m), Theme::HintText);
    drawQuests();
    if (_explore.shopOpen()) drawShop();
}

// The quests that are on (top right), and the whole log while [J] has it open.
void GameShell::drawQuests() {
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const double fs = lm.fontBody(), fsS = lm.fontSmall(), fsT = lm.fontTiny(), m = lm.wPct(14);
    const StorySave& st = _explore.story();
    const auto title = [&](const std::string& id) {
        const StoryQuest* q = _campaign.findQuest(id);
        return q && !q->title.empty() ? q->title : id;
    };
    if (!_questLog) {
        if (st.activeQuests().empty()) return;
        const double bw = lm.wPct(250), rowH = 7.0 * fsS + 7.0;
        const size_t n = std::min<size_t>(4, st.activeQuests().size());
        const double bh = 7.0 * fsT + 16.0 + rowH * n;
        const UIRect box{w.w - m - bw, w.h - m - lm.hPct(30) - 10.0 - bh, bw, bh};
        drawUIRect(_renderer, box, kShade);
        drawText(_renderer, box.x + 10.0, box.y + bh - 8.0 - 7.0 * fsT, fsT, "QUESTS  (J)", Theme::CaptionText);
        double y = box.y + bh - 16.0 - 7.0 * fsT;
        for (size_t i = 0; i < n; ++i) {
            y -= rowH;
            drawText(_renderer, box.x + 10.0, y + 3.0, fsS, ui::fitText("- " + title(st.activeQuests()[i]), fsS, bw - 20.0), Theme::TitleText);
        }
        return;
    }
    const double bw = std::min(w.w - 2.0 * m, lm.wPct(620)), pad = 16.0;
    const UIRect box{(w.w - bw) * 0.5, w.h * 0.16, bw, w.h * 0.68};
    drawUIRect(_renderer, box, Theme::DialogBg.withAlpha(0.97));
    drawUIRectOutline(_renderer, box, Theme::DialogBorder);
    const double fsH = lm.fontTitle() * 1.3;
    double y = box.y + box.h - pad - 7.0 * fsH;
    drawText(_renderer, box.x + pad, y, fsH, "Quests", Theme::TitleText);
    button("questLog", "Close  (J)", UIRect{box.x + bw - pad - lm.wPct(110), y - 4.0, lm.wPct(110), lm.hPct(28)}, "Close the quest log.");
    y -= 14.0;
    const double floor = box.y + pad;
    if (st.activeQuests().empty() && st.doneQuests().empty()) {
        y -= 7.0 * fs + 8.0;
        drawText(_renderer, box.x + pad, y, fs, "Nothing yet. Talk to people: they have work for a robot builder.", Theme::CaptionText);
    }
    for (const std::string& id : st.activeQuests()) {
        if (y - 7.0 * fs - 10.0 < floor) break;
        y -= 7.0 * fs + 10.0;
        drawText(_renderer, box.x + pad, y, fs, ui::fitText(title(id), fs, bw - 2.0 * pad), kGold);
        const StoryQuest* q = _campaign.findQuest(id);
        for (const std::string& l : ui::wrapText(q ? q->text : "", fsS, bw - 2.0 * pad - 12.0)) {
            if (y - 7.0 * fsS - 5.0 < floor) break;
            y -= 7.0 * fsS + 5.0;
            drawText(_renderer, box.x + pad + 12.0, y, fsS, l, Theme::TitleText);
        }
    }
    for (const std::string& id : st.doneQuests()) {
        if (y - 7.0 * fsS - 9.0 < floor) break;
        y -= 7.0 * fsS + 9.0;
        drawText(_renderer, box.x + pad, y, fsS, ui::fitText("Done: " + title(id), fsS, bw - 2.0 * pad), Theme::CaptionText);
    }
}

// The open shop: its stock with prices, what is owned, and a Buy button per row.
void GameShell::drawShop() {
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const double fs = lm.fontBody(), fsT = lm.fontTiny(), m = lm.wPct(14), pad = 16.0;
    const LevelShop* shop = _explore.shop();
    const auto& offers = _explore.offers();
    drawUIRect(_renderer, w, kBackdropDim);
    const double rowH = 7.0 * fs + 7.0 * fsT + 32.0, fsH = lm.fontTitle() * 1.3;
    const double bw = std::min(w.w - 2.0 * m, lm.wPct(680));
    const double bh = std::min(w.h - 2.0 * m, pad * 2.0 + 7.0 * fsH + 16.0 + rowH * std::max<size_t>(1, offers.size()) + lm.hPct(30) + 12.0);
    const UIRect box{(w.w - bw) * 0.5, (w.h - bh) * 0.5, bw, bh};
    drawUIRect(_renderer, box, Theme::DialogBg.withAlpha(0.98));
    drawUIRectOutline(_renderer, box, Theme::DialogBorder);
    double y = box.y + bh - pad - 7.0 * fsH;
    drawText(_renderer, box.x + pad, y, fsH, ui::fitText(shop->name.empty() ? shop->id : shop->name, fsH, bw * 0.6), Theme::TitleText);
    const std::string credits = "Credits: " + std::to_string(_explore.story().credits());
    drawText(_renderer, box.x + bw - pad - measureText(credits, fs), y + 2.0, fs, credits, kGold);
    y -= 16.0;
    const double btnW = lm.wPct(96), btnH = lm.hPct(28), floor = box.y + pad + lm.hPct(30) + 8.0;
    if (offers.empty()) drawText(_renderer, box.x + pad, y - 7.0 * fs - 8.0, fs, "Nothing for sale today.", Theme::CaptionText);
    for (size_t k = 0; k < offers.size(); ++k) {
        if (y - rowH < floor) break;
        y -= rowH;
        const ShopOffer& o = offers[k];
        const UIRect row{box.x + pad, y, bw - 2.0 * pad, rowH - 6.0};
        drawUIRect(_renderer, row, Theme::PanelBg2);
        const bool bad = !o.problem.empty();
        drawText(_renderer, row.x + 10.0, row.y + row.h - 8.0 - 7.0 * fs, fs, ui::fitText(o.label, fs, row.w - btnW - 130.0),
                 bad ? Theme::CaptionText : Theme::TitleText);
        drawText(_renderer, row.x + 10.0, row.y + 7.0, fsT, ui::fitText(bad ? "Not for sale: " + o.problem : o.about, fsT, row.w - btnW - 40.0),
                 Theme::CaptionText);
        const std::string price = std::to_string(o.price);
        if (!bad) drawText(_renderer, row.x + row.w - btnW - 22.0 - measureText(price, fs), row.y + row.h - 8.0 - 7.0 * fs, fs, price, kGold);
        const UIRect b{row.x + row.w - btnW - 8.0, row.y + (row.h - btnH) * 0.5, btnW, btnH};
        if (o.owned)
            drawText(_renderer, b.x + (btnW - measureText("Owned", fs)) * 0.5, b.y + (btnH - 7.0 * fs) * 0.5, fs, "Owned", Color{0.45, 0.85, 0.55});
        else if (!bad)
            button("buy:" + std::to_string(k), "Buy", b,
                   _explore.story().credits() >= o.price
                       ? "Buy it for " + price + " credits."
                       : "It costs " + price + " credits: you have " + std::to_string(_explore.story().credits()) +
                             ". Levels pay credits for a first win and for each new star; quests pay too.",
                   true, _explore.story().credits() >= o.price);
    }
    button("shopClose", "Leave  (Esc)", UIRect{box.x + bw - pad - lm.wPct(130), box.y + pad, lm.wPct(130), lm.hPct(30)},
           "Leave the shop.");
    if (_playtest)
        drawText(_renderer, box.x + pad, box.y + pad + 6.0, fsT, "Playtest: a scratch story, nothing is installed", Theme::CaptionText);
}

}  // namespace mech
