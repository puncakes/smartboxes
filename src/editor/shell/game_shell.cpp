// Game shell: main menu, level select, level briefing and the attempt screen (see game_shell.h).
#include "editor/shell/game_shell.h"
#include "robot/part_catalog.h"
#include "terrain/level_check.h"
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include "util/key_names.h"
#include "util/profile.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {
const Color kGold{1.0, 0.82, 0.22};
const Color kBackdrop{0.05, 0.06, 0.08};

std::string seconds(double s) {
    return formatFixed(s, s < 100.0 ? 2 : 1) + " s";
}
}  // namespace

// ---------------------------------------------------------------------------
// Screens and state
// ---------------------------------------------------------------------------

void GameShell::scan() {
    _levels = scanLevels(kCampaignLevelDir, profile::path("levels"));
    _scanned = true;
}

const Progress& GameShell::progress() {
    if (!_progressOpen) {
        _progress.open(profile::path("progress.json"));
        _progressOpen = true;
    }
    return _progress;
}

const LevelEntry* GameShell::level() const {
    return _level >= 0 && _level < (int)_levels.size() ? &_levels[_level] : nullptr;
}

UIRect GameShell::window() const {
    return UIRect{0.0, 0.0, (double)_ed.windowWidth(), (double)_ed.windowHeight()};
}

void GameShell::open(Screen s) {
    if (_screen == Screen::Play && s != Screen::Play && _ed.testDrive().isAttempt()) _ed.stopSimulation();
    if (s == Screen::Levels || !_scanned) {
        const std::string keep = level() ? level()->id : std::string();
        scan();
        _level = -1;
        for (size_t i = 0; i < _levels.size(); ++i)
            if (_levels[i].id == keep) _level = (int)i;
    }
    if ((s == Screen::Briefing || s == Screen::Play) && !level()) s = Screen::Levels;
    _screen = s;
    _hoverId.clear();
    progress();
}

bool GameShell::openBriefing(const std::string& levelId) {
    if (!_scanned) scan();
    for (size_t i = 0; i < _levels.size(); ++i)
        if (_levels[i].id == levelId) {
            _level = (int)i;
            open(Screen::Briefing);
            return true;
        }
    return false;
}

void GameShell::play() {
    const LevelEntry* lv = level();
    if (!lv) return;
    _ed.slots().backToDesign();
    if (_simRunner.isRunning() && !_ed.testDrive().isDriving()) {
        _ed.showToast("A run is going in the workshop: stop it before attempting a level");
        return;
    }
    _ed.testDrive().start(true, &lv->terrain);
    if (!_ed.testDrive().isAttempt()) return;  // could not start: the toast says why
    _screen = Screen::Play;
    _camValid = false;
    _recorded = _newBest = false;
}

void GameShell::update() {
    if (_screen != Screen::Play) return;
    if (!_ed.testDrive().isAttempt()) {  // the run ended some other way
        _screen = Screen::Briefing;
        return;
    }
    const AttemptResult& res = _simRunner.attemptResult();
    if (!res.finished) {
        _recorded = _newBest = false;
        return;
    }
    if (_recorded) return;
    _recorded = true;
    if (const LevelEntry* lv = level()) {
        progress();
        _newBest = _progress.record(lv->id, res);
        if (!_progress.save()) _ed.showToast("Could not write " + _progress.file());
    }
}

void GameShell::saveUserLevel(const TerrainDesign& terrain) {
    if (terrain.level.requiredCount() == 0) {
        _ed.showToast("Not a level yet: add an objective in the Terrain tab's Level section");
        return;
    }
    profile::path("levels/level.json", true);  // makes the folder
    const std::string path = userLevelPath(profile::path("levels"), terrain.name);
    std::string err;
    if (!terrain.saveToFile(path, &err)) {
        _ed.showToast("Could not save the level: " + err);
        return;
    }
    _scanned = false;
    _ed.showToast(levelVerified(terrain) ? "Saved to My Levels (verified by your win): " + path
                                         : "Saved to My Levels, not verified yet (win a playtest: F5): " + path);
}

void GameShell::quit() {
    _ed.requestQuit();
    // Unsaved workshop changes: the prompt is the workshop's.
    if (_uiManager.isConfirmVisible()) open(Screen::Workshop);
}

void GameShell::debugOpen(const std::string& spec) {
    if (spec == "menu") return open(Screen::MainMenu);
    if (spec == "levels") return open(Screen::Levels);
    const size_t colon = spec.find(':');
    const std::string what = spec.substr(0, colon), arg = colon == std::string::npos ? "" : spec.substr(colon + 1);
    if (what != "brief" && what != "play") return;
    if (!_scanned) scan();
    // A level id ("campaign/01_first_steps") or its number in the list (1 = first).
    if (!openBriefing(arg)) {
        const int n = std::atoi(arg.c_str());
        if (n < 1 || n > (int)_levels.size()) return open(Screen::Levels);
        _level = n - 1;
        open(Screen::Briefing);
    }
    if (what == "play") play();
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

void GameShell::click(const std::string& id) {
    if (id == "play")
        open(Screen::Levels);
    else if (id == "workshop")
        open(Screen::Workshop);
    else if (id == "quit")
        quit();
    else if (id == "menu")
        open(Screen::MainMenu);
    else if (id == "levels")
        open(Screen::Levels);
    else if (id == "briefing")
        open(Screen::Briefing);
    else if (id == "attempt")
        play();
    else if (id == "edit") {
        if (const LevelEntry* lv = level()) {
            if (_ed.testDrive().isAttempt()) _ed.stopSimulation();
            _ed.terrainEditor().editLevel(lv->terrain);
            open(Screen::Workshop);
        }
    }
    else if (id == "retry")
        _ed.resetSimulation();
    else if (id == "scrollUp")
        _scroll = std::max(0, _scroll - 1);
    else if (id == "scrollDown")
        ++_scroll;  // clamped when the list is drawn
    else if (id == "next") {
        if (_level + 1 < (int)_levels.size()) {
            ++_level;
            open(Screen::Briefing);
        }
    } else if (id.rfind("level:", 0) == 0) {
        _level = std::atoi(id.c_str() + 6);
        open(Screen::Briefing);
    } else if (id.rfind("assist:", 0) == 0) {
        _ed.testDrive().action("testAssist:" + id.substr(7));  // air strikes arm for the next click
    }
}

bool GameShell::onMouseButton(int button, int action, double ux, double uy) {
    if (!active()) return false;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return true;
    for (const Button& b : _buttons)
        if (b.enabled && b.r.contains(ux, uy)) {
            const std::string id = b.id;  // click() may rebuild the list
            click(id);
            return true;
        }
    // The course itself: a waypoint, while the level has some left.
    if (_screen == Screen::Play) _ed.testDrive().canvasClick(_view.toWorld(window(), ux, uy));
    return true;
}

bool GameShell::onKey(int key, int action) {
    if (!active()) return false;
    if (action != GLFW_PRESS) return true;
    const bool enter = key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER;
    switch (_screen) {
        case Screen::MainMenu:
            if (enter) open(Screen::Levels);
            break;
        case Screen::Levels:
            if (key == GLFW_KEY_ESCAPE) open(Screen::MainMenu);
            break;
        case Screen::Briefing:
            if (key == GLFW_KEY_ESCAPE) open(Screen::Levels);
            if (enter) play();
            break;
        case Screen::Play:
            if (key == GLFW_KEY_ESCAPE)
                open(Screen::Briefing);
            else if (key == GLFW_KEY_R)
                _ed.resetSimulation();
            else
                _ed.testDrive().onKey(key, action);  // piloted levels: the robot's test keys
            break;
        case Screen::Workshop: break;
    }
    return true;
}

bool GameShell::onScroll(double yoff) {
    if (!active()) return false;
    if (_screen == Screen::Levels)
        _scroll = std::max(0, _scroll + (yoff > 0 ? -1 : 1));
    else if (_screen == Screen::Play)
        _halfH = std::clamp(_halfH * (yoff > 0 ? 0.9 : 1.1), 2.0, 9.0);
    return true;
}

// ---------------------------------------------------------------------------
// World pass
// ---------------------------------------------------------------------------

UIRect GameShell::briefingPreviewRect() const {
    const UIRect w = window();
    const double m = w.w * 0.03;
    return UIRect{m, w.h * 0.40, w.w * 0.60 - m, w.h * 0.42};
}

void GameShell::renderWorld() {
    const UIRect w = window();
    if (_screen == Screen::MainMenu) {
        // The workshop's course around its spawn point, dimmed by the UI pass.
        const TerrainDesign& t = _ed.terrain();
        const double halfH = 4.2, halfW = halfH * w.w / std::max(1.0, w.h);
        const double cx = t.spawnX + 2.0, cy = t.heightAt(t.spawnX) + 2.4;
        _ed.preview().drawWorldView(t, nullptr, 0, false, w, cx - halfW, cx + halfW, cy - halfH, cy + halfH);
    } else if (_screen == Screen::Briefing && level()) {
        // The whole level, fitted to the preview's width.
        const TerrainDesign& t = level()->terrain;
        const UIRect r = briefingPreviewRect();
        double x0 = 0.0, x1 = 0.0;
        t.extentX(x0, x1);
        const double halfW = std::max(4.0, 0.5 * (x1 - x0) + 0.5), halfH = halfW * r.h / std::max(1.0, r.w);
        const double cx = 0.5 * (x0 + x1), cy = t.heightAt(t.spawnX) + halfH * 0.45;
        _ed.preview().drawWorldView(t, nullptr, 0, false, r, cx - halfW, cx + halfW, cy - halfH, cy + halfH);
    } else if (_screen == Screen::Play) {
        _ed.preview().drawRunView(_simRunner, _ed.liveLeader(), false, w, _cam, _camValid, _halfH, &_view);
    }
}

// ---------------------------------------------------------------------------
// UI pass
// ---------------------------------------------------------------------------

bool GameShell::button(const std::string& id, const std::string& label, const UIRect& r, const std::string& help,
                       bool enabled, bool accent) {
    const auto lm = _uiManager.layout();
    const auto m = ui::mousePos(_renderer, lm.winH);
    const bool hover = enabled && r.contains(m.x, m.y);
    Color bg = !enabled ? Theme::PanelBg2 : hover ? Theme::BtnHover : Theme::BtnBg;
    if (enabled && accent) bg = hover ? Color{0.26, 0.58, 0.40} : Theme::BtnActive;
    drawUIRect(_renderer, r, bg);
    drawUIRectOutline(_renderer, r, hover ? Theme::FieldActiveBorder : Theme::BtnBorder);
    if (!label.empty()) {
        const double fs = lm.fontBody();
        const std::string text = ui::fitText(label, fs, r.w - 8.0);
        drawText(_renderer, r.x + (r.w - measureText(text, fs)) * 0.5, r.y + (r.h - 7.0 * fs) * 0.5, fs, text,
                 enabled ? Theme::TitleText : Theme::HintText);
    }
    _buttons.push_back(Button{id, label, help, r, enabled});
    return hover;
}

void GameShell::drawStars(double x, double yMid, double radius, int stars) {
    for (int i = 0; i < 3; ++i) ui::drawStar(_renderer, Vec2(x + radius + i * 2.6 * radius, yMid), radius, i < stars, kGold);
}

void GameShell::drawTitle(const std::string& text, const std::string& sub) {
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const double fs = lm.fontTitle() * 1.9, m = w.w * 0.03;
    drawText(_renderer, m, w.h - m - 7.0 * fs, fs, ui::fitText(text, fs, w.w - 2.0 * m), Theme::TitleText);
    if (!sub.empty())
        drawText(_renderer, m, w.h - m - 7.0 * fs - 12.0 * lm.fontBody(), lm.fontBody(), sub, Theme::CaptionText);
}

void GameShell::drawToast() {
    const std::string t = _ed.toast();
    if (t.empty()) return;
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const double fs = lm.fontSmall(), tw = std::min(measureText(t, fs), w.w - 40.0), bw = tw + 20.0, bh = 7.0 * fs + 12.0;
    const double x = (w.w - bw) * 0.5, y = lm.hPct(58);
    drawUIRect(_renderer, x, y, bw, bh, Theme::DialogBg.withAlpha(0.95));
    drawUIRectOutline(_renderer, x, y, bw, bh, Theme::DialogBorder);
    drawText(_renderer, x + 10.0, y + 6.0, fs, ui::fitText(t, fs, tw), Theme::TitleText);
}

void GameShell::renderUi() {
    _buttons.clear();
    switch (_screen) {
        case Screen::MainMenu: drawMainMenu(); break;
        case Screen::Levels: drawLevels(); break;
        case Screen::Briefing: drawBriefing(); break;
        case Screen::Play: drawPlay(); break;
        case Screen::Workshop: return;
    }
    drawToast();

    // Tooltip of the button under the mouse, once it has rested there.
    const auto lm = _uiManager.layout();
    const auto m = ui::mousePos(_renderer, lm.winH);
    const Button* over = nullptr;
    for (const Button& b : _buttons)
        if (b.r.contains(m.x, m.y)) over = &b;
    const std::string id = over ? over->id : std::string();
    if (id != _hoverId) {
        _hoverId = id;
        _hoverStart = glfwGetTime();
    }
    if (over && !over->help.empty() && glfwGetTime() - _hoverStart > 0.5)
        ui::drawTooltip(_renderer, m.x, m.y, lm.winW, lm.winH, over->help, lm.fontTiny(), lm.uiScale);
}

void GameShell::drawMainMenu() {
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    drawUIRect(_renderer, w, kBackdrop.withAlpha(0.62));

    const double fsTitle = std::max(3.0, lm.fontTitle() * 3.2), fs = lm.fontBody();
    const std::string title = "NEURALMECH", tag = "Design a robot.  Train it.  See if it learned.";
    double y = w.h * 0.72;
    drawText(_renderer, (w.w - measureText(title, fsTitle)) * 0.5, y, fsTitle, title, Theme::TitleText);
    y -= 16.0 * fs;
    drawText(_renderer, (w.w - measureText(tag, fs)) * 0.5, y, fs, tag, Theme::CaptionText);

    const double bw = lm.wPct(240), bh = lm.hPct(40), gap = lm.hPct(14), x = (w.w - bw) * 0.5;
    y = w.h * 0.50;
    button("play", "Play levels", UIRect{x, y, bw, bh},
           "Pick a level and attempt it with the robot that is open in the workshop. Levels are the exam: robots "
           "are trained in the workshop, on courses of your own.",
           true, true);
    y -= bh + gap;
    button("workshop", "Workshop", UIRect{x, y, bw, bh},
           "Build robots, set up training courses and train their networks. File > Main Menu comes back here.");
    y -= bh + gap;
    button("quit", "Quit", UIRect{x, y, bw, bh}, "Close the game (asks first if the workshop has unsaved changes).");

    progress();
    const std::string foot = "Robot: " + _ed.displayFilename() + "     Stars: " + std::to_string(_progress.totalStars()) +
                             "     Profile: " + profile::dir();
    const double fsT = lm.fontTiny();
    drawText(_renderer, lm.wPct(16), lm.hPct(14), fsT, ui::fitTextLeft(foot, fsT, w.w - lm.wPct(32)), Theme::HintText);
}

void GameShell::drawLevels() {
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    drawUIRect(_renderer, w, kBackdrop);
    progress();
    drawTitle("Levels", std::to_string(_progress.totalStars()) + " of " + std::to_string(3 * (int)_levels.size()) +
                            " stars");

    // One flat list: a heading row before the first campaign level and the first level of the player's own.
    struct Row {
        int level;  // -1: heading
        std::string text;
    };
    std::vector<Row> rows;
    for (size_t i = 0; i < _levels.size(); ++i) {
        if (i == 0 || _levels[i].campaign != _levels[i - 1].campaign)
            rows.push_back(Row{-1, _levels[i].campaign ? "Campaign" : "My levels"});
        rows.push_back(Row{(int)i, _levels[i].terrain.name});
    }

    const double m = w.w * 0.03, rowH = lm.hPct(34), gap = lm.hPct(5);
    const double top = w.h - m - lm.hPct(80), bottom = lm.hPct(70);
    const int fit = std::max(1, (int)((top - bottom) / (rowH + gap)));
    _scroll = std::clamp(_scroll, 0, std::max(0, (int)rows.size() - fit));
    const double listW = std::min(w.w - 2.0 * m, lm.wPct(760)), x = m;
    const double fs = lm.fontBody(), fsS = lm.fontSmall();

    if (rows.empty()) {
        drawText(_renderer, x, top - rowH, fs, std::string("No levels found in ") + kCampaignLevelDir + "/ or " +
                                                   profile::path("levels"),
                 Theme::HintText);
    }
    double y = top;
    int number = 0;
    for (int i = 0; i < (int)rows.size(); ++i) {
        if (rows[i].level >= 0) ++number;
        if (i < _scroll || i >= _scroll + fit) continue;
        y -= rowH + gap;
        const UIRect r{x, y, listW, rowH};
        if (rows[i].level < 0) {
            drawText(_renderer, x, y + (rowH - 7.0 * fsS) * 0.3, fsS, rows[i].text, Theme::SubheadText);
            drawUILine(_renderer, x, y, x + listW, y, Theme::Divider);
            continue;
        }
        const LevelEntry& lv = _levels[rows[i].level];
        const LevelRecord* rec = _progress.find(lv.id);
        button("level:" + std::to_string(rows[i].level), "", r,
               lv.terrain.level.brief.empty() ? "Open this level's briefing." : lv.terrain.level.brief);
        const double ty = y + (rowH - 7.0 * fs) * 0.5;
        const std::string name = std::to_string(number) + ".  " + lv.terrain.name;
        drawText(_renderer, x + lm.wPct(12), ty, fs, ui::fitText(name, fs, listW * 0.5), Theme::TitleText);
        // Control mode, best time, stars: right-aligned columns.
        const double starR = rowH * 0.24, starsX = x + listW - lm.wPct(12) - 3.0 * 2.6 * starR;
        drawStars(starsX, y + rowH * 0.5, starR, rec ? rec->stars : 0);
        const std::string best = rec && rec->wins > 0 ? seconds(rec->bestTime)
                                 : rec                ? std::to_string(rec->attempts) + " tries"
                                                      : "not tried";
        drawText(_renderer, starsX - lm.wPct(16) - measureText(best, fsS), ty, fsS, best,
                 rec && rec->wins > 0 ? Theme::LabelText : Theme::HintText);
        // A level of the player's own also says whether its author has won it as it is.
        drawText(_renderer, x + listW * 0.55, ty, fsS,
                 std::string(levelControlName(lv.terrain.level.control)) +
                     (lv.campaign ? "" : lv.verified ? ", verified" : ", not verified"),
                 Theme::CaptionText);
    }

    const double bw = lm.wPct(130), bh = lm.hPct(32);
    button("menu", "Back  (Esc)", UIRect{m, lm.hPct(22), bw, bh}, "Back to the main menu.");
    if ((int)rows.size() > fit) {
        button("scrollUp", "Up", UIRect{m + bw + lm.wPct(20), lm.hPct(22), bw * 0.6, bh}, "Scroll the list up (mouse wheel).",
               _scroll > 0);
        button("scrollDown", "Down", UIRect{m + bw * 1.6 + lm.wPct(30), lm.hPct(22), bw * 0.6, bh},
               "Scroll the list down (mouse wheel).", _scroll + fit < (int)rows.size());
    }
}

void GameShell::drawBriefing() {
    const LevelEntry* lvE = level();
    if (!lvE) return;
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const LevelData& lv = lvE->terrain.level;
    const UIRect pv = briefingPreviewRect();
    const double m = w.w * 0.03, fs = lm.fontBody(), fsS = lm.fontSmall(), lineH = 7.0 * fsS + lm.hPct(7);
    // Everything but the preview (drawn in the world pass) gets the backdrop.
    drawUIRect(_renderer, 0, 0, w.w, pv.y, kBackdrop);
    drawUIRect(_renderer, 0, pv.y + pv.h, w.w, w.h - pv.y - pv.h, kBackdrop);
    drawUIRect(_renderer, 0, pv.y, pv.x, pv.h, kBackdrop);
    drawUIRect(_renderer, pv.x + pv.w, pv.y, w.w - pv.x - pv.w, pv.h, kBackdrop);
    drawUIRectOutline(_renderer, pv, Theme::PanelBorder);

    int number = 0;  // within its own group (campaign / my levels)
    for (int i = 0; i <= _level; ++i) number += _levels[i].campaign == lvE->campaign;
    drawTitle(lvE->terrain.name, std::string(lvE->campaign ? "Campaign level " : "My level ") + std::to_string(number));

    // Under the preview: what the level tells the player.
    double y = pv.y - lm.hPct(10);
    const std::string brief = lv.brief.empty() ? "No briefing for this level." : lv.brief;
    for (const std::string& line : ui::wrapText(brief, fsS, pv.w)) {
        y -= lineH;
        if (y < lm.hPct(70)) break;
        drawText(_renderer, pv.x, y, fsS, line, lv.brief.empty() ? Theme::HintText : Theme::LabelText);
    }

    // Right column: objectives, rules, record, robot.
    const double cx = pv.x + pv.w + m, cw = w.w - cx - m;
    y = pv.y + pv.h;
    auto heading = [&](const std::string& t) {
        y -= lineH * 1.5;
        drawText(_renderer, cx, y, fs, t, Theme::SubheadText);
        drawUILine(_renderer, cx, y - lm.hPct(4), cx + cw, y - lm.hPct(4), Theme::Divider);
        y -= lm.hPct(4);
    };
    auto line = [&](const std::string& t, const Color& c) {
        y -= lineH;
        drawText(_renderer, cx, y, fsS, ui::fitText(t, fsS, cw), c);
    };
    y += lineH * 1.5;  // the first heading sits at the preview's top edge
    heading("Objectives");
    for (const LevelObjective& o : lv.objectives)
        line("- " + lv.describe(o), o.optional ? Theme::MutedText : Theme::LabelText);
    if (lv.sequential && lv.objectives.size() > 1) line("In this order.", Theme::CaptionText);
    if (!lv.enemies.empty()) {
        // "Enemies: 2 targets, 1 turret": what the robot will meet.
        int n[kLevelEnemyKindCount] = {};
        for (const LevelEnemy& e : lv.enemies) ++n[(int)e.kind];
        std::string foes;
        for (int k = 0; k < kLevelEnemyKindCount; ++k)
            if (n[k] > 0)
                foes += std::string(foes.empty() ? "" : ", ") + std::to_string(n[k]) + " " +
                        levelEnemyKindName((LevelEnemy::Kind)k) + (n[k] == 1 ? "" : "s");
        line("Enemies: " + foes, Theme::LabelText);
    }
    if (!lv.props.empty()) {
        // "Objects: 2 crates, 1 door": what is in the way, or has to be moved.
        int n[kLevelPropKindCount] = {};
        for (const LevelProp& p : lv.props) ++n[(int)p.kind];
        std::string things;
        for (int k = 0; k < kLevelPropKindCount; ++k)
            if (n[k] > 0)
                things += std::string(things.empty() ? "" : ", ") + std::to_string(n[k]) + " " +
                          levelPropKindName((LevelProp::Kind)k) + (n[k] == 1 ? "" : "s");
        line("Objects: " + things, Theme::LabelText);
    }

    heading("Rules");
    const char* how = lv.control == LevelControl::Autonomous ? "Autonomous: the robot is on its own"
                      : lv.control == LevelControl::Assisted ? "Assisted: you may spend assists"
                                                             : "Piloted: test keys and assists";
    line(how, Theme::LabelText);
    if (lv.control != LevelControl::Autonomous) {
        std::string a;
        for (const LevelAssist& as : lv.assists)
            a += std::string(a.empty() ? "" : ",  ") + levelAssistLabel(as.type) + " x" + std::to_string(as.uses);
        line(a.empty() ? "No assists on this level" : "Assists: " + a, Theme::LabelText);
    }
    line(lv.timeLimit > 0.0 ? "Time limit " + seconds(lv.timeLimit)
                            : "No time limit (the run duration ends it)",
         Theme::LabelText);
    if (lv.parTime > 0.0) line("Par time " + seconds(lv.parTime), Theme::LabelText);
    if (lv.budget > 0) {
        const int cost = (int)designCost(_ed.design());
        line("Budget " + std::to_string(lv.budget) + "  (your robot costs " + std::to_string(cost) + ")",
             cost > lv.budget ? Color{1.0, 0.45, 0.35} : Theme::LabelText);
    }
    if (lv.variation > 0.0) line("Items and start move a little every attempt", Theme::LabelText);
    if (!lvE->campaign)
        line(lvE->verified ? "Verified: its author won it in " + seconds(lv.proof.time)
                           : "Not verified: its author has not won it",
             lvE->verified ? Theme::LabelText : Theme::HintText);

    heading("Your record");
    progress();
    if (const LevelRecord* rec = _progress.find(lvE->id)) {
        y -= lineH;
        const double starR = lineH * 0.42;
        drawStars(cx, y + 3.5 * fsS, starR, rec->stars);
        const std::string best = rec->wins > 0 ? seconds(rec->bestTime) + " (" + attemptHelpName(rec->help) + ")"
                                               : std::string("not completed yet");
        drawText(_renderer, cx + 3.0 * 2.6 * starR + lm.wPct(10), y, fsS, best, Theme::LabelText);
        line(std::to_string(rec->attempts) + (rec->attempts == 1 ? " attempt, " : " attempts, ") +
                 std::to_string(rec->wins) + (rec->wins == 1 ? " win" : " wins"),
             Theme::CaptionText);
    } else {
        line("Not attempted yet", Theme::HintText);
    }

    heading("Robot");
    line(_ed.displayFilename() + "  (" + std::to_string(_ed.design().parts.size()) + " parts)", Theme::LabelText);
    line("Open in the workshop; its saved networks drive.", Theme::CaptionText);

    const double bw = lm.wPct(140), bh = lm.hPct(34), by = lm.hPct(22);
    button("levels", "Back  (Esc)", UIRect{m, by, bw, bh}, "Back to the level list.");
    button("workshop", "Workshop", UIRect{m + bw + lm.wPct(16), by, bw, bh},
           "Go build or train the robot. A level can not be opened as a training course: train on courses of your own "
           "and come back to see if it learned.");
    if (!lvE->campaign)
        button("edit", "Edit level", UIRect{m + 2.0 * (bw + lm.wPct(16)), by, bw, bh},
               "Open this level of yours in the workshop's terrain editor. It replaces the terrain shown there "
               "(Ctrl+Z in terrain edit mode brings that one back).");
    button("attempt", "Attempt  (Enter)", UIRect{w.w - m - bw * 1.3, by, bw * 1.3, bh},
           "Run the level once with the workshop's robot and its saved networks. Nothing is trained here.", true, true);
}

void GameShell::drawPlay() {
    const auto lm = _uiManager.layout();
    const UIRect w = window();
    const LevelEntry* lvE = level();
    const LevelData& lv = _simRunner.terrain().level;
    const AttemptResult& res = _simRunner.attemptResult();
    _ed.drawLevelHud(w, "R: try again    Esc: back to the briefing");

    const double m = lm.wPct(14), bh = lm.hPct(32), by = lm.hPct(16), bw = lm.wPct(120), gap = lm.wPct(10);
    const double fsS = lm.fontSmall();
    double x = m;
    button("briefing", "Back  (Esc)", UIRect{x, by, bw, bh}, "Stop this attempt and go back to the level's briefing.");
    x += bw + gap;
    button("retry", "Retry  (R)", UIRect{x, by, bw, bh},
           "Start the level over. A level with variation moves its items and the start a little every time.");
    x += bw + gap;
    if (res.finished && res.won() && lvE && _level + 1 < (int)_levels.size()) {
        button("next", "Next level", UIRect{x, by, bw, bh}, "On to the next level's briefing.", true, true);
        x += bw + gap;
    }

    // Assists the level offers, right-aligned; the waypoint is a click on the course.
    if (lv.control != LevelControl::Autonomous && !res.finished) {
        double rx = w.w - m;
        for (int i = kLevelAssistCount - 1; i >= 0; --i) {
            const LevelAssist::Type t = (LevelAssist::Type)i;
            if (lv.assistUses(t) <= 0) continue;
            const int left = _simRunner.assistsLeft(t);
            const std::string label = std::string(levelAssistLabel(t)) + "  " + std::to_string(left);
            if (t == LevelAssist::Type::Waypoint) {
                const std::string note = "Click the course: waypoint  (" + std::to_string(left) + " left)";
                rx -= measureText(note, fsS);
                drawText(_renderer, rx, by + (bh - 7.0 * fsS) * 0.5, fsS, note,
                         left > 0 ? Theme::TitleText : Theme::HintText);
            } else {
                const bool armed = t == LevelAssist::Type::AirStrike && _ed.testDrive().strikeArmed();
                const double w2 = t == LevelAssist::Type::AirStrike ? bw * 1.25 : bw;
                rx -= w2;
                button(std::string("assist:") + levelAssistName(t), armed ? "Click the target" : label,
                       UIRect{rx, by, w2, bh},
                       t == LevelAssist::Type::Recover
                           ? "Assist: put the robot back on its feet at the last checkpoint it reached (the start until "
                             "then). Costs the 'unaided' star."
                       : t == LevelAssist::Type::AirStrike
                           ? "Assist: arm an air strike, then click the course: every enemy within 1.5 m of the click "
                             "takes 40 damage. Costs the 'unaided' star."
                           : "Assist: 10 more seconds on the clock. Costs the 'unaided' star.",
                       left > 0, armed);
            }
            rx -= gap * 1.5;
        }
    }

    // Piloted levels: the robot's test keys (green while one drives).
    if (_ed.testDrive().keysAllowed() && !_ed.design().testKeys.empty()) {
        double y = w.h - lm.hPct(20);
        const double lineH = 7.0 * fsS + lm.hPct(6);
        for (const TestKey& k : _ed.design().testKeys) {
            if (!k.key) continue;
            const std::string t = keyName(k.key) + (k.hold ? " (hold): " : ": ") + _ed.testDrive().keyLabel(k);
            y -= lineH;
            const double tw = measureText(t, fsS);
            drawUIRect(_renderer, w.w - m - tw - 8.0, y - 3.0, tw + 8.0, lineH, Theme::PanelBg.withAlpha(0.8));
            drawText(_renderer, w.w - m - tw - 4.0, y, fsS, t,
                     _ed.testDrive().keyActive(k) ? Theme::ActiveText : Theme::LabelText);
        }
    }

    if (res.finished && _newBest) {
        const std::string t = "New best!";
        const double fs = lm.fontMedium();
        drawText(_renderer, (w.w - measureText(t, fs)) * 0.5, by + bh + lm.hPct(14), fs, t, kGold);
    }
}

}  // namespace mech
