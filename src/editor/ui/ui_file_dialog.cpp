#include "editor/ui/ui_file_dialog.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <sstream>
#include <iomanip>

namespace fs = std::filesystem;

namespace mech {

namespace {
constexpr double kDoubleClickSec = 0.35;
constexpr size_t kMaxRecent = 5;

std::string lower(std::string s) {
    for (auto& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

std::string formatSize(std::uintmax_t b) {
    std::ostringstream o;
    if (b < 1024)
        o << b << " B";
    else if (b < 1024 * 1024)
        o << std::fixed << std::setprecision(1) << b / 1024.0 << " KB";
    else
        o << std::fixed << std::setprecision(1) << b / (1024.0 * 1024.0) << " MB";
    return o.str();
}

std::string formatTime(fs::file_time_type ft) {
    using namespace std::chrono;
    auto sys = time_point_cast<system_clock::duration>(ft - fs::file_time_type::clock::now() + system_clock::now());
    std::time_t t = system_clock::to_time_t(sys);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M", &tm);
    return buf;
}

fs::path normalized(const fs::path& p) {
    std::error_code ec;
    fs::path abs = fs::absolute(p, ec);
    if (ec) abs = p;
    fs::path w = fs::weakly_canonical(abs, ec);
    return ec ? abs.lexically_normal() : w;
}
}  // namespace

FileDialog::FileDialog() {
    state(FileDialogPurpose::Design).lastPath = "";  // untitled until saved/loaded
    state(FileDialogPurpose::Design).filename = "robot.json";
    state(FileDialogPurpose::Fitness).lastPath = "fitness.json";
    state(FileDialogPurpose::Fitness).filename = "fitness.json";
    state(FileDialogPurpose::Network).lastPath = "network.json";
    state(FileDialogPurpose::Network).filename = "network.json";
    state(FileDialogPurpose::Terrain).lastPath = "terrain.json";
    state(FileDialogPurpose::Terrain).filename = "terrain.json";
    state(FileDialogPurpose::RobotPack).lastPath = "robot.robot.json";
    state(FileDialogPurpose::RobotPack).filename = "robot.robot.json";
    state(FileDialogPurpose::Level).lastPath = "level.json";
    state(FileDialogPurpose::Level).filename = "level.json";
}

// ---------------------------------------------------------------------------
// State / filesystem
// ---------------------------------------------------------------------------
void FileDialog::show(bool save, FileDialogPurpose p) {
    _visible = true;
    _save = save;
    _purpose = p;
    auto& st = state(p);
    if (st.dir.empty()) {
        std::error_code ec;
        fs::path last = normalized(st.lastPath);
        st.dir = fs::is_directory(last.parent_path(), ec) ? last.parent_path() : fs::current_path(ec);
    }
    _dir = st.dir;
    _name.begin(st.filename, TextFilter::Any, false);
    _backStack.clear();
    _scroll = 0;
    _pendingOverwrite = false;
    _lastClickIndex = -1;
    setMessage("", false);
    buildPlaces();
    refresh();
    for (int i = 0; i < (int)_entries.size(); ++i)
        if (!_entries[i].isDir && _entries[i].name == _name.text) {
            _selected = i;
            ensureVisible();
            break;
        }
}

void FileDialog::buildPlaces() {
    _places.clear();
    std::error_code ec;
    fs::path cwd = fs::current_path(ec);
    if (!ec) _places.push_back({"Working dir", cwd, "", false});
    for (fs::path p = cwd; !p.empty(); p = p.parent_path()) {
        if (fs::exists(p / "CMakeLists.txt", ec)) {
            if (p != cwd) _places.push_back({"Project", p, "", false});
            break;
        }
        if (p == p.parent_path()) break;
    }
    if (const char* home = std::getenv("HOME")) _places.push_back({"Home", fs::path(home), "", false});
    const auto& recent = state(_purpose).recent;
    if (!recent.empty()) {
        _places.push_back({"Recent", {}, "", true});
        for (auto& r : recent) {
            fs::path rp(r);
            _places.push_back({rp.filename().string(), rp.parent_path(), rp.filename().string(), false});
        }
    }
}

void FileDialog::refresh() {
    _entries.clear();
    _selected = -1;
    _dirSelectedLast = false;
    if (_dir.has_parent_path() && _dir != _dir.root_path()) _entries.push_back({"..", true, true, "", ""});

    std::vector<Entry> dirs, files;
    std::error_code ec;
    fs::directory_iterator it(_dir, ec);
    if (ec) {
        setMessage("Cannot read folder: " + ec.message(), true);
        return;
    }
    for (; it != fs::directory_iterator(); it.increment(ec)) {
        if (ec) break;
        const auto& de = *it;
        std::string name = de.path().filename().string();
        if (name.empty() || name[0] == '.') continue;
        std::error_code ec2;
        bool isDir = de.is_directory(ec2);
        Entry e;
        e.name = name;
        e.isDir = isDir;
        auto ft = de.last_write_time(ec2);
        if (!ec2) e.modified = formatTime(ft);
        if (isDir) {
            dirs.push_back(e);
        } else {
            if (_jsonOnly && lower(de.path().extension().string()) != ".json") continue;
            auto sz = de.file_size(ec2);
            if (!ec2) e.size = formatSize(sz);
            files.push_back(e);
        }
    }
    auto byName = [](const Entry& a, const Entry& b) { return lower(a.name) < lower(b.name); };
    std::sort(dirs.begin(), dirs.end(), byName);
    std::sort(files.begin(), files.end(), byName);
    _entries.insert(_entries.end(), dirs.begin(), dirs.end());
    _entries.insert(_entries.end(), files.begin(), files.end());
    _scroll = std::clamp(_scroll, 0, maxScroll());
}

bool FileDialog::navigate(const Path& target, bool pushHistory) {
    std::error_code ec;
    fs::path dir = normalized(target);
    if (!fs::is_directory(dir, ec)) {
        setMessage("Not a folder: " + target.string(), true);
        return false;
    }
    if (pushHistory && dir != _dir) _backStack.push_back(_dir);
    fs::path prev = _dir;
    _dir = dir;
    _scroll = 0;
    _pendingOverwrite = false;
    setMessage("", false);
    refresh();
    // When going up, select the folder we came from.
    for (int i = 0; i < (int)_entries.size(); ++i)
        if (_entries[i].isDir && !_entries[i].isParent && _dir / _entries[i].name == prev) {
            _selected = i;
            _dirSelectedLast = true;
            ensureVisible();
            break;
        }
    return true;
}

int FileDialog::maxScroll() const {
    return std::max(0, (int)_entries.size() - _visibleRows);
}

void FileDialog::ensureVisible() {
    if (_selected < 0) return;
    if (_selected < _scroll)
        _scroll = _selected;
    else if (_selected >= _scroll + _visibleRows)
        _scroll = _selected - _visibleRows + 1;
    _scroll = std::clamp(_scroll, 0, maxScroll());
}

void FileDialog::select(int index) {
    if (index < 0 || index >= (int)_entries.size()) return;
    _selected = index;
    const Entry& e = _entries[index];
    _dirSelectedLast = e.isDir;
    if (!e.isDir) {
        _name.setText(e.name);
        _pendingOverwrite = false;
        setMessage("", false);
    }
    ensureVisible();
}

bool FileDialog::confirm(std::string& outPath, bool& outSave) {
    // A highlighted folder (not overridden by typing) opens instead of confirming.
    if (_dirSelectedLast && _selected >= 0 && _selected < (int)_entries.size() && _entries[_selected].isDir) {
        navigate(_dir / _entries[_selected].name);
        return false;
    }
    std::string name = trimmed(_name.text);
    if (name.empty()) {
        setMessage("Enter a file name.", true);
        return false;
    }

    fs::path p(name);
    if (p.is_relative()) p = _dir / p;
    std::error_code ec;
    if (fs::is_directory(p, ec)) {
        if (navigate(p)) _name.setText("");
        return false;
    }
    if (_save) {
        if (!p.has_extension()) p += ".json";
        if (!fs::is_directory(p.parent_path(), ec)) {
            setMessage("Folder does not exist: " + p.parent_path().string(), true);
            return false;
        }
        if (fs::exists(p, ec) && !_pendingOverwrite) {
            _pendingOverwrite = true;
            setMessage("Overwrite " + p.filename().string() + "? Press Save again to confirm.", false);
            return false;
        }
    } else if (!fs::is_regular_file(p, ec)) {
        setMessage("File not found: " + p.filename().string(), true);
        return false;
    }

    p = normalized(p);
    outPath = p.string();
    outSave = _save;
    auto& st = state(_purpose);
    st.dir = p.parent_path();
    st.filename = p.filename().string();
    st.lastPath = outPath;
    st.recent.erase(std::remove(st.recent.begin(), st.recent.end(), outPath), st.recent.end());
    st.recent.insert(st.recent.begin(), outPath);
    if (st.recent.size() > kMaxRecent) st.recent.resize(kMaxRecent);
    hide();
    return true;
}

// ---------------------------------------------------------------------------
// Geometry (shared by render + hit test)
// ---------------------------------------------------------------------------
FileDialog::Geometry FileDialog::build(const LayoutMetrics& lm) const {
    Geometry g;
    double dw = std::min(lm.wPct(720), lm.winW - lm.wPct(20));
    double dh = std::min(lm.hPct(480), lm.winH - lm.hPct(20));
    g.dialog = UIRect{(lm.winW - dw) * 0.5, (lm.winH - dh) * 0.5, dw, dh};
    const UIRect& d = g.dialog;
    double pad = lm.wPct(14);
    double top = d.y + d.h;
    double btnH = lm.hPct(22);

    g.titleY = top - lm.hPct(26);
    double toolY = top - lm.hPct(60);
    g.back = UIRect{d.x + pad, toolY, lm.wPct(26), btnH};
    g.up = UIRect{g.back.x + g.back.w + lm.wPct(4), toolY, lm.wPct(26), btnH};
    g.pathY = toolY + (btnH - 7 * lm.fontSmall()) * 0.5;

    double listTop = toolY - lm.hPct(8);
    double listBottom = d.y + lm.hPct(84);
    double placesW = lm.wPct(140);
    g.places = UIRect{d.x + pad, listBottom, placesW, listTop - listBottom};
    double lx = g.places.x + placesW + lm.wPct(8);
    double headerH = lm.hPct(18);
    g.listHeader = UIRect{lx, listTop - headerH, d.x + d.w - pad - lx, headerH};
    g.list = UIRect{lx, listBottom, g.listHeader.w, listTop - headerH - listBottom};
    g.rowH = lm.hPct(20);
    g.placeRowH = lm.hPct(20);
    g.visibleRows = std::max(1, (int)(g.list.h / g.rowH));
    double dateW = measureText("0000-00-00 00:00", lm.fontTiny()) + lm.wPct(14);
    g.dateColX = g.list.x + g.list.w - dateW;
    g.sizeColX = g.dateColX - lm.wPct(70);

    double nameY = d.y + lm.hPct(48);
    double labelW = measureText("Name:", lm.fontSmall()) + lm.wPct(10);
    double cb = btnH * 0.6;
    double jsonW = cb + lm.wPct(8) + measureText(".json only", lm.fontSmall());
    g.jsonOnly = UIRect{d.x + d.w - pad - jsonW, nameY + (btnH - cb) * 0.5, cb, cb};
    g.jsonHit = UIRect{g.jsonOnly.x, nameY, jsonW, btnH};
    g.name = UIRect{d.x + pad + labelW, nameY, g.jsonOnly.x - lm.wPct(16) - (d.x + pad + labelW), btnH};

    double bw = lm.wPct(80);
    double by = d.y + lm.hPct(14);
    g.cancel = UIRect{d.x + d.w - pad - bw, by, bw, btnH + lm.hPct(2)};
    g.ok = UIRect{g.cancel.x - lm.wPct(8) - bw, by, bw, btnH + lm.hPct(2)};
    g.messageY = by + (g.ok.h - 7 * lm.fontTiny()) * 0.5;
    return g;
}

FileDialog::Hit FileDialog::hitTest(const Geometry& g, double mx, double uiY, int& index) const {
    index = -1;
    if (g.back.contains(mx, uiY)) return Hit::Back;
    if (g.up.contains(mx, uiY)) return Hit::Up;
    if (g.ok.contains(mx, uiY)) return Hit::Ok;
    if (g.cancel.contains(mx, uiY)) return Hit::Cancel;
    if (g.name.contains(mx, uiY)) return Hit::Name;
    if (g.jsonHit.contains(mx, uiY)) return Hit::JsonOnly;
    if (g.places.contains(mx, uiY)) {
        int i = (int)((g.places.y + g.places.h - uiY) / g.placeRowH);
        if (i >= 0 && i < (int)_places.size() && !_places[i].isHeader) {
            index = i;
            return Hit::Place;
        }
        return Hit::Panel;
    }
    if (g.list.contains(mx, uiY)) {
        int i = _scroll + (int)((g.list.y + g.list.h - uiY) / g.rowH);
        if (i >= 0 && i < (int)_entries.size() && i < _scroll + g.visibleRows) {
            index = i;
            return Hit::Entry;
        }
        return Hit::Panel;
    }
    if (g.dialog.contains(mx, uiY)) return Hit::Panel;
    return Hit::None;
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------
void FileDialog::render(Renderer& r, const LayoutMetrics& lm) {
    if (!_visible) return;
    Geometry g = build(lm);
    _visibleRows = g.visibleRows;
    _scroll = std::clamp(_scroll, 0, maxScroll());
    const UIRect& d = g.dialog;
    double pad = lm.wPct(14);
    const auto [mx, uiY] = ui::mousePos(r, lm.winH);
    double fs = lm.fontSmall(), ft = lm.fontTiny();

    drawUIRect(r, 0, 0, lm.winW, lm.winH, Color{0, 0, 0, 0.45});
    drawUIRect(r, d, Theme::DialogBg);
    drawUIRectOutline(r, d, Theme::DialogBorder);

    const char* what = (_purpose == FileDialogPurpose::Fitness)   ? "Fitness Function"
                       : (_purpose == FileDialogPurpose::Network) ? "Network"
                       : (_purpose == FileDialogPurpose::Terrain) ? "Terrain"
                       : (_purpose == FileDialogPurpose::RobotPack) ? "Robot (one file, with its networks)"
                       : (_purpose == FileDialogPurpose::Level) ? "Level into My Levels"
                                                                  : "Robot Design";
    const bool sharing = _purpose == FileDialogPurpose::RobotPack || _purpose == FileDialogPurpose::Level;
    drawText(r, d.x + pad, g.titleY, lm.fontTitle(),
             std::string(sharing ? (_save ? "Export " : "Import ") : (_save ? "Save " : "Load ")) + what, Theme::TitleText);
    double sepY = g.titleY - lm.hPct(8);
    drawUILine(r, d.x + lm.wPct(12), sepY, d.x + d.w - lm.wPct(12), sepY, Theme::Divider);

    // Toolbar: back / up / path
    ui::drawButton(r, g.back, "<", false, lm.uiScale, lm.winH);
    ui::drawButton(r, g.up, "^", false, lm.uiScale, lm.winH);
    if (_backStack.empty()) drawUIRect(r, g.back, Theme::DialogBg.withAlpha(0.6));
    double pathX = g.up.x + g.up.w + lm.wPct(10);
    drawText(r, pathX, g.pathY, fs, ui::fitTextLeft(_dir.string(), fs, d.x + d.w - pad - pathX),
             Color{0.80, 0.82, 0.88});

    // Panels
    for (const UIRect* b : {&g.places, &g.list}) {
        drawUIRect(r, b->x, b->y, b->w, b->h, Color{0.12, 0.125, 0.155});
        drawUIRectOutline(r, b->x, b->y, b->w, b->h, Theme::SubBorder);
    }

    // Places
    for (int i = 0; i < (int)_places.size(); ++i) {
        double y = g.places.y + g.places.h - (i + 1) * g.placeRowH;
        if (y < g.places.y) break;
        UIRect row{g.places.x, y, g.places.w, g.placeRowH};
        const Place& p = _places[i];
        double ty = y + (g.placeRowH - 7 * fs) * 0.5;
        if (p.isHeader) {
            drawText(r, row.x + lm.wPct(6), y + (g.placeRowH - 7 * ft) * 0.5, ft, p.label, Color{0.55, 0.62, 0.80});
            continue;
        }
        bool current = p.file.empty() && p.dir == _dir;
        bool hov = row.contains(mx, uiY);
        if (current)
            drawUIRect(r, row.x + 1, row.y, row.w - 2, row.h, Color{0.22, 0.27, 0.36});
        else if (hov)
            drawUIRect(r, row.x + 1, row.y, row.w - 2, row.h, Color{0.19, 0.20, 0.26});
        double indent = p.file.empty() ? lm.wPct(8) : lm.wPct(14);
        drawText(r, row.x + indent, ty, fs, ui::fitText(p.label, fs, row.w - indent - lm.wPct(4)),
                 Color{hov || current ? 0.97 : 0.82, hov || current ? 0.97 : 0.83, 0.88});
    }

    // List header
    double hy = g.listHeader.y + (g.listHeader.h - 7 * ft) * 0.5;
    drawText(r, g.listHeader.x + lm.wPct(6), hy, ft, "Name", Theme::CaptionText);
    drawText(r, g.sizeColX, hy, ft, "Size", Theme::CaptionText);
    drawText(r, g.dateColX, hy, ft, "Modified", Theme::CaptionText);

    // Entries
    double scrollW = (int)_entries.size() > g.visibleRows ? lm.wPct(6) : 0;
    double icon = g.rowH * 0.45;
    for (int i = _scroll; i < (int)_entries.size() && i < _scroll + g.visibleRows; ++i) {
        const Entry& e = _entries[i];
        double y = g.list.y + g.list.h - (i - _scroll + 1) * g.rowH;
        UIRect row{g.list.x, y, g.list.w - scrollW, g.rowH};
        bool sel = (i == _selected);
        bool hov = row.contains(mx, uiY);
        if (sel)
            drawUIRect(r, row.x + 1, row.y, row.w - 2, row.h, Color{0.24, 0.32, 0.46});
        else if (hov)
            drawUIRect(r, row.x + 1, row.y, row.w - 2, row.h, Color{0.18, 0.19, 0.25});
        double ix = row.x + lm.wPct(6), iy = y + (g.rowH - icon) * 0.5;
        if (e.isDir)
            drawUIRect(r, ix, iy, icon * 1.2, icon, Color{0.85, 0.68, 0.32});
        else
            drawUIRect(r, ix + icon * 0.1, iy, icon, icon, Color{0.45, 0.65, 0.90});
        double nx = ix + icon * 1.2 + lm.wPct(8);
        double ty = y + (g.rowH - 7 * fs) * 0.5;
        double c = sel || hov ? 0.98 : 0.86;
        std::string label = e.isDir && !e.isParent ? e.name + "/" : e.name;
        drawText(r, nx, ty, fs, ui::fitText(label, fs, g.sizeColX - nx - lm.wPct(8)), Color{c, c, c + 0.02});
        double tty = y + (g.rowH - 7 * ft) * 0.5;
        if (!e.size.empty()) drawText(r, g.sizeColX, tty, ft, e.size, Color{0.62, 0.64, 0.70});
        if (!e.modified.empty()) drawText(r, g.dateColX, tty, ft, e.modified, Color{0.62, 0.64, 0.70});
    }
    bool onlyParent = _entries.size() == (_entries.empty() || !_entries[0].isParent ? 0u : 1u);
    if (onlyParent && _message.empty()) {
        std::string empty = _jsonOnly ? "(no folders or .json files here)" : "(empty folder)";
        drawText(r, g.list.x + lm.wPct(10), g.list.y + g.list.h - (_entries.size() + 1.5) * g.rowH, fs, empty,
                 Theme::HintText);
    }
    if (scrollW > 0) {
        UIRect track{g.list.x + g.list.w - scrollW, g.list.y, scrollW, g.list.h};
        drawUIRect(r, track, Color{0.15, 0.16, 0.20});
        double frac = (double)g.visibleRows / _entries.size();
        double th = std::max(track.h * frac, lm.hPct(12));
        double pos = maxScroll() > 0 ? (double)_scroll / maxScroll() : 0.0;
        double tyTop = track.y + track.h - pos * (track.h - th);
        drawUIRect(r, track.x + 1, tyTop - th, track.w - 2, th, Color{0.35, 0.37, 0.45});
    }

    // Name field (always active) + filter
    drawText(r, d.x + pad, g.name.y + (g.name.h - 7 * fs) * 0.5, fs, "Name:", Color{0.75, 0.76, 0.82});
    ui::drawTextField(r, g.name, _name.text, &_name, lm.winH, lm.uiScale);
    {
        const UIRect& cb = g.jsonOnly;
        drawUIRect(r, cb, Theme::FieldBg);
        drawUIRectOutline(r, cb, Theme::FieldBorder);
        if (_jsonOnly) {
            double in = cb.w * 0.22;
            drawUIRect(r, cb.x + in, cb.y + in, cb.w - 2 * in, cb.h - 2 * in,
                       Color{Theme::BtnActive.r, Theme::BtnActive.g + 0.15, Theme::BtnActive.b});
        }
        drawText(r, cb.x + cb.w + lm.wPct(8), cb.y + (cb.h - 7 * fs) * 0.5, fs, ".json only", Color{0.82, 0.83, 0.88});
    }

    // Message + buttons
    std::string msg = _message;
    Color msgColor = Theme::MutedText;
    if (msg.empty())
        msg = "Double-click to open. Enter to confirm, Esc to cancel.";
    else if (_messageIsError)
        msgColor = Color{0.95, 0.45, 0.42};
    else
        msgColor = Color{0.95, 0.75, 0.35};
    drawText(r, d.x + pad, g.messageY, ft, ui::fitText(msg, ft, g.ok.x - d.x - 2 * pad), msgColor);
    ui::drawButton(r, g.ok, _save ? "Save" : "Load", _pendingOverwrite, lm.uiScale, lm.winH);
    ui::drawButton(r, g.cancel, "Cancel", false, lm.uiScale, lm.winH);
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------
bool FileDialog::handleMouseButton(int button, int action, int mods, double mx, double my, const LayoutMetrics& lm,
                                   std::string& outPath, bool& outSave, bool& confirmed) {
    confirmed = false;
    if (!_visible) return false;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return true;
    Geometry g = build(lm);
    int idx = -1;
    Hit hit = hitTest(g, mx, lm.winH - my, idx);
    double now = glfwGetTime();

    switch (hit) {
        case Hit::Back:
            if (!_backStack.empty()) {
                fs::path p = _backStack.back();
                _backStack.pop_back();
                navigate(p, false);
            }
            break;
        case Hit::Up:
            if (_dir.has_parent_path() && _dir != _dir.root_path()) navigate(_dir.parent_path());
            break;
        case Hit::Place: {
            const Place& p = _places[idx];
            if (navigate(p.dir) && !p.file.empty()) {
                for (int i = 0; i < (int)_entries.size(); ++i)
                    if (!_entries[i].isDir && _entries[i].name == p.file) {
                        select(i);
                        break;
                    }
                _name.setText(p.file);
                _dirSelectedLast = false;
            }
            break;
        }
        case Hit::Entry: {
            bool dbl = (idx == _lastClickIndex && now - _lastClickTime < kDoubleClickSec);
            const Entry e = _entries[idx];
            if (e.isParent) {  // ".." opens on single click
                navigate(_dir.parent_path());
                _lastClickIndex = -1;
                return true;
            }
            select(idx);
            if (dbl) {
                _lastClickIndex = -1;
                if (e.isDir)
                    navigate(_dir / e.name);
                else {
                    _dirSelectedLast = false;
                    confirmed = confirm(outPath, outSave);
                }
                return true;
            }
            break;
        }
        case Hit::Name: _name.mouseDown(g.name, mx, lm.fontSmall(), (mods & GLFW_MOD_SHIFT) != 0); break;
        case Hit::JsonOnly:
            _jsonOnly = !_jsonOnly;
            refresh();
            break;
        case Hit::Ok: confirmed = confirm(outPath, outSave); break;
        case Hit::Cancel: hide(); break;
        default: break;
    }
    _lastClickIndex = (hit == Hit::Entry) ? idx : -1;
    _lastClickTime = now;
    return true;
}

void FileDialog::onNameEdited() {
    _dirSelectedLast = false;
    _pendingOverwrite = false;
    setMessage("", false);
}

// Tab: complete the typed name to the longest common prefix of matching entries.
void FileDialog::autocomplete() {
    std::string typed = lower(_name.text);
    std::vector<int> matches;
    for (int i = 0; i < (int)_entries.size(); ++i) {
        if (_entries[i].isParent) continue;
        if (lower(_entries[i].name).compare(0, typed.size(), typed) == 0) matches.push_back(i);
    }
    if (matches.empty()) return;
    if (matches.size() == 1) {
        const Entry& e = _entries[matches[0]];
        if (e.isDir) {
            navigate(_dir / e.name);
            _name.setText("");
        } else {
            select(matches[0]);
            _dirSelectedLast = false;
        }
        return;
    }
    std::string prefix = _entries[matches[0]].name;
    for (int i : matches) {
        const std::string& n = _entries[i].name;
        size_t k = 0;
        while (k < prefix.size() && k < n.size() &&
               std::tolower((unsigned char)prefix[k]) == std::tolower((unsigned char)n[k]))
            ++k;
        prefix.resize(k);
    }
    if (prefix.size() > _name.text.size()) {
        _name.setText(prefix);
        onNameEdited();
    }
}

bool FileDialog::handleKey(int key, int mods, GLFWwindow* window, std::string& outPath, bool& outSave,
                           bool& confirmed) {
    confirmed = false;
    if (!_visible) return false;
    switch (key) {
        case GLFW_KEY_ENTER:
        case GLFW_KEY_KP_ENTER:
            if (_dirSelectedLast && _selected >= 0 && _entries[_selected].isParent) {
                navigate(_dir.parent_path());
            } else {
                confirmed = confirm(outPath, outSave);
            }
            break;
        case GLFW_KEY_ESCAPE: hide(); break;
        case GLFW_KEY_TAB: autocomplete(); break;
        case GLFW_KEY_UP:
            if (!_entries.empty()) select(_selected <= 0 ? 0 : _selected - 1);
            break;
        case GLFW_KEY_DOWN:
            if (!_entries.empty()) select(std::min(_selected + 1, (int)_entries.size() - 1));
            break;
        case GLFW_KEY_PAGE_UP:
            if (!_entries.empty()) select(std::max(0, _selected - _visibleRows));
            break;
        case GLFW_KEY_PAGE_DOWN:
            if (!_entries.empty()) select(std::min((int)_entries.size() - 1, std::max(0, _selected) + _visibleRows));
            break;
        default:
            if (_name.handleKey(window, key, mods) == TextKeyResult::Changed) onNameEdited();
            break;
    }
    return true;
}

bool FileDialog::handleChar(unsigned int cp) {
    if (!_visible) return false;
    if (_name.handleChar(cp)) onNameEdited();
    return true;
}

bool FileDialog::handleScroll(double yoff, double mx, double my, const LayoutMetrics& lm) {
    if (!_visible) return false;
    Geometry g = build(lm);
    if (g.list.contains(mx, lm.winH - my)) {
        int step = yoff > 0 ? -2 : (yoff < 0 ? 2 : 0);
        _scroll = std::clamp(_scroll + step, 0, maxScroll());
    }
    return true;
}

}  // namespace mech
