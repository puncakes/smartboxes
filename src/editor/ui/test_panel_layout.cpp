// The test panel: replaces the right panel during a test drive (test keys and defaults).
#include "editor/ui/properties_builder.h"

namespace mech {
namespace props {

// Right panel during a test drive (whatever the tab): per controller, who
// drives it now, what drives it when no key is active, and the hotkey of every
// skill / network file. Click a key box, then press the key.
void Builder::testPanel() {
    const bool attempt = editor.testDrive().isAttempt();
    title(attempt ? "Level attempt" : "Test drive");
    divider();
    buttonPair("act:testDrive", "Stop  (Esc)", "act:testRespawn", attempt ? "Try again  (R)" : "Respawn  (R)");
    if (attempt) {
        // Assists the level offers, with what is left of each.
        const SimulationRunner& run = editor.runner();
        const LevelData& lv = run.terrain().level;
        auto offered = [&](LevelAssist::Type t) {
            return lv.control != LevelControl::Autonomous && lv.assistUses(t) > 0;
        };
        auto left = [&](LevelAssist::Type t) { return " (" + std::to_string(run.assistsLeft(t)) + ")"; };
        const bool recover = offered(LevelAssist::Type::Recover), time = offered(LevelAssist::Type::ExtraTime);
        if (offered(LevelAssist::Type::Waypoint))
            note("Click the course: waypoint" + left(LevelAssist::Type::Waypoint));
        const std::string timeLabel = "+10 s" + left(LevelAssist::Type::ExtraTime);
        if (recover)
            buttonPair("act:testAssist:recover", "Recover" + left(LevelAssist::Type::Recover),
                       time ? "act:testAssist:extra_time" : "", timeLabel);
        else if (time)
            buttonPair("act:testAssist:extra_time", timeLabel, "", "");
        if (offered(LevelAssist::Type::AirStrike))
            actButton("testAssist:air_strike", editor.testDrive().strikeArmed()
                                                   ? "Air strike: click the target"
                                                   : "Air strike" + left(LevelAssist::Type::AirStrike));
    }
    if (!editor.testDrive().keysAllowed()) {
        note("Not a piloted level: the keys");
        note("below are off, networks drive.");
    } else if (editor.testDrive().capturingKey()) {
        label("Press a key...", lm.fontTiny(), Theme::ActiveText);
        curY -= lm.gapM();
    } else
        note("Click a box, press its key.");

    const double x0 = out.px + lm.wPct(12), right = out.px + lm.rightPanelW() - lm.wPct(12);
    const double keyW = lm.wPct(34), holdW = lm.wPct(40), delW = lm.wPct(16), gap = lm.wPct(4), bh = lm.hPct(14);
    const double fs = lm.fontSmall();
    for (int id : design->subsystemIds()) {
        const DesignSubsystem* s = design->findSubsystem(id);
        const std::string sid = std::to_string(id);
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px + lm.wPct(10), curY + lm.hPct(12), out.px + lm.rightPanelW() - lm.wPct(10),
                                 curY + lm.hPct(12), Theme::SubBorder});

        // "main  ->  walk (master)": green while one of its keys drives.
        subhead(s->name);
        bool byKey = false;
        const std::string who = editor.testDrive().driverLabel(id, &byKey);
        const bool isDefault = !byKey && design->testDefaultFor(id);
        const double wx = out.px + lm.wPct(10) + measureText(s->name, lm.fontBody()) + lm.wPct(8);
        if (!who.empty())
            out.statics.push_back(
                StaticText{ui::fitText("-> " + who + (isDefault ? "  (default)" : ""), fs, right - wx), wx, curY, fs,
                           byKey ? Theme::ActiveText : Theme::MutedText});
        curY -= lm.gapL();

        // Driver while no key is active.
        const auto rows = editor.testDrive().rows(id);
        const bool open = editor.testDrive().defaultChooser() == id;
        const double dx = out.px + lm.wPct(64), dw = right - dx;
        out.statics.push_back(StaticText{"No key:", x0, curY, fs, Theme::LabelText});
        out.buttons.push_back(
            Button{"act:testDefaultOpen:" + sid,
                   ui::fitText(editor.testDrive().defaultLabel(id), fs, dw - lm.wPct(22)) + (open ? "  ^" : "  v"),
                   UIRect{dx, curY - lm.hPct(2), dw, bh}});
        curY -= lm.gapL();
        if (open) {
            auto option = [&](const std::string& opt, const std::string& text) {
                out.buttons.push_back(Button{"act:testDefault:" + sid + ":" + opt,
                                             ui::fitText(text, fs, dw - lm.wPct(8)),
                                             UIRect{dx, curY - lm.hPct(2), dw, bh}});
                curY -= lm.gapL();
            };
            for (size_t i = 0; i < rows.size(); ++i) option(i == 0 ? "auto" : std::to_string(i), rows[i].label);
            option("file", "Choose file...");
            option("none", "None (idle)");
            curY -= lm.gapXS();
        }

        // One row per target: [key]  name  [Hold|Latch] [x]
        for (size_t i = 0; i < rows.size(); ++i) {
            const TestKey& t = rows[i].target;
            const std::string kl = editor.testDrive().capturingKeyFor(t) ? "..." : t.key ? keyName(t.key) : "-";
            out.buttons.push_back(
                Button{"act:testKeySet:" + sid + ":" + std::to_string(i), kl, UIRect{x0, curY - lm.hPct(2), keyW, bh}});
            const double tx = x0 + keyW + 2 * gap;
            const double tw = (t.key ? right - holdW - delW - 2 * gap : right) - tx - gap;
            out.statics.push_back(
                StaticText{ui::fitText(rows[i].label, fs, tw), tx, curY, fs,
                           t.key && editor.testDrive().keyActive(t) ? Theme::ActiveText : Theme::LabelText});
            if (t.key) {
                const std::string kid = std::to_string(t.key);
                out.buttons.push_back(Button{"act:testKeyHold:" + kid, t.hold ? "Hold" : "Latch",
                                             UIRect{right - delW - gap - holdW, curY - lm.hPct(2), holdW, bh}});
                out.buttons.push_back(
                    Button{"act:testKeyDel:" + kid, "x", UIRect{right - delW, curY - lm.hPct(2), delW, bh}});
            }
            curY -= lm.gapL();
        }
        fullButton("act:testKeyFile:" + sid, "+ Network file...");
    }
    curY -= lm.gapXS();
    note("Hold: drives while held.");
    note("Latch: press again to stop.");
    note("Esc: unlatch, then stop.");
}

}  // namespace props
}  // namespace mech
