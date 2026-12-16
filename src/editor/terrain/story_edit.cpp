// The Level Designer's story commands: conversations (what the dialog editor window edits), what
// using a story actor starts, an event's condition and what an Interact event waits for.
#include "editor/terrain/terrain_editor.h"
#include "editor/editor.h"
#include "terrain/story_script.h"
#include <algorithm>

namespace mech {

LevelTalk* TerrainEditor::talkBeingEdited() {
    const int i = _terrain.level.talkIndex(_talkOpen);
    return i >= 0 ? &_terrain.level.talks[i] : nullptr;
}

TalkNode* TerrainEditor::talkLineBeingEdited() {
    LevelTalk* t = talkBeingEdited();
    const int i = t ? t->nodeIndex(_talkLine) : -1;
    return i >= 0 ? &t->nodes[i] : nullptr;
}

void TerrainEditor::editTalk(int id) {
    const LevelTalk* t = _terrain.level.findTalk(id);
    _talkOpen = t ? id : 0;
    _talkLine = t && !t->nodes.empty() ? t->nodes[0].id : 0;
}

// A conversation starts with one line by `speaker`, ready to be typed over.
int TerrainEditor::addTalk(int speaker) {
    LevelData& lv = _terrain.level;
    LevelTalk t;
    t.id = lv.nextTalkId();
    const LevelNpc* who = speaker > 0 ? lv.findNpc(speaker) : nullptr;
    t.name = who && !who->name.empty() ? who->name + " " + std::to_string(t.id) : "Conversation " + std::to_string(t.id);
    TalkNode n;
    n.id = 1;
    n.speaker = who ? speaker : kTalkNarrator;
    n.text = "Hello.";
    t.nodes.push_back(n);
    lv.talks.push_back(t);
    handEdited();
    return t.id;
}

// Whatever started it starts nothing: actors forget it, Talk actions about it go.
void TerrainEditor::removeTalk(int id) {
    LevelData& lv = _terrain.level;
    const int i = lv.talkIndex(id);
    if (i < 0) return;
    lv.talks.erase(lv.talks.begin() + i);
    for (LevelNpc& c : lv.npcs)
        if (c.talk == id) c.talk = 0;
    for (LevelEvent& e : lv.events)
        e.actions.erase(std::remove_if(e.actions.begin(), e.actions.end(),
                                       [&](const LevelAction& a) { return a.type == LevelAction::Type::Talk && a.target == id; }),
                        e.actions.end());
    if (_talkOpen == id) editTalk(0);
    handEdited();
}

void TerrainEditor::setTalkName(const std::string& name) {
    LevelTalk* t = talkBeingEdited();
    if (!t || name.empty() || t->name == name) return;
    t->name = name;
    handEdited();
}

void TerrainEditor::selectTalkLine(int nodeId) {
    const LevelTalk* t = talkBeingEdited();
    if (t && t->nodeIndex(nodeId) >= 0) _talkLine = nodeId;
}

// A new line below the selected one. In a conversation between two it is the other one's turn.
void TerrainEditor::addTalkLine() {
    LevelTalk* t = talkBeingEdited();
    if (!t) return;
    const int at = t->nodeIndex(_talkLine);
    TalkNode n;
    n.id = t->nextNodeId();
    if (at >= 0) {
        const int cur = t->nodes[at].speaker;
        int other = cur == kTalkPlayer ? kTalkNarrator : kTalkPlayer;
        for (int k = at - 1; k >= 0 && other != t->nodes[k].speaker; --k)
            if (t->nodes[k].speaker != cur) other = t->nodes[k].speaker;
        n.speaker = other;
    }
    t->nodes.insert(t->nodes.begin() + (at >= 0 ? at + 1 : (int)t->nodes.size()), n);
    _talkLine = n.id;
    handEdited();
}

// What led to it ends the conversation instead (never some other line by accident).
void TerrainEditor::removeTalkLine() {
    LevelTalk* t = talkBeingEdited();
    const int at = t ? t->nodeIndex(_talkLine) : -1;
    if (at < 0) return;
    const int id = t->nodes[at].id;
    t->nodes.erase(t->nodes.begin() + at);
    for (TalkNode& n : t->nodes) {
        if (n.next == id) n.next = kTalkEnd;
        for (TalkChoice& c : n.choices)
            if (c.next == id) c.next = kTalkEnd;
    }
    _talkLine = t->nodes.empty() ? 0 : t->nodes[std::min(at, (int)t->nodes.size() - 1)].id;
    handEdited();
}

void TerrainEditor::moveTalkLine(int dir) {
    LevelTalk* t = talkBeingEdited();
    const int at = t ? t->nodeIndex(_talkLine) : -1, to = at + (dir < 0 ? -1 : 1);
    if (at < 0 || to < 0 || to >= (int)t->nodes.size()) return;
    std::swap(t->nodes[at], t->nodes[to]);
    handEdited();
}

void TerrainEditor::setTalkSpeaker(int speaker) {
    TalkNode* n = talkLineBeingEdited();
    if (!n || n->speaker == speaker) return;
    if (speaker > 0 && !_terrain.level.findNpc(speaker)) return;
    n->speaker = speaker;
    handEdited();
}

void TerrainEditor::setTalkText(const std::string& text) {
    TalkNode* n = talkLineBeingEdited();
    if (!n || n->text == text) return;
    n->text = text;
    handEdited();
}

// `next`: a line's id, kTalkNext or kTalkEnd.
void TerrainEditor::setTalkNext(int next) {
    LevelTalk* t = talkBeingEdited();
    TalkNode* n = talkLineBeingEdited();
    if (!n || n->next == next || (next > 0 && t->nodeIndex(next) < 0)) return;
    n->next = next;
    handEdited();
}

// False (and a toast saying why) for script that does not parse: what is stored always does.
bool TerrainEditor::setTalkCond(const std::string& cond) {
    TalkNode* n = talkLineBeingEdited();
    if (!n) return false;
    const std::string wrong = checkStoryConds(cond);
    if (!wrong.empty()) {
        _ed.showToast(wrong);
        return false;
    }
    if (n->cond != cond) {
        n->cond = cond;
        handEdited();
    }
    return true;
}

bool TerrainEditor::setTalkEffects(const std::string& effects) {
    TalkNode* n = talkLineBeingEdited();
    if (!n) return false;
    const std::string wrong = checkStoryEffects(effects);
    if (!wrong.empty()) {
        _ed.showToast(wrong);
        return false;
    }
    if (n->effects != effects) {
        n->effects = effects;
        handEdited();
    }
    return true;
}

void TerrainEditor::addTalkReply() {
    TalkNode* n = talkLineBeingEdited();
    if (!n || (int)n->choices.size() >= kMaxTalkReplies) return;
    TalkChoice c;
    c.text = n->choices.empty() ? "Yes." : n->choices.size() == 1 ? "No." : "...";
    n->choices.push_back(c);
    handEdited();
}

void TerrainEditor::removeTalkReply(int k) {
    TalkNode* n = talkLineBeingEdited();
    if (!n || k < 0 || k >= (int)n->choices.size()) return;
    n->choices.erase(n->choices.begin() + k);
    handEdited();
}

void TerrainEditor::setReplyText(int k, const std::string& text) {
    TalkNode* n = talkLineBeingEdited();
    if (!n || k < 0 || k >= (int)n->choices.size() || text.empty() || n->choices[k].text == text) return;
    n->choices[k].text = text;
    handEdited();
}

void TerrainEditor::setReplyNext(int k, int next) {
    LevelTalk* t = talkBeingEdited();
    TalkNode* n = talkLineBeingEdited();
    if (!n || k < 0 || k >= (int)n->choices.size() || (next > 0 && t->nodeIndex(next) < 0)) return;
    if (n->choices[k].next == next) return;
    n->choices[k].next = next;
    handEdited();
}

bool TerrainEditor::setReplyCond(int k, const std::string& cond) {
    TalkNode* n = talkLineBeingEdited();
    if (!n || k < 0 || k >= (int)n->choices.size()) return false;
    const std::string wrong = checkStoryConds(cond);
    if (!wrong.empty()) {
        _ed.showToast(wrong);
        return false;
    }
    if (n->choices[k].cond != cond) {
        n->choices[k].cond = cond;
        handEdited();
    }
    return true;
}

// What the player gets by using the selected actor: a conversation's id, 0 = nothing, -1 = a new
// conversation (which opens in the dialog editor).
// ---- Shops (a location's; LevelData::shops) ----

void TerrainEditor::addShop() {
    auto& shops = _terrain.level.shops;
    LevelShop s;
    for (int n = 1; s.id.empty(); ++n) {
        const std::string id = n == 1 ? "shop" : "shop" + std::to_string(n);
        if (!_terrain.level.findShop(id)) s.id = id;
    }
    s.name = "Shop";
    shops.push_back(s);
    handEdited();
    _ed.showToast("Shop '" + s.id + "': open it with the effect shop:" + s.id + " (a conversation line's Does, an event, a door)");
}

void TerrainEditor::removeShop(int index) {
    auto& shops = _terrain.level.shops;
    if (index < 0 || index >= (int)shops.size()) return;
    shops.erase(shops.begin() + index);
    handEdited();
}

void TerrainEditor::setShopText(int index, const std::string& field, const std::string& value) {
    auto& shops = _terrain.level.shops;
    if (index < 0 || index >= (int)shops.size()) return;
    LevelShop& s = shops[index];
    if (field == "id") {
        if (value.empty() || value.find_first_of(" ,:#=\"") != std::string::npos)
            return _ed.showToast("A shop's id is one word (it is what shop:ID names)");
        if (value != s.id && _terrain.level.findShop(value)) return _ed.showToast("Another shop has the id '" + value + "'");
        if (s.id == value) return;
        s.id = value;
    } else if (field == "name") {
        if (s.name == value) return;
        s.name = value;
    } else {
        if (const std::string bad = checkShopStock(value); !bad.empty()) return _ed.showToast(bad);
        if (s.stock == value) return;
        s.stock = value;
    }
    handEdited();
}

void TerrainEditor::addShopItem(int index, const std::string& term) {
    auto& shops = _terrain.level.shops;
    ShopItem item;
    if (index < 0 || index >= (int)shops.size() || !parseShopItem(term, item)) return;
    std::vector<ShopItem> stock = parseShopStock(shops[index].stock);
    for (const ShopItem& have : stock)
        if (have.kind == item.kind && have.key() == item.key()) return _ed.showToast("The shop sells that already");
    stock.push_back(item);
    shops[index].stock = shopStockText(stock);
    handEdited();
}

void TerrainEditor::removeShopItem(int index, int item) {
    auto& shops = _terrain.level.shops;
    if (index < 0 || index >= (int)shops.size()) return;
    std::vector<ShopItem> stock = parseShopStock(shops[index].stock);
    if (item < 0 || item >= (int)stock.size()) return;
    stock.erase(stock.begin() + item);
    shops[index].stock = shopStockText(stock);
    handEdited();
}

void TerrainEditor::setShopPrice(int index, int item, int price) {
    auto& shops = _terrain.level.shops;
    if (index < 0 || index >= (int)shops.size()) return;
    std::vector<ShopItem> stock = parseShopStock(shops[index].stock);
    if (item < 0 || item >= (int)stock.size() || stock[item].price == price) return;
    stock[item].price = price < 0 ? -1 : std::min(price, 99999);
    shops[index].stock = shopStockText(stock);
    handEdited();
}

void TerrainEditor::setNpcArt(const std::string& art) {
    LevelNpc* c = selectedNpc();
    if (!c || c->art == art) return;
    c->art = art;
    handEdited();
}

void TerrainEditor::setNpcTalk(int talkId) {
    LevelNpc* c = selectedNpc();
    if (!c) return;
    if (talkId < 0) {
        const int npc = c->id;
        const int id = addTalk(npc);  // (may move the actors' storage: look it up again)
        if (LevelNpc* again = selectedNpc()) again->talk = id;
        editTalk(id);
        return;
    }
    if (talkId > 0 && !_terrain.level.findTalk(talkId)) return;
    if (c->talk == talkId) return;
    c->talk = talkId;
    handEdited();
}

bool TerrainEditor::setEventCond(const std::string& cond) {
    LevelEvent* e = selectedEvent();
    if (!e) return false;
    const std::string wrong = checkStoryConds(cond);
    if (!wrong.empty()) {
        _ed.showToast(wrong);
        return false;
    }
    if (e->cond != cond) {
        e->cond = cond;
        handEdited();
    }
    return true;
}

// An Interact event: what the player uses to set it off ('n' story actor, 'z' zone, 'd' scenery).
void TerrainEditor::setEventUse(char kind, int id) {
    LevelEvent* e = selectedEvent();
    if (!e || e->when != LevelEvent::When::Interact) return;
    const LevelData& lv = _terrain.level;
    const LevelAction::Target t = kind == 'n'   ? LevelAction::Target::Npc
                                  : kind == 'z' ? LevelAction::Target::Zone
                                  : kind == 'd' ? LevelAction::Target::Decor
                                                : LevelAction::Target::None;
    const bool there = kind == 'n'   ? lv.findNpc(id) != nullptr
                       : kind == 'z' ? lv.findZone(id) != nullptr
                       : kind == 'd' ? _terrain.scenery.decorIndex(id) >= 0
                                     : false;
    if (!there || (e->refKind == t && e->ref == id)) return;
    e->refKind = t;
    e->ref = id;
    handEdited();
}

}  // namespace mech
