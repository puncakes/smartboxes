#include "terrain/level_progress.h"
#include <algorithm>
#include <cmath>

namespace mech {

const char* loseReasonName(LevelProgress::LoseReason r) {
    switch (r) {
        case LevelProgress::LoseReason::Fell: return "fell";
        case LevelProgress::LoseReason::Hazard: return "hazard";
        case LevelProgress::LoseReason::Timeout: return "timeout";
        case LevelProgress::LoseReason::Destroyed: return "destroyed";
        case LevelProgress::LoseReason::CargoLost: return "cargo";
        case LevelProgress::LoseReason::None: break;
    }
    return "";
}

void LevelProgress::begin(const LevelData& level, double killY, Vec2 chestPos) {
    *this = LevelProgress{};
    if (level.empty()) return;
    _level = level;
    _active = true;
    _killY = killY;
    _required = level.requiredCount();
    _collected.assign(level.items.size(), 0);
    _done.assign(level.objectives.size(), 0);
    _dwell.assign(level.objectives.size(), 0.0);
    for (const LevelEnemy& e : level.enemies) {
        _enemyHp.push_back(e.hp);
        _enemyCool.push_back(e.cooldown);
        _enemyHpTotal += e.hp;
    }
    for (const LevelProp& p : level.props) {
        _propPos.push_back(p.pos);
        _propAngle.push_back(0.0);
        _propHp.push_back(p.kind == LevelProp::Kind::Crate ? p.hp : 0.0);
        _propAlive.push_back(1);
        _doorOpen.push_back(0);
        if (p.kind == LevelProp::Kind::Crate) ++_cratesAlive;
    }
    updateTarget(chestPos);
}

void LevelProgress::win() {
    _outcome = Outcome::Won;
    _hasTarget = false;
    _hasWaypoint = false;
}

void LevelProgress::setPropPose(size_t i, Vec2 pos, double angle) {
    if (i >= _propPos.size()) return;
    _propPos[i] = pos;
    _propAngle[i] = angle;
}

void LevelProgress::loseCrate(size_t i) {
    if (!_propAlive[i] || _level.props[i].kind != LevelProp::Kind::Crate) return;
    _propAlive[i] = 0;
    --_cratesAlive;
}

void LevelProgress::damageProp(size_t i, double damage) {
    if (!_active || _outcome != Outcome::Running || i >= _propHp.size()) return;
    if (!_propAlive[i] || _propHp[i] <= 0.0 || damage <= 0.0) return;  // hp 0 = cannot be destroyed
    _propHp[i] -= damage;
    if (_propHp[i] <= 1e-9) {
        _propHp[i] = 0.0;
        loseCrate(i);
    }
}

Vec2 LevelProgress::propGoal(size_t i) const {
    const LevelProp& p = _level.props[i];
    switch (p.kind) {
        case LevelProp::Kind::Platform: return p.posAt(_time);
        case LevelProp::Kind::Door: return _doorOpen[i] ? p.pos + p.travel : p.pos;
        case LevelProp::Kind::Crate: break;
    }
    return _propPos[i];
}

int LevelProgress::cratesIn(const LevelZone& zone) const {
    int n = 0;
    for (size_t i = 0; i < _level.props.size(); ++i)
        if (_propAlive[i] && _level.props[i].kind == LevelProp::Kind::Crate && zone.contains(_propPos[i])) ++n;
    return n;
}

bool LevelProgress::zonePressed(const LevelZone& zone, Vec2 chestPos) const {
    return zone.contains(chestPos) || cratesIn(zone) > 0;
}

int LevelProgress::nearestCrate(Vec2 from, const LevelZone& outside) const {
    int best = -1;
    double bestD = 0.0;
    for (size_t i = 0; i < _level.props.size(); ++i) {
        if (!_propAlive[i] || _level.props[i].kind != LevelProp::Kind::Crate || outside.contains(_propPos[i])) continue;
        const double d = (_propPos[i] - from).lengthSq();
        if (best < 0 || d < bestD) {
            best = (int)i;
            bestD = d;
        }
    }
    return best;
}

void LevelProgress::settleProtect() {
    for (size_t i = 0; i < _level.objectives.size(); ++i) {
        const LevelObjective& o = _level.objectives[i];
        if (o.type == LevelObjective::Type::Protect && !_done[i]) _done[i] = _cratesAlive >= _level.cratesNeeded(o);
    }
}

bool LevelProgress::onlyProtectLeft() const {
    bool any = false;
    for (size_t i = 0; i < _level.objectives.size(); ++i) {
        const LevelObjective& o = _level.objectives[i];
        if (o.optional || _done[i]) continue;
        if (o.type != LevelObjective::Type::Protect) return false;
        any = true;
    }
    return any;
}

// The clock ran out: a win if the cargo was all that still had to hold, else a loss.
void LevelProgress::clockRanOut() {
    if (onlyProtectLeft()) {
        settleProtect();
        if (requiredDone() >= _required) return win();
    }
    lose(LoseReason::Timeout);
}

int LevelProgress::requiredDone() const {
    int n = 0;
    for (size_t i = 0; i < _done.size(); ++i)
        if (_done[i] && !_level.objectives[i].optional) ++n;
    return n;
}

void LevelProgress::lose(LoseReason why) {
    _outcome = Outcome::Lost;
    _reason = why;
    _hasTarget = false;
    _hasWaypoint = false;
}

void LevelProgress::setWaypoint(Vec2 p) {
    if (!_active || _outcome != Outcome::Running) return;
    _hasWaypoint = true;
    _waypoint = p;
}

void LevelProgress::timeOut() {
    if (_active && _outcome == Outcome::Running) clockRanOut();
}

int LevelProgress::nearestItem(Vec2 from) const {
    int best = -1;
    double bestD = 0.0;
    for (size_t i = 0; i < _level.items.size(); ++i) {
        if (_collected[i]) continue;
        const double d = (_level.items[i].pos - from).lengthSq();
        if (best < 0 || d < bestD) {
            best = (int)i;
            bestD = d;
        }
    }
    return best;
}

int LevelProgress::nearestEnemy(Vec2 from) const {
    int best = -1;
    double bestD = 0.0;
    for (size_t i = 0; i < _enemyHp.size(); ++i) {
        if (_enemyHp[i] <= 0.0) continue;
        const double d = (enemyPos(i) - from).lengthSq();
        if (best < 0 || d < bestD) {
            best = (int)i;
            bestD = d;
        }
    }
    return best;
}

double LevelProgress::enemyOnRay(Vec2 from, Vec2 dir, double maxDist, int* index) const {
    double best = -1.0;
    for (size_t i = 0; i < _enemyHp.size(); ++i) {
        if (_enemyHp[i] <= 0.0) continue;
        // Ray against the enemy's circle: first intersection along dir.
        const Vec2 to = enemyPos(i) - from;
        const double r = _level.enemies[i].radius, along = Vec2::dot(to, dir);
        const double off2 = to.lengthSq() - along * along;
        if (off2 > r * r) continue;
        const double half = std::sqrt(r * r - off2);
        double d = along - half;
        if (d < 0.0) d = along + half >= 0.0 ? 0.0 : -1.0;  // the muzzle is inside it / it is behind
        if (d < 0.0 || d > maxDist) continue;
        if (best < 0.0 || d < best) {
            best = d;
            if (index) *index = (int)i;
        }
    }
    return best;
}

void LevelProgress::damageEnemy(int i, double damage) {
    if (!_active || _outcome != Outcome::Running || i < 0 || i >= (int)_enemyHp.size()) return;
    if (_enemyHp[i] <= 0.0 || damage <= 0.0) return;
    const double dealt = std::min(damage, _enemyHp[i]);
    _enemyHp[i] -= dealt;
    _damageDealt += dealt;
    if (_enemyHp[i] <= 1e-9) {
        _enemyHp[i] = 0.0;
        ++_destroyed;
    }
}

bool LevelProgress::enemyReady(size_t i) const {
    return _outcome == Outcome::Running && i < _enemyHp.size() && _enemyHp[i] > 0.0 && _level.enemies[i].shoots() &&
           _enemyCool[i] <= 1e-9;
}

void LevelProgress::enemyFired(size_t i) {
    if (i < _enemyCool.size()) _enemyCool[i] = _level.enemies[i].cooldown;
}

void LevelProgress::robotDestroyed() {
    if (_active && _outcome == Outcome::Running) lose(LoseReason::Destroyed);
}

int LevelProgress::airStrike(Vec2 at) {
    if (!_active || _outcome != Outcome::Running) return 0;
    _strikePos = at;
    _strikeTime = _time;
    int hit = 0;
    for (size_t i = 0; i < _enemyHp.size(); ++i) {
        if (_enemyHp[i] <= 0.0) continue;
        const double reach = kAirStrikeRadius + _level.enemies[i].radius;
        if ((enemyPos(i) - at).lengthSq() > reach * reach) continue;
        damageEnemy((int)i, kAirStrikeDamage);
        ++hit;
    }
    return hit;
}

void LevelProgress::updateObjectives(double dt, Vec2 chestPos) {
    // Sequential levels: an objective is open once every required one before it is done.
    bool open = true;
    for (size_t i = 0; i < _level.objectives.size(); ++i) {
        const LevelObjective& o = _level.objectives[i];
        if (!_done[i] && (open || !_level.sequential)) {
            const LevelZone* zone = o.usesZone() ? _level.findZone(o.zoneId) : nullptr;
            switch (o.type) {
                case LevelObjective::Type::ReachZone: _done[i] = zone && zone->contains(chestPos); break;
                case LevelObjective::Type::StayInZone:
                    _dwell[i] = zone && zone->contains(chestPos) ? _dwell[i] + dt : 0.0;
                    _done[i] = zone && _dwell[i] >= o.seconds - 1e-9;
                    break;
                case LevelObjective::Type::CollectItems: _done[i] = _collectedCount >= _level.itemsNeeded(o); break;
                case LevelObjective::Type::Survive: _done[i] = _time >= o.seconds - 1e-9; break;
                case LevelObjective::Type::DestroyEnemies: _done[i] = _destroyed >= _level.enemiesNeeded(o); break;
                case LevelObjective::Type::Deliver: _done[i] = zone && cratesIn(*zone) >= _level.cratesNeeded(o); break;
                case LevelObjective::Type::Protect: break;  // holds until the end: settled below
            }
        }
        if (!_done[i] && !o.optional && o.type != LevelObjective::Type::Protect) open = false;
    }
    // Protect objectives are decided once everything else that is required is done.
    int others = 0;
    bool rest = true;
    for (size_t i = 0; i < _level.objectives.size(); ++i) {
        const LevelObjective& o = _level.objectives[i];
        if (o.optional || o.type == LevelObjective::Type::Protect) continue;
        ++others;
        rest = rest && _done[i];
    }
    if (others > 0 && rest) settleProtect();
}

void LevelProgress::updateTarget(Vec2 chestPos) {
    // The objective being worked on: the first open required one that has somewhere to go
    // (a sequential level never looks past the first open one).
    int cur = -1;
    for (size_t i = 0; i < _level.objectives.size(); ++i) {
        const LevelObjective& o = _level.objectives[i];
        if (_done[i] || o.optional || o.type == LevelObjective::Type::Protect) continue;
        if (cur < 0) cur = (int)i;
        if (_level.sequential) break;
        if (o.type != LevelObjective::Type::Survive) {
            cur = (int)i;
            break;
        }
    }

    _hasTarget = false;
    int key = -1;
    const LevelObjective* o = cur >= 0 ? &_level.objectives[cur] : nullptr;
    const LevelZone* zone = o && o->usesZone() ? _level.findZone(o->zoneId) : nullptr;
    // Items are worth going to for a Collect objective, and on a course that has no objectives.
    const bool wantItem = o ? o->type == LevelObjective::Type::CollectItems : _level.objectives.empty();
    // Deliver: go to the nearest crate that is not there yet, then (once at it) to the zone, so a
    // robot that follows the compass ends up pushing the crate the right way.
    int crate = -1;
    if (zone && o->type == LevelObjective::Type::Deliver) crate = nearestCrate(chestPos, *zone);
    if (crate >= 0) {
        const LevelProp& p = _level.props[crate];
        const bool atCrate = (_propPos[crate] - chestPos).length() <= 0.5 * std::max(p.w, p.h) + kDeliverReach;
        _hasTarget = true;
        _target = atCrate ? zone->pos : _propPos[crate];
        key = cur * 4096 + 3072 + crate;
    } else if (zone) {
        _hasTarget = true;
        _target = zone->pos;
        key = cur * 4096;
    } else if (wantItem) {
        const int it = nearestItem(chestPos);
        if (it >= 0) {
            _hasTarget = true;
            _target = _level.items[it].pos;
            key = std::max(cur, 0) * 4096 + 1 + it;
        }
    }
    // Enemies are worth going to for a Destroy objective, and on a course without objectives
    // once its items are gone.
    int foe = -1;
    if (o ? o->type == LevelObjective::Type::DestroyEnemies : !_hasTarget && _level.objectives.empty()) {
        foe = nearestEnemy(chestPos);
        if (foe >= 0) {
            _hasTarget = true;
            _target = enemyPos(foe);
            key = std::max(cur, 0) * 4096 + 2048 + foe;
        }
    }
    // How worn down the targeted enemy is: the dense part of fighting it.
    const double worn = foe >= 0 ? 1.0 - _enemyHp[foe] / std::max(1e-9, _level.enemies[foe].hp) : 0.0;

    // A Deliver leg is measured to the crate, whichever way the compass points.
    const double dist = crate >= 0 ? (_propPos[crate] - chestPos).length() : _hasTarget ? (_target - chestPos).length() : 0.0;
    if (key != _targetKey) {  // a new leg starts here
        _targetKey = key;
        _legStart = std::max(dist, 1e-6);
    }
    const double closeness = _hasTarget ? std::clamp(1.0 - dist / _legStart, 0.0, 1.0) : 0.0;

    double value = 0.0;
    if (o && _required > 0) {
        double part = 0.0;
        switch (o->type) {
            case LevelObjective::Type::ReachZone: part = closeness; break;
            case LevelObjective::Type::StayInZone: {
                const bool inside = zone && zone->contains(chestPos);
                const double served = o->seconds > 1e-9 ? std::min(1.0, _dwell[cur] / o->seconds) : 1.0;
                part = 0.5 * (inside ? 1.0 : closeness) + 0.5 * served;
                break;
            }
            case LevelObjective::Type::CollectItems: {
                const int need = _level.itemsNeeded(*o);
                part = need > 0 ? (std::min(_collectedCount, need) + closeness) / need : 1.0;
                break;
            }
            case LevelObjective::Type::Survive: part = o->seconds > 1e-9 ? std::min(1.0, _time / o->seconds) : 1.0; break;
            case LevelObjective::Type::DestroyEnemies: {
                const int need = _level.enemiesNeeded(*o);
                part = need > 0 ? (std::min(_destroyed, need) + 0.3 * closeness + 0.7 * worn) / need : 1.0;
                break;
            }
            case LevelObjective::Type::Deliver: {
                // Crates there + getting to the next one + how far that one has been hauled.
                const int need = _level.cratesNeeded(*o);
                double hauled = 0.0;
                if (crate >= 0) {
                    const double start = std::max(1e-6, (_level.props[crate].pos - zone->pos).length());
                    hauled = std::clamp(1.0 - (_propPos[crate] - zone->pos).length() / start, 0.0, 1.0);
                }
                const int there = zone ? cratesIn(*zone) : 0;
                part = need > 0 ? (std::min(there, need) + 0.3 * closeness + 0.7 * hauled) / need : 1.0;
                break;
            }
            case LevelObjective::Type::Protect: break;  // never the current objective
        }
        value = (requiredDone() + std::min(part, 1.0)) / _required;
    } else if (_required > 0 && onlyProtectLeft()) {
        // Only the cargo still has to hold: the clock is the progress.
        const double clock = _level.timeLimit > 1e-9 ? std::min(1.0, _time / _level.timeLimit) : 0.0;
        value = (requiredDone() + clock) / _required;
    } else if (_required > 0) {
        value = 1.0;  // every required objective is done
    } else if (!_level.items.empty() && foe < 0 && _destroyed == 0) {
        value = (_collectedCount + closeness) / (double)(_level.items.size() + _level.enemies.size());
    } else if (!_level.enemies.empty()) {
        // Course without objectives: items first, then its enemies.
        const double fight = foe >= 0 ? 0.3 * closeness + 0.7 * worn : 0.0;
        value = (_collectedCount + _destroyed + fight) / (double)(_level.items.size() + _level.enemies.size());
    }
    _progress = std::max(_progress, std::min(value, 1.0));
}

void LevelProgress::step(double dt, Vec2 chestPos, const std::vector<LevelProbe>& parts) {
    if (!_active || _outcome != Outcome::Running) return;
    _time += dt;
    for (double& c : _enemyCool) c = std::max(0.0, c - dt);

    for (size_t i = 0; i < _level.items.size(); ++i) {
        if (_collected[i]) continue;
        const LevelItem& it = _level.items[i];
        for (const LevelProbe& p : parts) {
            const double reach = p.radius + it.radius;
            if ((p.pos - it.pos).lengthSq() <= reach * reach) {
                _collected[i] = 1;
                ++_collectedCount;
                break;
            }
        }
    }

    if (_hasWaypoint) {
        for (const LevelProbe& p : parts) {
            const double reach = p.radius + kWaypointRadius;
            if ((p.pos - _waypoint).lengthSq() <= reach * reach) {
                _hasWaypoint = false;
                break;
            }
        }
    }

    // Crates that fell out of the level are lost; doors follow their switch zones.
    for (size_t i = 0; i < _level.props.size(); ++i) {
        const LevelProp& p = _level.props[i];
        if (p.kind == LevelProp::Kind::Crate && _propAlive[i] && _propPos[i].y < _killY) loseCrate(i);
    }
    for (size_t i = 0; i < _level.props.size(); ++i) {
        const LevelProp& p = _level.props[i];
        if (p.kind != LevelProp::Kind::Door) continue;
        const LevelZone* sw = _level.findZone(p.zoneId);
        _doorOpen[i] = (sw && zonePressed(*sw, chestPos)) || (p.latch && _doorOpen[i]);
    }
    // Cargo an objective needs to win cannot be replaced.
    for (size_t i = 0; i < _level.objectives.size(); ++i) {
        const LevelObjective& o = _level.objectives[i];
        const bool cargo = o.type == LevelObjective::Type::Deliver || o.type == LevelObjective::Type::Protect;
        if (cargo && !o.optional && !_done[i] && _cratesAlive < _level.cratesNeeded(o)) return lose(LoseReason::CargoLost);
    }

    if (chestPos.y < _killY) return lose(LoseReason::Fell);
    for (size_t i = 0; i < _level.zones.size(); ++i) {
        const LevelZone& z = _level.zones[i];
        if (!z.contains(chestPos)) continue;
        if (z.kind == LevelZone::Kind::Hazard) return lose(LoseReason::Hazard);
        if (z.kind == LevelZone::Kind::Checkpoint) _checkpoint = (int)i;
    }

    updateObjectives(dt, chestPos);
    updateTarget(chestPos);
    if (_required > 0 && requiredDone() >= _required) {
        win();
    } else if (_level.timeLimit > 0.0 && _time >= _level.timeLimit + _extraTime - 1e-9) {
        clockRanOut();
    }
}

}  // namespace mech
