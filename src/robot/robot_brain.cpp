#include "robot/robot_brain.h"
#include "robot/robot_design.h"
#include "evolution/network_io.h"
#include "util/key_names.h"
#include <algorithm>
#include <cstdio>
#include <filesystem>

namespace mech {

// ---------------------------------------------------------------------------
// Template
// ---------------------------------------------------------------------------

std::unique_ptr<INetwork> loadControllerNetwork(const std::string& path, const ControllerLayout& layout,
                                                std::string* err) {
    NetworkFileInfo info;
    std::string e;
    auto net = loadNetwork(path, &info, &e);
    if (!net) {
        if (err) *err = e;
        return nullptr;
    }
    if (net->inputCount() != layout.networkInputs() || net->outputCount() != layout.networkOutputs()) {
        if (err)
            *err = path + " has " + std::to_string(net->inputCount()) + " inputs/" +
                   std::to_string(net->outputCount()) + " outputs but its slot needs " +
                   std::to_string(layout.networkInputs()) + "/" + std::to_string(layout.networkOutputs()) +
                   " - retrain it";
        return nullptr;
    }
    if (info.layoutHash && info.layoutHash != layout.hash()) {
        if (err)
            *err = path + " was trained on a different channel layout (items were added, removed or moved "
                          "between subsystems) - retrain it";
        return nullptr;
    }
    return net;
}

bool networkFileExists(const std::string& path) {
    std::error_code ec;
    return !path.empty() && std::filesystem::is_regular_file(path, ec);
}

std::shared_ptr<BrainTemplate> BrainTemplate::classicTemplate() {
    return std::make_shared<BrainTemplate>();
}

std::shared_ptr<BrainTemplate> BrainTemplate::build(const RobotDesign& design, const TrainTarget& target,
                                                    bool withTrainee, std::string* err) {
    auto t = std::make_shared<BrainTemplate>();
    t->target = target;
    const bool mainSingle = target.subsystem == 0 && target.role == TrainTarget::Role::Single;
    if (design.classicController() && mainSingle && withTrainee) return t;  // classic

    std::string e;
    if (!validTrainTarget(design, target, &e)) {
        if (err) *err = "train target: " + e;
        return nullptr;
    }

    t->classic = false;
    const auto fullIn = buildInputLayout(design);
    const auto fullOut = buildOutputLayout(design);
    t->fullOutputs = (int)fullOut.size();

    bool ok = true;
    auto load = [&](const std::string& path, const ControllerLayout& layout, const std::string& what,
                    const char* ifMissing, std::shared_ptr<const INetwork>& out) {
        if (!ok) return;
        if (path.empty()) {
            t->warnings.push_back(what + ": no network file (" + ifMissing + ")");
            return;
        }
        if (!networkFileExists(path)) {
            t->warnings.push_back(what + ": " + path + " not trained yet (" + ifMissing + ")");
            return;
        }
        std::string le;
        auto net = loadControllerNetwork(path, layout, &le);
        if (!net) {
            ok = false;
            if (err) *err = what + ": " + le;
            return;
        }
        out = std::shared_ptr<const INetwork>(std::move(net));
    };

    for (int id : design.subsystemIds()) {
        const DesignSubsystem& s = *design.findSubsystem(id);
        Ctrl c;
        c.subsystem = id;
        c.name = s.name;
        c.switched = s.mode == DesignSubsystem::Mode::Switched;
        c.holdTime = s.holdTime;
        c.signalCount = s.signalCount;
        c.driver = buildControllerLayout(design, id, ControllerRole::Driver, fullIn, fullOut);
        const bool isTarget = target.subsystem == id;
        // When not training, the target's own file runs like any other.
        const bool trainee = withTrainee && isTarget;
        if (!c.switched) {
            if (trainee)
                c.traineeSingle = true;
            else
                load(s.network, c.driver, s.name, "idle", c.single);
        } else {
            c.master = buildControllerLayout(design, id, ControllerRole::Master, fullIn, fullOut);
            const bool trainingSkill = trainee && target.role == TrainTarget::Role::Skill;
            c.skills.resize(s.skills.size());
            for (size_t k = 0; k < s.skills.size(); ++k) {
                c.skillNames.push_back(s.skills[k].name);
                if (trainingSkill) continue;  // the trainee skill runs alone
                load(s.skills[k].network, c.driver, s.name + " skill '" + s.skills[k].name + "'", "idle", c.skills[k]);
            }
            if (trainingSkill)
                c.traineeSkill = target.skill;
            else if (trainee && target.role == TrainTarget::Role::Master)
                c.traineeMaster = true;
            else if (!s.skills.empty())
                load(s.master, c.master, s.name + " master", "runs the first skill only", c.masterNet);
            else
                t->warnings.push_back(s.name + ": switched but has no skills (idle)");
        }
        t->ctrls.push_back(std::move(c));
    }
    if (!ok) return nullptr;

    for (auto& c : t->ctrls) {
        const DesignSubsystem& s = *design.findSubsystem(c.subsystem);
        for (int pid : s.readPeers) {
            int idx = -1;
            for (size_t i = 0; i < t->ctrls.size(); ++i)
                if (t->ctrls[i].subsystem == pid) idx = (int)i;
            c.peerCtrl.push_back(idx);
        }
    }
    return t;
}

std::shared_ptr<BrainTemplate> BrainTemplate::buildTest(const RobotDesign& design, std::string* err) {
    // Nothing is evolved: the target only has to be a valid slot.
    TrainTarget target;
    target.subsystem = 0;
    target.role =
        design.mainSub.mode == DesignSubsystem::Mode::Switched ? TrainTarget::Role::Master : TrainTarget::Role::Single;
    auto t = build(design, target, false, err);
    if (!t) return nullptr;
    // Network files the keys / defaults swap in.
    auto alternate = [&](int subsystem, const std::string& path, const std::string& what) {
        const int ci = t->ctrlIndex(subsystem);
        if (ci < 0 || path.empty() || t->alternateIndex(ci, path) >= 0) return;
        Ctrl& c = t->ctrls[ci];
        std::string e;
        auto net = networkFileExists(path) ? loadControllerNetwork(path, c.driver, &e) : nullptr;
        if (!net) {
            t->warnings.push_back(what + ": " + (e.empty() ? path + " not found" : e));
            return;
        }
        c.alternates.push_back(std::shared_ptr<const INetwork>(std::move(net)));
        c.alternatePaths.push_back(path);
    };
    for (const TestKey& k : design.testKeys)
        if (k.skill.empty()) alternate(k.subsystem, k.network, "test key " + keyName(k.key));
    for (const TestDefault& d : design.testDefaults)
        if (d.kind == TestDefault::Kind::Network) alternate(d.subsystem, d.network, "test default");
    return t;
}

int BrainTemplate::ctrlIndex(int subsystemId) const {
    for (size_t i = 0; i < ctrls.size(); ++i)
        if (ctrls[i].subsystem == subsystemId) return (int)i;
    return -1;
}

int BrainTemplate::alternateIndex(int ctrl, const std::string& path) const {
    if (ctrl < 0 || ctrl >= (int)ctrls.size()) return -1;
    const auto& p = ctrls[ctrl].alternatePaths;
    for (size_t i = 0; i < p.size(); ++i)
        if (p[i] == path) return (int)i;
    return -1;
}

// ---------------------------------------------------------------------------
// Runtime
// ---------------------------------------------------------------------------

void RobotBrain::init(std::shared_ptr<const BrainTemplate> tpl) {
    _tpl = std::move(tpl);
    _rt.clear();
    if (!active()) return;
    _rt.resize(_tpl->ctrls.size());
    for (size_t i = 0; i < _rt.size(); ++i) {
        const auto& c = _tpl->ctrls[i];
        Rt& r = _rt[i];
        if (c.single) r.single = c.single->clone();
        if (c.masterNet) r.master = c.masterNet->clone();
        r.skills.resize(c.skills.size());
        for (size_t k = 0; k < c.skills.size(); ++k)
            if (c.skills[k]) r.skills[k] = c.skills[k]->clone();
        for (const auto& a : c.alternates) r.alts.push_back(a->clone());
        r.active = c.traineeSkill >= 0 ? c.traineeSkill : 0;
        r.since = c.holdTime;  // the master may pick immediately
        r.signals.assign(std::max(0, c.signalCount), 0.0);
    }
    _prevSignals.assign(_rt.size(), {});
    _prevActive.assign(_rt.size(), -1);
}

int RobotBrain::activeSkill(int subsystemId) const {
    if (!active()) return -1;
    for (size_t i = 0; i < _rt.size(); ++i)
        if (_tpl->ctrls[i].subsystem == subsystemId) return _tpl->ctrls[i].switched ? _rt[i].active : -1;
    return -1;
}

void RobotBrain::setOverrides(const std::vector<Override>& o) {
    for (size_t i = 0; i < _rt.size(); ++i) {
        Override v = i < o.size() ? o[i] : Override{};
        const auto& c = _tpl->ctrls[i];
        if (v.alt >= (int)_rt[i].alts.size()) v.alt = -1;
        if (!c.switched || c.traineeSkill >= 0 || v.skill >= (int)c.skills.size()) v.skill = -1;
        _rt[i].ovr = v;
    }
}

RobotBrain::Override RobotBrain::overrideOf(int subsystemId) const {
    if (!active()) return Override{};
    const int i = _tpl->ctrlIndex(subsystemId);
    return i >= 0 ? _rt[i].ovr : Override{};
}

std::vector<double> RobotBrain::step(const std::vector<double>& fullIn, double dt, INetwork* trainee) {
    const BrainTemplate& T = *_tpl;
    _out.assign(T.fullOutputs, 0.0);
    // Peers are read as they were at the end of the previous step, so the
    // evaluation order of the controllers does not matter.
    for (size_t i = 0; i < _rt.size(); ++i) {
        _prevSignals[i] = _rt[i].signals;
        _prevActive[i] = T.ctrls[i].switched ? _rt[i].active : -1;
    }

    auto gather = [&](const ControllerLayout& L, const BrainTemplate::Ctrl& c, const Rt& r, std::vector<double>& v) {
        v.clear();
        for (int idx : L.inIdx) v.push_back(idx < (int)fullIn.size() ? fullIn[idx] : 0.0);
        for (const auto& ch : L.extraIn) {
            double x = 0.0;
            switch (ch.kind) {
                case InputChannel::Kind::PeerSignal:
                case InputChannel::Kind::PeerSkill: {
                    int p = -1;
                    for (size_t i = 0; i < T.ctrls.size(); ++i)
                        if (T.ctrls[i].subsystem == ch.index) p = (int)i;
                    if (p < 0) break;
                    if (ch.kind == InputChannel::Kind::PeerSignal)
                        x = ch.sub < (int)_prevSignals[p].size() ? _prevSignals[p][ch.sub] : 0.0;
                    else
                        x = _prevActive[p] == ch.sub ? 1.0 : 0.0;
                    break;
                }
                case InputChannel::Kind::SkillActive: x = r.active == ch.sub ? 1.0 : 0.0; break;
                case InputChannel::Kind::SkillTime:
                    x = c.holdTime > 0 ? std::min(1.0, r.since / c.holdTime) : 1.0;
                    break;
                default: break;
            }
            v.push_back(x);
        }
    };

    std::vector<double> netIn;
    for (size_t i = 0; i < _rt.size(); ++i) {
        const auto& c = T.ctrls[i];
        Rt& r = _rt[i];
        INetwork* drv = nullptr;
        if (r.ovr.idle) {
            // Test drive: nothing drives this controller.
        } else if (r.ovr.alt >= 0) {
            drv = r.alts[r.ovr.alt].get();  // test drive: another file drives this controller
        } else if (r.ovr.skill >= 0) {
            // Test drive: the key picks the skill instead of the master.
            if (r.ovr.skill != r.active) {
                r.active = r.ovr.skill;
                r.since = 0.0;
            }
            drv = r.skills[r.active].get();
        } else if (!c.switched) {
            drv = c.traineeSingle ? trainee : r.single.get();
        } else if (c.traineeSkill >= 0) {
            drv = trainee;
            r.active = c.traineeSkill;
        } else {
            const int K = (int)r.skills.size();
            INetwork* m = c.traineeMaster ? trainee : r.master.get();
            if (m && K > 0) {
                gather(c.master, c, r, netIn);
                netIn.resize(m->inputCount(), 0.0);
                const auto scores = m->compute(netIn);
                const int n = std::min<int>(K, (int)scores.size());
                int best = 0;
                for (int k = 1; k < n; ++k)
                    if (scores[k] > scores[best]) best = k;
                if (n > 0 && best != r.active && r.since >= c.holdTime) {
                    r.active = best;
                    r.since = 0.0;
                }
            }
            if (r.active >= K) r.active = 0;
            drv = K > 0 ? r.skills[r.active].get() : nullptr;
        }
        r.since += dt;

        std::fill(r.signals.begin(), r.signals.end(), 0.0);
        if (!drv) continue;
        gather(c.driver, c, r, netIn);
        netIn.resize(drv->inputCount(), 0.0);
        const auto o = drv->compute(netIn);
        const size_t nOut = c.driver.outIdx.size();
        for (size_t j = 0; j < nOut && j < o.size(); ++j) _out[c.driver.outIdx[j]] = o[j];
        for (size_t k = 0; k < r.signals.size() && nOut + k < o.size(); ++k) r.signals[k] = o[nOut + k];
    }
    return _out;
}

}  // namespace mech
