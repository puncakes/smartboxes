#include "neat_genome.h"
#include "mech_math.h"
#include <algorithm>
#include <cassert>
#include <unordered_set>
#include <unordered_map>
#include <stack>
#include <cmath>
#include <mutex>

namespace mech {

// ---------- shared static state ----------
int NEATGenome::CurrentInnovation = 0;
std::unordered_map<ConnectionKey, int, ConnectionKeyHash> NEATGenome::ConnectionHistory;
std::unordered_map<int, NodeGeneRecord> NEATGenome::NodeHistory;

// The innovation registry above is process-wide; concurrent training sessions
// (editor background threads) mutate genomes at the same time, so every access
// goes through this lock. Recursive: mutateAddConnection -> mutateCreateConnection.
static std::recursive_mutex& innovationMutex() {
    static std::recursive_mutex m;
    return m;
}

// ---------- helpers ----------
// Both lists are sorted by innovation id, so binary search. lower_bound returns
// the first match, i.e. the same index a front-to-back linear scan would.
int NEATGenome::findNodeByInnovation(int innovationIndex) const {
    auto it = std::lower_bound(nodeList.begin(), nodeList.end(), innovationIndex,
                               [](const NodeGene& n, int id) { return n.innovationIndex < id; });
    if (it == nodeList.end() || it->innovationIndex != innovationIndex) return -1;
    return (int)(it - nodeList.begin());
}

int NEATGenome::findConnectionByInnovation(int innovationIndex) const {
    auto it = std::lower_bound(connectionList.begin(), connectionList.end(), innovationIndex,
                               [](const ConnectionGene& c, int id) { return c.innovationIndex < id; });
    if (it == connectionList.end() || it->innovationIndex != innovationIndex) return -1;
    return (int)(it - connectionList.begin());
}

// ---------- constructors ----------
NEATGenome::NEATGenome(int numInputs, int numOutputs) : inputCount(numInputs), outputCount(numOutputs) {
    initialize();
}

NEATGenome::NEATGenome(std::vector<NodeGene> nodes, std::vector<ConnectionGene> conns, int numInputs, int numOutputs)
    : inputCount(numInputs), outputCount(numOutputs), nodeList(std::move(nodes)), connectionList(std::move(conns)),
      _compiledDirty(true) {
    std::sort(nodeList.begin(), nodeList.end());
    std::sort(connectionList.begin(), connectionList.end());
    createNetworkLayers();
}

void NEATGenome::initialize() {
    std::lock_guard<std::recursive_mutex> innovationLock(innovationMutex());
    // Input nodes
    for (int i = 0; i < inputCount; i++) {
        NodeGene n = createNodeGene(CurrentInnovation++, NodeType::Input);
        nodeList.push_back(n);
    }

    // Bias node
    NodeGene biasNode = createNodeGene(CurrentInnovation++, NodeType::Bias);
    nodeList.push_back(biasNode);

    // Output nodes
    for (int i = 0; i < outputCount; i++) {
        NodeGene n = createNodeGene(CurrentInnovation++, NodeType::Output);
        nodeList.push_back(n);
    }

    // Connect all inputs to all outputs (base network) — Xavier scaled to avoid tanh saturation
    double limit = std::sqrt(6.0 / std::max(1, inputCount + outputCount));
    for (int i = 0; i < inputCount; i++) {
        for (int j = 0; j < outputCount; j++) {
            ConnectionGene cg;
            cg.innovationIndex = CurrentInnovation++;
            cg.enabled = true;
            cg.weight = (rng.nextDouble() * 2.0 - 1.0) * limit;
            cg.srcInnovationIndex = nodeList[i].innovationIndex;
            cg.destInnovationIndex = nodeList[inputCount + BiasCount + j].innovationIndex;
            connectionList.push_back(cg);
            // Link adjacency for depth calc and compiled network
            nodeList[i].outputConnections.push_back(cg.innovationIndex);
            nodeList[inputCount + BiasCount + j].inputConnections.push_back(cg.innovationIndex);

            ConnectionKey key{cg.srcInnovationIndex, cg.destInnovationIndex};
            ConnectionHistory[key] = cg.innovationIndex;
        }
    }
    // Connect bias to outputs as well (gives outputs a learnable offset)
    int biasIdx = inputCount;
    for (int j = 0; j < outputCount; j++) {
        ConnectionGene cg;
        cg.innovationIndex = CurrentInnovation++;
        cg.enabled = true;
        cg.weight = (rng.nextDouble() * 2.0 - 1.0) * limit;
        cg.srcInnovationIndex = nodeList[biasIdx].innovationIndex;
        cg.destInnovationIndex = nodeList[inputCount + BiasCount + j].innovationIndex;
        connectionList.push_back(cg);
        nodeList[biasIdx].outputConnections.push_back(cg.innovationIndex);
        nodeList[inputCount + BiasCount + j].inputConnections.push_back(cg.innovationIndex);
        ConnectionKey key{cg.srcInnovationIndex, cg.destInnovationIndex};
        ConnectionHistory[key] = cg.innovationIndex;
    }

    std::sort(nodeList.begin(), nodeList.end());
    std::sort(connectionList.begin(), connectionList.end());
    createNetworkLayers();
}

void NEATGenome::claimFreshInnovations() {
    std::lock_guard<std::recursive_mutex> innovationLock(innovationMutex());
    std::vector<int> ids;
    ids.reserve(nodeList.size() + connectionList.size());
    for (const auto& n : nodeList) ids.push_back(n.innovationIndex);
    for (const auto& c : connectionList) ids.push_back(c.innovationIndex);
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());

    // Monotonic old -> new mapping keeps both lists sorted and indices stable,
    // so networkLayers stays valid.
    std::unordered_map<int, int> remap;
    remap.reserve(ids.size());
    for (int id : ids) remap[id] = CurrentInnovation++;

    for (auto& n : nodeList) {
        n.innovationIndex = remap[n.innovationIndex];
        for (int& c : n.inputConnections) c = remap[c];
        for (int& c : n.outputConnections) c = remap[c];
    }
    for (auto& c : connectionList) {
        c.innovationIndex = remap[c.innovationIndex];
        c.srcInnovationIndex = remap[c.srcInnovationIndex];
        c.destInnovationIndex = remap[c.destInnovationIndex];
        ConnectionHistory[ConnectionKey{c.srcInnovationIndex, c.destInnovationIndex}] = c.innovationIndex;
    }
    _compiledDirty = true;
}

NodeGene NEATGenome::createNodeGene(int innovationIndex, NodeType type) {
    NodeGene n;
    n.innovationIndex = innovationIndex;
    n.type = type;
    n.activationSum = 0.0;
    return n;
}

void NEATGenome::createNetworkLayers() {
    assert(std::is_sorted(nodeList.begin(), nodeList.end()));
    assert(std::is_sorted(connectionList.begin(), connectionList.end()));
    std::vector<int> depths(nodeList.size(), 0);
    // state: 0 = unvisited, 1 = on recursion stack, 2 = fully processed (cycle-safe)
    std::vector<int> state(nodeList.size(), 0);

    int depthSize = inputCount + BiasCount;
    for (int i = 0; i < depthSize; i++) {
        if (i >= 0 && i < (int)nodeList.size()) findDepth(depths, state, i, 0);
    }

    networkLayers.clear();
    for (size_t i = 0; i < nodeList.size(); i++) {
        int d = depths[i];
        if (d >= (int)networkLayers.size()) networkLayers.resize(d + 1);
        networkLayers[d].nodeIndices.push_back((int)i);
    }
}

void NEATGenome::findDepth(std::vector<int>& depths, std::vector<int>& state, int nodeIdx, int depth) {
    // bounds guard
    if (nodeIdx < 0 || nodeIdx >= (int)nodeList.size()) return;

    if (state[nodeIdx] == 2) return;  // already fully processed
    if (state[nodeIdx] == 1) return;  // cycle detected — stop recursing

    state[nodeIdx] = 1;  // mark as visiting

    if (depth > depths[nodeIdx]) depths[nodeIdx] = depth;

    const NodeGene& n = nodeList[nodeIdx];
    for (int connIdx : n.outputConnections) {
        int connPos = findConnectionByInnovation(connIdx);
        if (connPos < 0) continue;
        int destInnovation = connectionList[connPos].destInnovationIndex;
        int destIdx = findNodeByInnovation(destInnovation);
        if (destIdx >= 0) findDepth(depths, state, destIdx, depth + 1);
    }

    state[nodeIdx] = 2;  // done
}

// ---------- compiled network ----------
// Flattens the layered network into _evalSteps + edge arrays. Evaluation order,
// edge order and skip rules match the original per-call evaluation exactly, so
// sums are accumulated in the same order (bit-identical outputs):
//   - layer 0: Input nodes take their input value; every other node in layer 0
//     (bias, or nodes unreachable from the inputs) is 1.0
//   - other layers: tanh(sum of enabled incoming connections whose source node
//     exists), in the node's inputConnections order
void NEATGenome::buildCompiledNetwork() {
    _evalSteps.clear();
    _inSrc.clear();
    _inW.clear();

    for (size_t layer = 0; layer < networkLayers.size(); ++layer) {
        for (int nodeIdx : networkLayers[layer].nodeIndices) {
            const NodeGene& node = nodeList[nodeIdx];
            if (layer == 0) {
                if (node.type == NodeType::Input) {
                    int inputIdx = -1;
                    for (int i = 0; i < inputCount; ++i)
                        if (nodeList[i].innovationIndex == node.innovationIndex) {
                            inputIdx = i;
                            break;
                        }
                    _evalSteps.push_back({nodeIdx, kInput, inputIdx, 0});
                } else {
                    _evalSteps.push_back({nodeIdx, kConst1, 0, 0});
                }
                continue;
            }
            const int start = (int)_inSrc.size();
            for (int connInnov : node.inputConnections) {
                const int connPos = findConnectionByInnovation(connInnov);
                if (connPos < 0) continue;
                const ConnectionGene& cg = connectionList[connPos];
                if (!cg.enabled) continue;
                const int srcIdx = findNodeByInnovation(cg.srcInnovationIndex);
                if (srcIdx < 0) continue;
                _inSrc.push_back(srcIdx);
                _inW.push_back(cg.weight);
            }
            _evalSteps.push_back({nodeIdx, kSum, start, (int)_inSrc.size()});
        }
    }

    _outputNodeIdx.clear();
    _outputNodeIdx.reserve(outputCount);
    for (int i = 0; i < outputCount; i++) {
        int nodeIdx = inputCount + BiasCount + i;
        if (nodeIdx >= 0 && nodeIdx < (int)nodeList.size())
            _outputNodeIdx.push_back(nodeIdx);
        else
            _outputNodeIdx.push_back(-1);
    }

    _compiledDirty = false;
}

std::vector<double> NEATGenome::compute(const std::vector<double>& input) const {
    if (_compiledDirty) const_cast<NEATGenome*>(this)->buildCompiledNetwork();

    auto& activation = _activationBuf;
    activation.assign(nodeList.size(), 0.0);
    double* act = activation.data();
    const int* src = _inSrc.data();
    const double* w = _inW.data();
    const int nInput = (int)input.size();

    for (const EvalStep& st : _evalSteps) {
        switch (st.kind) {
            case kInput: act[st.nodeIdx] = (st.arg >= 0 && st.arg < nInput) ? input[st.arg] : 0.0; break;
            case kConst1: act[st.nodeIdx] = 1.0; break;
            default: {
                double sum = 0.0;
                for (int e = st.arg; e < st.end; ++e) sum += act[src[e]] * w[e];
                act[st.nodeIdx] = tanh_fast(sum);
            }
        }
    }

    std::vector<double> output(outputCount);
    for (int i = 0; i < outputCount; ++i) {
        const int ni = _outputNodeIdx[i];
        output[i] = (ni >= 0 && ni < (int)activation.size()) ? activation[ni] : 0.0;
    }
    return output;
}

// ---------- mutation ----------
void NEATGenome::randomize() {
    double limit = std::sqrt(6.0 / std::max(1, inputCount + outputCount));
    for (auto& cg : connectionList) cg.weight = (rng.nextDouble() * 2.0 - 1.0) * limit;
    _compiledDirty = true;
}

bool NEATGenome::mutateWeights() {
    bool mutated = false;
    for (auto& cg : connectionList) {
        if (rng.nextDouble() < 0.2) {  // PerturbChance
            cg.weight += ((rng.nextDouble() * 2.0) - 1.0) * 0.2;  // PerturbAmount
            mutated = true;
        }
    }
    if (!mutated && !connectionList.empty()) {
        int idx = rng.nextInt(0, (int)connectionList.size());
        connectionList[idx].weight += ((rng.nextDouble() * 2.0) - 1.0) * 0.2;
    }
    return true;
}

bool NEATGenome::mutateAddNode() {
    std::lock_guard<std::recursive_mutex> innovationLock(innovationMutex());
    if (connectionList.empty()) return false;

    int index = rng.nextInt(0, (int)connectionList.size());
    ConnectionGene connectionToReplace = connectionList[index];
    connectionList.erase(connectionList.begin() + index);

    int nodeInnovationId = -1;
    int srcInnovationId = -1;
    int destInnovationId = -1;

    bool reuseIds = false;
    bool recordHistory = false;
    auto nit = NodeHistory.find(connectionToReplace.innovationIndex);
    if (nit != NodeHistory.end()) {
        const NodeGeneRecord& ngr = nit->second;
        bool hasNode = findNodeByInnovation(ngr.addedNodeId) >= 0;
        bool hasInConn = findConnectionByInnovation(ngr.addedInputConnectionId) >= 0;
        bool hasOutConn = findConnectionByInnovation(ngr.addedOutputConnectionId) >= 0;
        if (!hasNode && !hasInConn && !hasOutConn) {
            reuseIds = true;
        }
    } else {
        recordHistory = true;
    }

    if (reuseIds) {
        nodeInnovationId = nit->second.addedNodeId;
        srcInnovationId = nit->second.addedInputConnectionId;
        destInnovationId = nit->second.addedOutputConnectionId;
    } else {
        nodeInnovationId = CurrentInnovation++;
        srcInnovationId = CurrentInnovation++;
        destInnovationId = CurrentInnovation++;
    }

    NodeGene n = createNodeGene(nodeInnovationId, NodeType::Hidden);
    ConnectionGene c1(connectionToReplace.srcInnovationIndex, nodeInnovationId, 1.0, true, srcInnovationId);
    ConnectionGene c2(nodeInnovationId, connectionToReplace.destInnovationIndex, connectionToReplace.weight, true,
                      destInnovationId);

    auto insertNode = [&](NodeGene& ng) {
        auto it = std::lower_bound(nodeList.begin(), nodeList.end(), ng);
        nodeList.insert(it, ng);
    };
    auto insertConn = [&](ConnectionGene& cg) {
        auto it = std::lower_bound(connectionList.begin(), connectionList.end(), cg);
        connectionList.insert(it, cg);
    };

    insertNode(n);
    insertConn(c1);
    insertConn(c2);

    int srcIdx = findNodeByInnovation(connectionToReplace.srcInnovationIndex);
    int destIdx = findNodeByInnovation(connectionToReplace.destInnovationIndex);
    int newIdx = findNodeByInnovation(nodeInnovationId);
    int c1Idx = findConnectionByInnovation(srcInnovationId);

    if (srcIdx >= 0) {
        nodeList[srcIdx].outputConnections.erase(std::remove(nodeList[srcIdx].outputConnections.begin(),
                                                             nodeList[srcIdx].outputConnections.end(),
                                                             connectionToReplace.innovationIndex),
                                                 nodeList[srcIdx].outputConnections.end());
        nodeList[srcIdx].outputConnections.push_back(c1.innovationIndex);
    }
    if (destIdx >= 0) {
        nodeList[destIdx].inputConnections.erase(std::remove(nodeList[destIdx].inputConnections.begin(),
                                                             nodeList[destIdx].inputConnections.end(),
                                                             connectionToReplace.innovationIndex),
                                                 nodeList[destIdx].inputConnections.end());
        nodeList[destIdx].inputConnections.push_back(c2.innovationIndex);
    }
    if (newIdx >= 0 && c1Idx >= 0) {
        nodeList[newIdx].inputConnections.push_back(c1.innovationIndex);
        nodeList[newIdx].outputConnections.push_back(c2.innovationIndex);
    }

    if (recordHistory) {
        NodeGeneRecord ngr{nodeInnovationId, connectionToReplace.srcInnovationIndex,
                           connectionToReplace.destInnovationIndex};
        NodeHistory[connectionToReplace.innovationIndex] = ngr;
    }

    return true;
}

bool NEATGenome::mutateAddConnection() {
    std::lock_guard<std::recursive_mutex> innovationLock(innovationMutex());
    if (nodeList.size() < 3) return false;

    int nodeCount = (int)nodeList.size();
    int hiddenOutputNodeCount = nodeCount - (inputCount + BiasCount);
    int inputBiasHiddenNodeCount = nodeCount - outputCount;

    for (int attempts = 0; attempts < 20; attempts++) {
        int srcNodeIdx = rng.nextInt(0, inputBiasHiddenNodeCount);
        int destNodeIdx = inputCount + BiasCount + rng.nextInt(0, hiddenOutputNodeCount - 1);
        if (srcNodeIdx == destNodeIdx) {
            if (++destNodeIdx == nodeCount) destNodeIdx = inputCount + BiasCount;
        }

        NodeGene& srcNode = nodeList[srcNodeIdx];
        NodeGene& destNode = nodeList[destNodeIdx];

        ConnectionKey key{srcNode.innovationIndex, destNode.innovationIndex};
        auto cit = ConnectionHistory.find(key);
        if (cit != ConnectionHistory.end()) {
            int connIndex = cit->second;
            bool exists = false;
            for (int oc : srcNode.outputConnections)
                if (oc == connIndex) {
                    exists = true;
                    break;
                }
            bool cyclic = isConnectionCyclic(srcNode.innovationIndex, destNode.innovationIndex);
            if (exists || cyclic) continue;
        }

        return mutateCreateConnection(srcNode, destNode);
    }

    return false;
}

bool NEATGenome::mutateCreateConnection(NodeGene& srcNode, NodeGene& destNode) {
    std::lock_guard<std::recursive_mutex> innovationLock(innovationMutex());
    ConnectionKey key{srcNode.innovationIndex, destNode.innovationIndex};
    double limit = std::sqrt(6.0 / std::max(1, inputCount + outputCount));
    ConnectionGene cg;
    auto cit = ConnectionHistory.find(key);
    if (cit != ConnectionHistory.end()) {
        cg = ConnectionGene{srcNode.innovationIndex, destNode.innovationIndex, (rng.nextDouble() * 2.0 - 1.0) * limit,
                            true, cit->second};
        auto it = std::lower_bound(connectionList.begin(), connectionList.end(), cg);
        connectionList.insert(it, cg);
    } else {
        int newInnovationId = CurrentInnovation++;
        cg = ConnectionGene{srcNode.innovationIndex, destNode.innovationIndex, (rng.nextDouble() * 2.0 - 1.0) * limit,
                            true, newInnovationId};
        connectionList.push_back(cg);
        ConnectionHistory[key] = newInnovationId;
    }

    srcNode.outputConnections.push_back(cg.innovationIndex);
    destNode.inputConnections.push_back(cg.innovationIndex);
    return true;
}

bool NEATGenome::isConnectionCyclic(int srcNodeId, int destNodeId) const {
    if (srcNodeId == destNodeId) return true;

    std::unordered_set<int> visited;
    visited.insert(srcNodeId);
    std::stack<int> workStack;

    int srcIdx = findNodeByInnovation(srcNodeId);
    if (srcIdx < 0) return false;
    for (int ConnId : nodeList[srcIdx].inputConnections) {
        int cPos = findConnectionByInnovation(ConnId);
        workStack.push(cPos >= 0 ? connectionList[cPos].srcInnovationIndex : -1);
    }

    while (!workStack.empty()) {
        int currNodeId = workStack.top();
        workStack.pop();
        if (currNodeId < 0) continue;
        if (visited.count(currNodeId)) continue;
        if (currNodeId == destNodeId) return true;
        visited.insert(currNodeId);
        int cIdx = findNodeByInnovation(currNodeId);
        if (cIdx < 0) continue;
        for (int ConnId : nodeList[cIdx].inputConnections) {
            int cPos = findConnectionByInnovation(ConnId);
            if (cPos >= 0) workStack.push(connectionList[cPos].srcInnovationIndex);
        }
    }
    return false;
}

bool NEATGenome::mutateRemoveConnection() {
    if (connectionList.size() < 2) return false;

    int connectionToDeleteIdx = rng.nextInt(0, (int)connectionList.size());
    ConnectionGene connectionToDelete = connectionList[connectionToDeleteIdx];
    connectionList.erase(connectionList.begin() + connectionToDeleteIdx);

    int srcIdx = findNodeByInnovation(connectionToDelete.srcInnovationIndex);
    int destIdx = findNodeByInnovation(connectionToDelete.destInnovationIndex);
    if (srcIdx >= 0) {
        nodeList[srcIdx].outputConnections.erase(std::remove(nodeList[srcIdx].outputConnections.begin(),
                                                             nodeList[srcIdx].outputConnections.end(),
                                                             connectionToDelete.innovationIndex),
                                                 nodeList[srcIdx].outputConnections.end());
        if (isNeuronRedundant(nodeList[srcIdx])) nodeList.erase(nodeList.begin() + srcIdx);
    }
    if (destIdx >= 0) {
        destIdx = findNodeByInnovation(connectionToDelete.destInnovationIndex);
        if (destIdx >= 0) {
            nodeList[destIdx].inputConnections.erase(std::remove(nodeList[destIdx].inputConnections.begin(),
                                                                 nodeList[destIdx].inputConnections.end(),
                                                                 connectionToDelete.innovationIndex),
                                                     nodeList[destIdx].inputConnections.end());
            if (srcIdx != destIdx && isNeuronRedundant(nodeList[destIdx])) nodeList.erase(nodeList.begin() + destIdx);
        }
    }
    return true;
}

bool NEATGenome::isNeuronRedundant(const NodeGene& nodeGene) const {
    if (nodeGene.type != NodeType::Hidden) return false;
    return nodeGene.inputConnections.empty() && nodeGene.outputConnections.empty();
}

bool NEATGenome::mutateRemoveNode() {
    // collect removable hidden nodes
    std::vector<int> removable;
    for (size_t i = 0; i < nodeList.size(); i++) {
        if (nodeList[i].type == NodeType::Hidden && nodeList[i].inputConnections.empty() &&
            nodeList[i].outputConnections.empty()) {
            removable.push_back((int)i);
        }
    }
    if (removable.empty()) return false;

    int idx = removable[rng.nextInt(0, (int)removable.size())];
    nodeList.erase(nodeList.begin() + idx);
    _compiledDirty = true;
    return true;
}

// ---------- mutation ----------
void NEATGenome::mutate(double mutationChance) {
    mutate(mutationChance, 0.0);
}

// Applies exactly one mutation. Whether to mutate at all (the mutation chance)
// is decided by the caller (GeneticAlgorithm); the argument is unused here.
void NEATGenome::mutate(double /*mutationChance*/, double stagnationFactor) {
    // Bias structural mutation upward when the population is stagnating.
    double addNodeBias = 0.02 * stagnationFactor;
    double addConnBias = 0.05 * stagnationFactor;

    struct Choice {
        double prob;
        MutationType type;
    };
    // Base probabilities
    Choice choices[5] = {
        {0.40, MutationType::ModifyWeights},    {0.20, MutationType::AddNode},    {0.20, MutationType::AddConnection},
        {0.10, MutationType::RemoveConnection}, {0.10, MutationType::RemoveNode},
    };

    // Boost AddNode/AddConnection when stagnating, shave ModifyWeights accordingly
    double totalBoost = addNodeBias + addConnBias;
    choices[0].prob = std::max(0.05, choices[0].prob - totalBoost);
    choices[1].prob += addNodeBias;
    choices[2].prob += addConnBias;

    // normalize (roughly) - just pick via cumulative
    double sumProb = 0.0;
    for (auto& c : choices) sumProb += c.prob;
    double pick = rng.nextDouble() * sumProb;

    MutationType chosen = MutationType::ModifyWeights;
    double running = 0.0;
    for (auto& c : choices) {
        running += c.prob;
        if (pick <= running) {
            chosen = c.type;
            break;
        }
    }

    bool structureChange = true;

    switch (chosen) {
        case MutationType::ModifyWeights:
            mutateWeights();
            structureChange = false;
            break;
        case MutationType::AddNode: mutateAddNode(); break;
        case MutationType::AddConnection: mutateAddConnection(); break;
        case MutationType::RemoveConnection: mutateRemoveConnection(); break;
        case MutationType::RemoveNode: mutateRemoveNode(); break;
    }

    if (structureChange) createNetworkLayers();
    _compiledDirty = true;  // the compiled network caches weights too
}

// ---------- crossover ----------
NEATGenome NEATGenome::createOffspring() const {
    NEATGenome ng(*this);
    ng.mutate(1.0);
    return ng;
}

NEATGenome NEATGenome::createOffspring(const NEATGenome& parent) const {
    // Ensure this is the fitter parent so selection pressure is consistent.
    const NEATGenome& fitter = (fitness >= parent.fitness) ? *this : parent;
    const NEATGenome& lessFit = (fitness >= parent.fitness) ? parent : *this;

    // Correlate connection lists of fitter vs less-fit parent.
    struct CorrelationItem {
        enum Type { Match, Disjoint, Excess } type;
        const ConnectionGene* gFitter;
        const ConnectionGene* gLessFit;
    };

    std::vector<CorrelationItem> items;
    size_t i1 = 0, i2 = 0;
    while (i1 < fitter.connectionList.size() || i2 < lessFit.connectionList.size()) {
        if (i1 >= fitter.connectionList.size()) {
            items.push_back({CorrelationItem::Excess, nullptr, &lessFit.connectionList[i2]});
            i2++;
        } else if (i2 >= lessFit.connectionList.size()) {
            items.push_back({CorrelationItem::Excess, &fitter.connectionList[i1], nullptr});
            i1++;
        } else if (lessFit.connectionList[i2].innovationIndex < fitter.connectionList[i1].innovationIndex) {
            items.push_back({CorrelationItem::Disjoint, nullptr, &lessFit.connectionList[i2]});
            i2++;
        } else if (fitter.connectionList[i1].innovationIndex == lessFit.connectionList[i2].innovationIndex) {
            items.push_back({CorrelationItem::Match, &fitter.connectionList[i1], &lessFit.connectionList[i2]});
            i1++;
            i2++;
        } else {
            items.push_back({CorrelationItem::Disjoint, &fitter.connectionList[i1], nullptr});
            i1++;
        }
    }

    std::vector<ConnectionGene> offspringConns;
    std::vector<NodeGene> offspringNodes;
    std::unordered_map<int, NodeGene> nodeDict;

    int fixedCount = inputCount + BiasCount + outputCount;
    for (int i = 0; i < fixedCount && i < (int)fitter.nodeList.size(); i++) {
        nodeDict[fitter.nodeList[i].innovationIndex] = fitter.nodeList[i];
    }

    auto addConnection = [&](const ConnectionGene* cg) -> bool {
        if (!cg) return false;

        // validate both endpoint nodes exist in the offspring node set
        if (!nodeDict.count(cg->srcInnovationIndex)) {
            int idx = fitter.findNodeByInnovation(cg->srcInnovationIndex);
            if (idx < 0) idx = lessFit.findNodeByInnovation(cg->srcInnovationIndex);
            if (idx < 0) return false;  // dangling src
            nodeDict[cg->srcInnovationIndex] = fitter.nodeList[idx];
        }
        if (!nodeDict.count(cg->destInnovationIndex)) {
            int idx = fitter.findNodeByInnovation(cg->destInnovationIndex);
            if (idx < 0) idx = lessFit.findNodeByInnovation(cg->destInnovationIndex);
            if (idx < 0) return false;  // dangling dest
            nodeDict[cg->destInnovationIndex] = fitter.nodeList[idx];
        }

        ConnectionKey key{cg->srcInnovationIndex, cg->destInnovationIndex};
        for (auto& c : offspringConns) {
            if (c.srcInnovationIndex == key.src && c.destInnovationIndex == key.dest) {
                // duplicate match: keep first weight
                return true;
            }
        }

        ConnectionGene copy = *cg;
        auto it = std::lower_bound(offspringConns.begin(), offspringConns.end(), copy);
        offspringConns.insert(it, copy);
        return true;
    };

    for (const auto& item : items) {
        const ConnectionGene* selected = nullptr;
        if (item.type == CorrelationItem::Match) {
            // inherit weight from fitter parent
            selected = item.gFitter;
        } else if (item.type == CorrelationItem::Disjoint || item.type == CorrelationItem::Excess) {
            // only inherit structure from the fitter parent; skip less-fit genes
            selected = item.gFitter;
        }
        if (!addConnection(selected)) continue;
    }

    for (auto& kv : nodeDict) offspringNodes.push_back(kv.second);

    return NEATGenome(std::move(offspringNodes), std::move(offspringConns), inputCount, outputCount);
}

// ---------- speciation position ----------
std::vector<NEATGenome::PositionEntry> NEATGenome::getPosition() const {
    std::vector<PositionEntry> pos;
    pos.reserve(connectionList.size());
    for (const auto& cg : connectionList) pos.push_back({cg.innovationIndex, cg.weight});
    return pos;
}

}  // namespace mech
