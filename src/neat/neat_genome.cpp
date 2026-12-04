#include "neat_genome.h"
#include "mech_math.h"
#include <algorithm>
#include <unordered_set>
#include <stack>
#include <cmath>

namespace mech {

// ---------- shared static state ----------
int NEATGenome::CurrentInnovation = 0;
std::unordered_map<ConnectionKey, int, ConnectionKeyHash> NEATGenome::ConnectionHistory;
std::unordered_map<int, NodeGeneRecord> NEATGenome::NodeHistory;

// ---------- helpers ----------
int NEATGenome::findNodeByInnovation(int innovationIndex) const {
    for (size_t i = 0; i < nodeList.size(); ++i)
        if (nodeList[i].innovationIndex == innovationIndex) return (int)i;
    return -1;
}

int NEATGenome::findConnectionByInnovation(int innovationIndex) const {
    for (size_t i = 0; i < connectionList.size(); ++i)
        if (connectionList[i].innovationIndex == innovationIndex) return (int)i;
    return -1;
}

// ---------- constructors ----------
NEATGenome::NEATGenome(int numInputs, int numOutputs)
    : inputCount(numInputs), outputCount(numOutputs) {
    initialize();
}

NEATGenome::NEATGenome(const NEATGenome& other)
    : inputCount(other.inputCount), outputCount(other.outputCount),
      fitness(other.fitness), specieIdx(other.specieIdx),
      nodeList(other.nodeList), connectionList(other.connectionList) {
    std::sort(nodeList.begin(), nodeList.end());
    std::sort(connectionList.begin(), connectionList.end());
    createNetworkLayers();
}

NEATGenome::NEATGenome(std::vector<NodeGene> nodes, std::vector<ConnectionGene> conns,
                       int numInputs, int numOutputs)
    : inputCount(numInputs), outputCount(numOutputs),
      nodeList(std::move(nodes)), connectionList(std::move(conns)) {
    std::sort(nodeList.begin(), nodeList.end());
    std::sort(connectionList.begin(), connectionList.end());
    createNetworkLayers();
}

void NEATGenome::initialize() {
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

    // Connect all inputs to all outputs (base network)
    for (int i = 0; i < inputCount; i++) {
        for (int j = 0; j < outputCount; j++) {
            ConnectionGene cg;
            cg.innovationIndex = CurrentInnovation++;
            cg.enabled = true;
            cg.weight = (rng.nextDouble() * 2.0) - 1.0;
            cg.srcInnovationIndex = nodeList[i].innovationIndex;
            cg.destInnovationIndex = nodeList[inputCount + BiasCount + j].innovationIndex;
            connectionList.push_back(cg);

            ConnectionKey key{cg.srcInnovationIndex, cg.destInnovationIndex};
            ConnectionHistory[key] = cg.innovationIndex;
        }
    }

    std::sort(nodeList.begin(), nodeList.end());
    std::sort(connectionList.begin(), connectionList.end());
    createNetworkLayers();
}

NodeGene NEATGenome::createNodeGene(int innovationIndex, NodeType type) {
    NodeGene n;
    n.innovationIndex = innovationIndex;
    n.type = type;
    n.activationSum = 0.0;
    return n;
}

void NEATGenome::createNetworkLayers() {
    std::vector<int> depths(nodeList.size(), 0);

    int depthSize = inputCount + BiasCount;
    for (int i = 0; i < depthSize; i++)
        findDepth(depths, i, 0);

    networkLayers.clear();
    for (size_t i = 0; i < nodeList.size(); i++) {
        int d = depths[i];
        if (d >= (int)networkLayers.size())
            networkLayers.resize(d + 1);
        networkLayers[d].nodeIndices.push_back((int)i);
    }
}

void NEATGenome::findDepth(std::vector<int>& depths, int nodeIdx, int depth) {
    if (depths[nodeIdx] >= depth && depth != 0) return;
    depths[nodeIdx] = depth;

    const NodeGene& n = nodeList[nodeIdx];
    for (int connIdx : n.outputConnections) {
        int connPos = findConnectionByInnovation(connIdx);
        if (connPos < 0) continue;
        int destInnovation = connectionList[connPos].destInnovationIndex;
        int destIdx = findNodeByInnovation(destInnovation);
        if (destIdx >= 0)
            findDepth(depths, destIdx, depth + 1);
    }
}

// ---------- feed-forward ----------
std::vector<double> NEATGenome::compute(const std::vector<double>& input) const {
    // reset activations
    std::vector<double> activation(nodeList.size(), 0.0);

    for (size_t layer = 0; layer < networkLayers.size(); layer++) {
        const NetworkLayer& nl = networkLayers[layer];

        for (int nodeIdx : nl.nodeIndices) {
            NodeGene& n = const_cast<NodeGene&>(nodeList[nodeIdx]);

            if ((int)layer == 0) {
                // input layer
                if (n.type == NodeType::Input) {
                    int inputIdx = -1;
                    for (int i = 0; i < inputCount; i++) {
                        if (nodeList[i].innovationIndex == n.innovationIndex) { inputIdx = i; break; }
                    }
                    n.activationSum = (inputIdx >= 0 && inputIdx < (int)input.size()) ? input[inputIdx] : 0.0;
                } else {
                    // bias node
                    n.activationSum = 1.0;
                }
            } else {
                double sum = 0.0;
                for (int connIdx : n.inputConnections) {
                    int connPos = findConnectionByInnovation(connIdx);
                    if (connPos < 0) continue;
                    const ConnectionGene& cg = connectionList[connPos];
                    if (!cg.enabled) continue;
                    int srcIdx = findNodeByInnovation(cg.srcInnovationIndex);
                    if (srcIdx < 0) continue;
                    sum += nodeList[srcIdx].activationSum * cg.weight;
                }
                n.activationSum = sum;
            }

            // tanh activation: 2/(1+e^-2x) - 1
            double x = n.activationSum;
            double e = std::exp(-2.0 * x);
            n.activationSum = 2.0 / (1.0 + e) - 1.0;
        }
    }

    std::vector<double> output(outputCount);
    for (int i = 0; i < outputCount; i++) {
        int nodeIdx = inputCount + BiasCount + i;
        if (nodeIdx < (int)nodeList.size())
            output[i] = nodeList[nodeIdx].activationSum;
        else
            output[i] = 0.0;
    }
    return output;
}

// ---------- mutation ----------
void NEATGenome::randomize() {
    for (auto& cg : connectionList)
        cg.weight = (rng.nextDouble() * 2.0) - 1.0;
}

void NEATGenome::mutate(double /*mutationChance*/) {
    int choice = rng.nextInt(0, 4);
    MutationType type = static_cast<MutationType>(choice);

    bool success = false;
    bool structureChange = true;

    switch (type) {
        case MutationType::ModifyWeights:
            success = mutateWeights();
            structureChange = false;
            break;
        case MutationType::AddNode:
            success = mutateAddNode();
            break;
        case MutationType::AddConnection:
            success = mutateAddConnection();
            break;
        case MutationType::RemoveConnection:
            success = mutateRemoveConnection();
            break;
    }

    if (structureChange) createNetworkLayers();
}

bool NEATGenome::mutateWeights() {
    bool mutated = false;
    for (auto& cg : connectionList) {
        if (rng.nextDouble() < 0.2) { // PerturbChance
            cg.weight += ((rng.nextDouble() * 2.0) - 1.0) * 0.2; // PerturbAmount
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
    ConnectionGene c2(nodeInnovationId, connectionToReplace.destInnovationIndex, connectionToReplace.weight, true, destInnovationId);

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
    int c2Idx = findConnectionByInnovation(destInnovationId);

    if (srcIdx >= 0) {
        nodeList[srcIdx].outputConnections.erase(
            std::remove(nodeList[srcIdx].outputConnections.begin(),
                        nodeList[srcIdx].outputConnections.end(),
                        connectionToReplace.innovationIndex),
            nodeList[srcIdx].outputConnections.end());
        nodeList[srcIdx].outputConnections.push_back(c1.innovationIndex);
    }
    if (destIdx >= 0) {
        nodeList[destIdx].inputConnections.erase(
            std::remove(nodeList[destIdx].inputConnections.begin(),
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
        NodeGeneRecord ngr{nodeInnovationId, connectionToReplace.srcInnovationIndex, connectionToReplace.destInnovationIndex};
        NodeHistory[connectionToReplace.innovationIndex] = ngr;
    }

    return true;
}

bool NEATGenome::mutateAddConnection() {
    if (nodeList.size() < 3) return false;

    int nodeCount = (int)nodeList.size();
    int hiddenOutputNodeCount = nodeCount - (inputCount + BiasCount);
    int inputBiasHiddenNodeCount = nodeCount - outputCount;

    for (int attempts = 0; attempts < 5; attempts++) {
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
                if (oc == connIndex) { exists = true; break; }
            bool cyclic = isConnectionCyclic(srcNode.innovationIndex, destNode.innovationIndex);
            if (exists || cyclic) continue;
        }

        return mutateCreateConnection(srcNode, destNode);
    }

    return false;
}

bool NEATGenome::mutateCreateConnection(NodeGene& srcNode, NodeGene& destNode) {
    ConnectionKey key{srcNode.innovationIndex, destNode.innovationIndex};
    ConnectionGene cg;
    auto cit = ConnectionHistory.find(key);
    if (cit != ConnectionHistory.end()) {
        cg = ConnectionGene{srcNode.innovationIndex, destNode.innovationIndex,
                            rng.nextDouble() * 2.0 - 1.0, true, cit->second};
        auto it = std::lower_bound(connectionList.begin(), connectionList.end(), cg);
        connectionList.insert(it, cg);
    } else {
        int newInnovationId = CurrentInnovation++;
        cg = ConnectionGene{srcNode.innovationIndex, destNode.innovationIndex,
                            rng.nextDouble() * 2.0 - 1.0, true, newInnovationId};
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
        int currNodeId = workStack.top(); workStack.pop();
        if (currNodeId < 0) continue;
        if (visited.count(currNodeId)) continue;
        if (currNodeId == destNodeId) return true;
        visited.insert(currNodeId);
        int cIdx = findNodeByInnovation(currNodeId);
        if (cIdx < 0) continue;
        for (int ConnId : nodeList[cIdx].inputConnections) {
            int cPos = findConnectionByInnovation(ConnId);
            if (cPos >= 0)
                workStack.push(connectionList[cPos].srcInnovationIndex);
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
        nodeList[srcIdx].outputConnections.erase(
            std::remove(nodeList[srcIdx].outputConnections.begin(),
                        nodeList[srcIdx].outputConnections.end(),
                        connectionToDelete.innovationIndex),
            nodeList[srcIdx].outputConnections.end());
        if (isNeuronRedundant(nodeList[srcIdx]))
            nodeList.erase(nodeList.begin() + srcIdx);
    }
    if (destIdx >= 0) {
        destIdx = findNodeByInnovation(connectionToDelete.destInnovationIndex);
        if (destIdx >= 0) {
            nodeList[destIdx].inputConnections.erase(
                std::remove(nodeList[destIdx].inputConnections.begin(),
                            nodeList[destIdx].inputConnections.end(),
                            connectionToDelete.innovationIndex),
                nodeList[destIdx].inputConnections.end());
            if (srcIdx != destIdx && isNeuronRedundant(nodeList[destIdx]))
                nodeList.erase(nodeList.begin() + destIdx);
        }
    }
    return true;
}

bool NEATGenome::isNeuronRedundant(const NodeGene& nodeGene) {
    if (nodeGene.type != NodeType::Hidden) return false;
    return nodeGene.inputConnections.empty() && nodeGene.outputConnections.empty();
}

// ---------- crossover ----------
NEATGenome NEATGenome::createOffspring() const {
    NEATGenome ng(*this);
    ng.mutate(1.0);
    return ng;
}

NEATGenome NEATGenome::createOffspring(const NEATGenome& parent) const {
    // Correlate connection lists
    struct CorrelationItem {
        enum Type { Match, Disjoint, Excess } type;
        const ConnectionGene* g1;
        const ConnectionGene* g2;
    };

    std::vector<CorrelationItem> items;
    size_t i1 = 0, i2 = 0;
    while (i1 < connectionList.size() || i2 < parent.connectionList.size()) {
        if (i1 >= connectionList.size()) {
            items.push_back({CorrelationItem::Excess, nullptr, &parent.connectionList[i2]});
            i2++;
        } else if (i2 >= parent.connectionList.size()) {
            items.push_back({CorrelationItem::Excess, &connectionList[i1], nullptr});
            i1++;
        } else if (parent.connectionList[i2].innovationIndex < connectionList[i1].innovationIndex) {
            items.push_back({CorrelationItem::Disjoint, nullptr, &parent.connectionList[i2]});
            i2++;
        } else if (connectionList[i1].innovationIndex == parent.connectionList[i2].innovationIndex) {
            items.push_back({CorrelationItem::Match, &connectionList[i1], &parent.connectionList[i2]});
            i1++; i2++;
        } else {
            items.push_back({CorrelationItem::Disjoint, &connectionList[i1], nullptr});
            i1++;
        }
    }

    bool isFittest = fitness >= parent.fitness;

    std::vector<ConnectionGene> offspringConns;
    std::vector<NodeGene> offspringNodes;
    std::unordered_map<int, NodeGene> nodeDict;

    int fixedCount = inputCount + BiasCount + outputCount;
    for (int i = 0; i < fixedCount && i < (int)nodeList.size(); i++) {
        nodeDict[nodeList[i].innovationIndex] = nodeList[i];
    }

    std::vector<const ConnectionGene*> disjointExcessFromLessFit;

    for (const auto& item : items) {
        bool selectMe;
        if (item.type == CorrelationItem::Match) {
            selectMe = rng.nextDouble() > 0.5;
        } else if (isFittest && item.g1 != nullptr) {
            selectMe = true;
        } else if (!isFittest && item.g2 != nullptr) {
            selectMe = false;
        } else {
            disjointExcessFromLessFit.push_back(item.g1 ? item.g1 : item.g2);
            continue;
        }

        const ConnectionGene* cg = selectMe ? item.g1 : item.g2;
        const NEATGenome& parentGenome = selectMe ? *this : parent;

        ConnectionKey key{cg->srcInnovationIndex, cg->destInnovationIndex};
        bool already = false;
        for (auto& c : offspringConns) {
            if (c.srcInnovationIndex == key.src && c.destInnovationIndex == key.dest) {
                if (item.type == CorrelationItem::Match) c.weight = cg->weight;
                already = true;
                break;
            }
        }
        if (already) continue;

        ConnectionGene copy = *cg;
        auto it = std::lower_bound(offspringConns.begin(), offspringConns.end(), copy);
        offspringConns.insert(it, copy);

        if (!nodeDict.count(cg->srcInnovationIndex)) {
            int idx = parentGenome.findNodeByInnovation(cg->srcInnovationIndex);
            if (idx >= 0) nodeDict[cg->srcInnovationIndex] = parentGenome.nodeList[idx];
        }
        if (!nodeDict.count(cg->destInnovationIndex)) {
            int idx = parentGenome.findNodeByInnovation(cg->destInnovationIndex);
            if (idx >= 0) nodeDict[cg->destInnovationIndex] = parentGenome.nodeList[idx];
        }
    }

    for (const ConnectionGene* cg : disjointExcessFromLessFit) {
        if (!cg) continue;
        if (!isConnectionCyclic(cg->srcInnovationIndex, cg->destInnovationIndex)) {
            ConnectionGene copy = *cg;
            auto it = std::lower_bound(offspringConns.begin(), offspringConns.end(), copy);
            offspringConns.insert(it, copy);
        }
    }

    for (auto& kv : nodeDict) offspringNodes.push_back(kv.second);

    return NEATGenome(std::move(offspringNodes), std::move(offspringConns), inputCount, outputCount);
}

// ---------- speciation position ----------
std::vector<NEATGenome::PositionEntry> NEATGenome::getPosition() const {
    std::vector<PositionEntry> pos;
    pos.reserve(connectionList.size());
    for (const auto& cg : connectionList)
        pos.push_back({cg.innovationIndex, cg.weight});
    return pos;
}

} // namespace mech
