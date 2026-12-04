#pragma once

#include "mech_math.h"
#include <vector>
#include <cstdint>
#include <unordered_map>
#include <memory>

namespace mech {

enum class NodeType { Input, Output, Hidden, Bias };
enum class MutationType { ModifyWeights, AddNode, AddConnection, RemoveConnection, RemoveNode };

struct NodeGene {
    int innovationIndex = -1;
    NodeType type = NodeType::Hidden;
    int depth = 0;
    double activationSum = 0.0;

    std::vector<int> inputConnections;   // innovation ids of connections feeding into this node
    std::vector<int> outputConnections;  // innovation ids of connections coming out of this node

    bool operator<(const NodeGene& o) const { return innovationIndex < o.innovationIndex; }
    bool operator==(const NodeGene& o) const { return innovationIndex == o.innovationIndex; }
};

struct ConnectionGene {
    int srcInnovationIndex = -1;
    int destInnovationIndex = -1;
    double weight = 0.0;
    bool enabled = true;
    int innovationIndex = -1;

    ConnectionGene() = default;
    ConnectionGene(int src, int dest, double w, bool en, int innov)
        : srcInnovationIndex(src), destInnovationIndex(dest), weight(w),
          enabled(en), innovationIndex(innov) {}

    bool operator<(const ConnectionGene& o) const { return innovationIndex < o.innovationIndex; }
};

// Key for the global innovation history: a (src, dest) node pair
struct ConnectionKey {
    int src;
    int dest;
    bool operator==(const ConnectionKey& o) const { return src == o.src && dest == o.dest; }
};

struct ConnectionKeyHash {
    size_t operator()(const ConnectionKey& k) const {
        return (size_t)k.src ^ ((size_t)k.dest << 16) ^ ((size_t)k.dest >> 16);
    }
};

struct NodeGeneRecord {
    int addedNodeId = -1;
    int addedInputConnectionId = -1;
    int addedOutputConnectionId = -1;
};

} // namespace mech
