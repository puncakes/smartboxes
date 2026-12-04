#pragma once

#include "neat_genes.h"
#include <vector>
#include <unordered_map>

namespace mech {

// A single NEAT genome: topology (nodes + connections) plus a compiled
// feed-forward network for fast CPU evaluation.
class NEATGenome {
public:
    // Global innovation history — shared across all genomes.
    static int CurrentInnovation;
    static std::unordered_map<ConnectionKey, int, ConnectionKeyHash> ConnectionHistory;
    static std::unordered_map<int, NodeGeneRecord> NodeHistory;
    static constexpr int BiasCount = 1;

    int inputCount = 0;
    int outputCount = 0;
    double fitness = 0.0;
    int specieIdx = 0;

    std::vector<NodeGene> nodeList;
    std::vector<ConnectionGene> connectionList;

    // Layers in topological order (indices into nodeList).
    struct NetworkLayer { std::vector<int> nodeIndices; };
    std::vector<NetworkLayer> networkLayers;

    // Per-node compiled adjacency for O(1) lookup during compute().
    struct CompiledNode {
        int nodeIdx = -1;              // index into nodeList (= activation index)
        std::vector<int> inputConnIdx; // indices into connectionList
    };
    std::vector<CompiledNode> _compiledNodes;
    std::vector<int> _outputNodeIdx;                         // length == outputCount
    std::unordered_map<int, int> _innovToCompiledIdx;        // innovationId -> compiled index
    bool _compiledDirty = true;

    // Scratch buffer reused across compute() calls to avoid per-frame allocation.
    mutable std::vector<double> _activationBuf;

    NEATGenome(int numInputs, int numOutputs);
    NEATGenome(const NEATGenome& other);
    NEATGenome(std::vector<NodeGene> nodes, std::vector<ConnectionGene> conns,
               int numInputs, int numOutputs);

    // Feed-forward evaluation. Thread-compatible for distinct genome instances.
    std::vector<double> compute(const std::vector<double>& input) const;

    void buildCompiledNetwork();

    // Mutation & crossover
    NEATGenome createOffspring() const;
    NEATGenome createOffspring(const NEATGenome& parent) const;
    void mutate(double mutationChance);
    void mutate(double mutationChance, double stagnationFactor);
    void randomize();

    // Speciation position: sparse (innovationId -> weight) vector.
    struct PositionEntry { int innovationId; double weight; };
    std::vector<PositionEntry> getPosition() const;

    double getFitness() const { return fitness; }
    void setFitness(double f) { fitness = f; }

private:
    void initialize();
    void createNetworkLayers();
    void findDepth(std::vector<int>& depths, std::vector<int>& state, int nodeIdx, int depth);
    int findNodeByInnovation(int innovationIndex) const;
    int findConnectionByInnovation(int innovationIndex) const;

    bool mutateWeights();
    bool mutateAddNode();
    bool mutateAddConnection();
    bool mutateRemoveConnection();
    bool mutateRemoveNode();
    bool isConnectionCyclic(int srcNodeId, int destNodeId) const;
    bool isNeuronRedundant(const NodeGene& nodeGene) const;
    bool mutateCreateConnection(NodeGene& srcNode, NodeGene& destNode);
    NodeGene createNodeGene(int innovationIndex, NodeType type);
};

} // namespace mech
