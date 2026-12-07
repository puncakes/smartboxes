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

    // Flat compiled network for compute(): one step per node in layer order.
    // Caches weights, so every topology OR weight change must set _compiledDirty.
    struct EvalStep {
        int nodeIdx;   // activation index (= index into nodeList)
        int kind;      // kInput: activation = input[arg]; kConst1: 1.0; kSum: weighted sum
        int arg;       // input index (kInput), or start into _inSrc/_inW (kSum)
        int end;       // end into _inSrc/_inW (kSum)
    };
    static constexpr int kInput = 0, kConst1 = 1, kSum = 2;
    std::vector<EvalStep> _evalSteps;
    std::vector<int> _inSrc;        // source activation index per incoming edge
    std::vector<double> _inW;       // weight per incoming edge
    std::vector<int> _outputNodeIdx; // length == outputCount
    bool _compiledDirty = true;

    // Scratch buffer reused across compute() calls to avoid per-frame allocation.
    mutable std::vector<double> _activationBuf;

    NEATGenome(int numInputs, int numOutputs);
    NEATGenome(std::vector<NodeGene> nodes, std::vector<ConnectionGene> conns,
               int numInputs, int numOutputs);

    // Invariant: nodeList/connectionList are sorted by innovation id and
    // networkLayers is current (maintained by every constructor and mutation),
    // so plain member-wise copies/moves are valid and cheap.
    NEATGenome(const NEATGenome&) = default;
    NEATGenome(NEATGenome&&) noexcept = default;
    NEATGenome& operator=(const NEATGenome&) = default;
    NEATGenome& operator=(NEATGenome&&) noexcept = default;

    // Feed-forward evaluation. Thread-compatible for distinct genome instances.
    std::vector<double> compute(const std::vector<double>& input) const;

    void buildCompiledNetwork();

    // Re-numbers every node/connection id of a genome that came from outside the
    // current innovation history (e.g. loaded from a file) to fresh ids, keeping
    // their relative order, and records its connections in ConnectionHistory.
    // Without this, ids from another session could collide with ids already
    // handed out in this one.
    void claimFreshInnovations();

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
