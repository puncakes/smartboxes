#pragma once

#include "neat_genes.h"
#include <vector>
#include <cstdint>
#include <unordered_map>
#include <memory>

namespace mech {

// A single NEAT genome + its compiled feed-forward network representation
class NEATGenome {
public:
    // Shared across all genomes (innovation history)
    static int CurrentInnovation;
    static std::unordered_map<ConnectionKey, int, ConnectionKeyHash> ConnectionHistory;
    static std::unordered_map<int, NodeGeneRecord> NodeHistory;
    static const int BiasCount = 1;

    int inputCount = 0;
    int outputCount = 0;
    double fitness = 0.0;
    int specieIdx = 0;

    std::vector<NodeGene> nodeList;
    std::vector<ConnectionGene> connectionList;

    // Compiled layers for fast feed-forward evaluation
    struct NetworkLayer {
        std::vector<int> nodeIndices; // indices into nodeList
    };
    std::vector<NetworkLayer> networkLayers;

    NEATGenome(int numInputs, int numOutputs);
    NEATGenome(const NEATGenome& other); // copy
    NEATGenome(std::vector<NodeGene> nodes, std::vector<ConnectionGene> conns,
               int numInputs, int numOutputs);

    // Feed-forward computation (CPU)
    std::vector<double> compute(const std::vector<double>& input) const;

    // Mutate & breed
    NEATGenome createOffspring() const;
    NEATGenome createOffspring(const NEATGenome& parent) const;
    void mutate(double mutationChance);
    void randomize();

    // For speciation: "position" is the vector of (innovationId -> weight)
    struct PositionEntry { int innovationId; double weight; };
    std::vector<PositionEntry> getPosition() const;

    double getFitness() const { return fitness; }
    void setFitness(double f) { fitness = f; }

private:
    void initialize();
    void createNetworkLayers();
    void findDepth(std::vector<int>& depths, int nodeIdx, int depth);
    int findNodeByInnovation(int innovationIndex) const;
    int findConnectionByInnovation(int innovationIndex) const;

    bool mutateWeights();
    bool mutateAddNode();
    bool mutateAddConnection();
    bool mutateRemoveConnection();
    bool isConnectionCyclic(int srcNodeId, int destNodeId) const;
    bool isNeuronRedundant(const NodeGene& nodeGene);
    bool mutateCreateConnection(NodeGene& srcNode, NodeGene& destNode);
    NodeGene createNodeGene(int innovationIndex, NodeType type);
};

} // namespace mech
