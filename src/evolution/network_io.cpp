#include "evolution/network_io.h"
#include "evolution/neat/neat_network_adapter.h"
#include "evolution/openai_es/mlp_network.h"
#include "util/mini_json.h"
#include "robot/input_layout.h"
#include <fstream>
#include <sstream>
#include <limits>
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <cstdlib>

namespace mech {

namespace {

constexpr const char* kFormat = "neuralmech-network";
// Version 2 = an MLP with a second hidden layer or input statistics. Files without either are still written as
// version 1 (unchanged, and readable by older builds, which must refuse the rest rather than mis-run them).
constexpr int kVersion = 2;

void writeNumberArray(std::ostream& o, const std::vector<double>& v) {
    o << '[';
    for (size_t i = 0; i < v.size(); ++i) o << (i ? "," : "") << (i % 8 ? " " : "\n    ") << v[i];
    o << "\n  ]";
}

void setErr(std::string* err, const std::string& msg) {
    if (err) *err = msg;
}

const char* nodeTypeName(NodeType t) {
    switch (t) {
        case NodeType::Input: return "input";
        case NodeType::Output: return "output";
        case NodeType::Bias: return "bias";
        default: return "hidden";
    }
}

NodeType nodeTypeFromName(const std::string& s) {
    if (s == "input") return NodeType::Input;
    if (s == "output") return NodeType::Output;
    if (s == "bias") return NodeType::Bias;
    return NodeType::Hidden;
}

void writeIntArray(std::ostream& o, const std::vector<int>& v) {
    o << '[';
    for (size_t i = 0; i < v.size(); ++i) o << (i ? "," : "") << v[i];
    o << ']';
}

void writeNeat(std::ostream& o, const NEATGenome& g) {
    // Adjacency lists are stored so the compiled network sums edges in the same
    // order after loading (bit-identical outputs).
    o << "  \"nodes\": [\n";
    for (size_t i = 0; i < g.nodeList.size(); ++i) {
        const NodeGene& n = g.nodeList[i];
        o << "    {\"id\": " << n.innovationIndex << ", \"type\": \"" << nodeTypeName(n.type) << "\", \"in\": ";
        writeIntArray(o, n.inputConnections);
        o << ", \"out\": ";
        writeIntArray(o, n.outputConnections);
        o << '}' << (i + 1 < g.nodeList.size() ? "," : "") << '\n';
    }
    o << "  ],\n  \"connections\": [\n";
    for (size_t i = 0; i < g.connectionList.size(); ++i) {
        const ConnectionGene& c = g.connectionList[i];
        o << "    {\"innov\": " << c.innovationIndex << ", \"src\": " << c.srcInnovationIndex
          << ", \"dst\": " << c.destInnovationIndex << ", \"w\": " << c.weight << ", \"en\": " << (c.enabled ? 1 : 0)
          << '}' << (i + 1 < g.connectionList.size() ? "," : "") << '\n';
    }
    o << "  ]\n";
}

std::vector<int> toInts(const std::vector<double>& v) {
    std::vector<int> out;
    out.reserve(v.size());
    for (double d : v) out.push_back((int)d);
    return out;
}

std::unique_ptr<INetwork> readNeat(const std::string& json, const NetworkFileInfo& meta, std::string* err) {
    std::vector<NodeGene> nodes;
    json::forEachArrayObject(json, "nodes", [&](const std::string& o) {
        NodeGene n;
        n.innovationIndex = json::toInt(json::extractValue(o, "id"), -1);
        n.type = nodeTypeFromName(json::extractValue(o, "type"));
        n.inputConnections = toInts(json::parseNumberArray(o, "in"));
        n.outputConnections = toInts(json::parseNumberArray(o, "out"));
        nodes.push_back(std::move(n));
    });
    std::vector<ConnectionGene> conns;
    json::forEachArrayObject(json, "connections", [&](const std::string& o) {
        conns.emplace_back(json::toInt(json::extractValue(o, "src"), -1), json::toInt(json::extractValue(o, "dst"), -1),
                           json::toDouble(json::extractValue(o, "w"), 0.0),
                           json::toInt(json::extractValue(o, "en"), 1) != 0,
                           json::toInt(json::extractValue(o, "innov"), -1));
    });

    // Validate the layout the evaluator relies on: inputs, then bias, then outputs
    // at the front of the (id-sorted) node list.
    const int expected = meta.inputs + NEATGenome::BiasCount + meta.outputs;
    if ((int)nodes.size() < expected) {
        setErr(err, "NEAT network has too few nodes");
        return nullptr;
    }
    std::sort(nodes.begin(), nodes.end());
    for (int i = 0; i < expected; ++i) {
        NodeType want = i < meta.inputs                           ? NodeType::Input
                        : i < meta.inputs + NEATGenome::BiasCount ? NodeType::Bias
                                                                  : NodeType::Output;
        if (nodes[i].type != want || nodes[i].innovationIndex < 0) {
            setErr(err, "NEAT network has an unexpected node layout");
            return nullptr;
        }
    }
    for (const auto& c : conns) {
        if (c.innovationIndex < 0 || c.srcInnovationIndex < 0 || c.destInnovationIndex < 0) {
            setErr(err, "NEAT network has an invalid connection");
            return nullptr;
        }
    }

    NEATGenome g(std::move(nodes), std::move(conns), meta.inputs, meta.outputs);
    g.setFitness(meta.fitness);
    return std::make_unique<NeatNetworkAdapter>(std::move(g));
}

}  // namespace

bool saveNetwork(const std::string& path, const INetwork& net, const NetworkFileInfo& meta, std::string* err) {
    const auto* neat = dynamic_cast<const NeatNetworkAdapter*>(&net);
    const auto* mlp = dynamic_cast<const MlpNetwork*>(&net);
    if (!neat && !mlp) {
        setErr(err, "unsupported network type");
        return false;
    }

    std::ostringstream o;
    o.precision(std::numeric_limits<double>::max_digits10);
    o << "{\n"
      << "  \"format\": \"" << kFormat << "\",\n"
      << "  \"version\": " << (mlp && (mlp->hidden2Size() > 0 || mlp->hasObsStats()) ? 2 : 1) << ",\n"
      << "  \"strategy\": \"" << strategyName(neat ? EvoStrategyType::NEAT : EvoStrategyType::OpenAI_ES) << "\",\n"
      << "  \"inputLayout\": " << kInputLayoutVersion << ",\n"
      << "  \"inputs\": " << net.inputCount() << ",\n"
      << "  \"outputs\": " << net.outputCount() << ",\n"
      << "  \"fitness\": " << meta.fitness << ",\n"
      << "  \"generation\": " << meta.generation << ",\n"
      << "  \"design\": \"" << json::escape(meta.design) << "\",\n";
    if (!meta.role.empty())
        o << "  \"role\": \"" << json::escape(meta.role) << "\",\n"
          << "  \"subsystem\": \"" << json::escape(meta.subsystem) << "\",\n";
    if (!meta.skill.empty()) o << "  \"skill\": \"" << json::escape(meta.skill) << "\",\n";
    if (meta.layoutHash) {
        char hex[16];
        std::snprintf(hex, sizeof hex, "%08x", (unsigned)meta.layoutHash);
        o << "  \"layoutHash\": \"" << hex << "\",\n";
    }
    if (neat) {
        writeNeat(o, neat->genome());
    } else {
        o << "  \"hidden\": " << mlp->hiddenSize() << ",\n";
        if (mlp->hidden2Size() > 0) o << "  \"hidden2\": " << mlp->hidden2Size() << ",\n";
        if (mlp->hasObsStats()) {
            o << "  \"obsCount\": " << mlp->obsCount() << ",\n  \"obsMean\": ";
            writeNumberArray(o, mlp->obsMean());
            o << ",\n  \"obsStd\": ";
            writeNumberArray(o, mlp->obsStd());
            o << ",\n";
        }
        o << "  \"params\": [";
        auto params = mlp->getFlatParams();
        for (size_t i = 0; i < params.size(); ++i) o << (i ? "," : "") << (i % 8 ? " " : "\n    ") << params[i];
        o << "\n  ]\n";
    }
    o << "}\n";

    {
        // Skill libraries live in sub-folders: create them on first save.
        std::error_code ec;
        const std::filesystem::path dir = std::filesystem::path(path).parent_path();
        if (!dir.empty()) std::filesystem::create_directories(dir, ec);
    }
    // Write a temp file and rename it over the target, so a training session
    // loading this file (frozen network) never sees it half written.
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp);
        if (!f) {
            setErr(err, "cannot open " + tmp + " for writing");
            return false;
        }
        f << o.str();
        if (!f.good()) {
            setErr(err, "write failed for " + tmp);
            return false;
        }
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        setErr(err, "cannot replace " + path);
        return false;
    }
    return true;
}

std::unique_ptr<INetwork> loadNetwork(const std::string& path, NetworkFileInfo* metaOut, std::string* err) {
    std::string text, usedPath;
    for (const std::string& p : {path, "../" + path, "../../" + path}) {
        std::ifstream f(p);
        if (!f) continue;
        std::stringstream ss;
        ss << f.rdbuf();
        text = ss.str();
        usedPath = p;
        break;
    }
    if (usedPath.empty()) {
        setErr(err, "cannot open " + path);
        return nullptr;
    }

    if (json::extractValue(text, "format") != kFormat) {
        setErr(err, path + " is not a NeuralMech network file");
        return nullptr;
    }
    int version = json::toInt(json::extractValue(text, "version"), 0);
    if (version < 1 || version > kVersion) {
        setErr(err, "unsupported network file version " + std::to_string(version));
        return nullptr;
    }

    NetworkFileInfo meta;
    meta.strategy = strategyFromString(json::extractValue(text, "strategy"));
    meta.inputs = json::toInt(json::extractValue(text, "inputs"), 0);
    meta.outputs = json::toInt(json::extractValue(text, "outputs"), 0);
    meta.hidden = json::toInt(json::extractValue(text, "hidden"), 0);
    meta.hidden2 = std::max(0, json::toInt(json::extractValue(text, "hidden2"), 0));
    meta.fitness = json::toDouble(json::extractValue(text, "fitness"), 0.0);
    meta.generation = json::toInt(json::extractValue(text, "generation"), -1);
    meta.design = json::extractValue(text, "design");
    meta.inputLayout = json::toInt(json::extractValue(text, "inputLayout"), 1);
    meta.role = json::extractValue(text, "role");
    meta.subsystem = json::extractValue(text, "subsystem");
    meta.skill = json::extractValue(text, "skill");
    {
        const std::string h = json::extractValue(text, "layoutHash");
        if (!h.empty()) meta.layoutHash = (uint32_t)std::strtoul(h.c_str(), nullptr, 16);
    }
    meta.path = usedPath;
    if (meta.inputLayout != kInputLayoutVersion) {
        setErr(err, path + " was trained with input layout v" + std::to_string(meta.inputLayout) +
                        "; this build uses v" + std::to_string(kInputLayoutVersion) +
                        " (sensor inputs changed meaning) - retrain the network");
        return nullptr;
    }
    if (meta.inputs <= 0 || meta.outputs <= 0) {
        setErr(err, "network file has invalid input/output counts");
        return nullptr;
    }

    std::unique_ptr<INetwork> net;
    if (meta.strategy == EvoStrategyType::NEAT) {
        net = readNeat(text, meta, err);
    } else {
        auto params = json::parseNumberArray(text, "params");
        if (meta.hidden <= 0 ||
            (int)params.size() != MlpNetwork::paramCountFor(meta.inputs, meta.outputs, meta.hidden, meta.hidden2)) {
            setErr(err, "MLP parameter count does not match its layer sizes");
            return nullptr;
        }
        auto mlp =
            std::make_unique<MlpNetwork>(meta.inputs, meta.outputs, meta.hidden, params, meta.fitness, meta.hidden2);
        const auto mean = json::parseNumberArray(text, "obsMean");
        if (!mean.empty()) {
            const auto stdDev = json::parseNumberArray(text, "obsStd");
            if ((int)mean.size() != meta.inputs || stdDev.size() != mean.size()) {
                setErr(err, "MLP input statistics do not match its input count");
                return nullptr;
            }
            mlp->setObsStats(json::toDouble(json::extractValue(text, "obsCount"), 0.0), mean, stdDev);
            meta.obsNorm = true;
        }
        net = std::move(mlp);
    }
    if (net && metaOut) *metaOut = meta;
    return net;
}

}  // namespace mech
