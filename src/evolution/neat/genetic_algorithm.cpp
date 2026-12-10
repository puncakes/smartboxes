#include "evolution/neat/genetic_algorithm.h"
#include "mech_math.h"
#include "math.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace mech {

void GeneticAlgorithm::initialize(const NEATGenome& seedNetwork, const GeneticAlgorithmParams& params,
                                  bool randomizeSeed) {
    _populationSize = params.populationSize;
    _mutationChance = std::clamp(params.mutationChance, 0.0, 1.0);
    _percentToMate = std::clamp(params.percentBreeding, 0.0, 1.0);
    _matingPopulationPercent = std::clamp(params.breedingPoolPercentage, 0.01, 1.0);
    _elitism = params.elitism;

    // Build the seed population directly into species. Species own the genomes
    // canonically; genomes() is only a derived flattened view.
    specieList.clear();
    int specieCount = 4;
    for (int i = 0; i < specieCount; i++) specieList.emplace_back((uint32_t)i, i);

    std::vector<NEATGenome> seedBatch;
    seedBatch.reserve(_populationSize);
    for (int i = 0; i < _populationSize; i++) {
        NEATGenome ng(seedNetwork);
        if (randomizeSeed)
            ng.randomize();
        else if (i > 0)
            ng.mutate(_mutationChance);
        seedBatch.push_back(std::move(ng));
    }

    _speciationStrategy.speciateGenomes(seedBatch, specieList);
    sortSpecieGenomes();
    updateBestGenome();

    _generationsSinceImprovement = 0;
    _bestFitnessEver = _currentBestGenome ? _currentBestGenome->fitness : -1.0;
}

void GeneticAlgorithm::nextGeneration() {
    sortSpecieGenomes();

    // --- Rank-based fitness scaling within each specie to keep selection pressure
    // as the population converges, and to neutralize near-zero/negative fitness.
    // Fitness lives canonically on the species genomes, so no sync step is needed.
    for (auto& s : specieList) {
        auto& gList = s.genomeList;
        std::sort(gList.begin(), gList.end(),
                  [](const NEATGenome& a, const NEATGenome& b) { return a.fitness > b.fitness; });
        int n = (int)gList.size();
        if (n == 0) continue;
        double totalRank = 0.0;
        for (int r = 0; r < n; r++) totalRank += (double)(n - r);
        for (int r = 0; r < n; r++) {
            double rankWeight = (double)(n - r) / totalRank;
            double blended = gList[r].fitness * 0.5 + rankWeight * 0.5;
            gList[r].setFitness(blended);
        }
    }

    int offspringCount = 0;
    auto specieStatsArr = calcSpecieStats(offspringCount);

    auto offspringList = createOffspring(specieStatsArr, offspringCount);

    // Trim each specie down to its elite count
    for (size_t i = 0; i < specieList.size(); i++) {
        Specie& s = specieList[i];
        const SpecieStats& st = specieStatsArr[i];
        int keep = std::min(st.eliteSizeInt, (int)s.genomeList.size());
        if (keep < 0) keep = 0;
        s.genomeList.erase(s.genomeList.begin() + keep, s.genomeList.end());
    }

    // Append offspring into their species, then re-speciate the combined population.
    // Flatten elites + offspring into a temporary batch for the clustering pass.
    std::vector<NEATGenome> batch;
    for (auto& s : specieList) {
        for (auto& g : s.genomeList) batch.push_back(std::move(g));
        s.genomeList.clear();
    }
    batch.insert(batch.end(), std::make_move_iterator(offspringList.begin()),
                 std::make_move_iterator(offspringList.end()));

    // Re-speciate everything by topology into the species (canonical store).
    _speciationStrategy.speciateGenomes(batch, specieList);
    sortSpecieGenomes();

    // Stagnation tracking: count generations without a new best fitness.
    updateBestGenome();
    double curBest = _currentBestGenome ? _currentBestGenome->fitness : -1.0;
    if (curBest > _bestFitnessEver + 1e-6) {
        _bestFitnessEver = curBest;
        _generationsSinceImprovement = 0;
    } else {
        _generationsSinceImprovement++;
    }
}

std::vector<SpecieStats> GeneticAlgorithm::calcSpecieStats(int& offspringCount) {
    double totalMeanFitness = 0.0;
    int specieCount = (int)specieList.size();
    std::vector<SpecieStats> specieStatsArr(specieCount);

    // 1. Mean fitness of every species.
    for (int i = 0; i < specieCount; i++) {
        SpecieStats inst;
        double total = 0.0;
        for (auto& g : specieList[i].genomeList) total += g.fitness;
        inst.meanFitness = specieList[i].genomeList.empty() ? 0.0 : total / (double)specieList[i].genomeList.size();
        specieStatsArr[i] = inst;
        totalMeanFitness += inst.meanFitness;
    }

    // 2. Target sizes: the population shared out in proportion to mean fitness (evenly when all are 0).
    int totalTargetSizeInt = 0;

    if (totalMeanFitness == 0.0) {
        double targetSizeReal = (double)_populationSize / (double)specieCount;
        for (int i = 0; i < specieCount; i++) {
            specieStatsArr[i].targetSizeReal = targetSizeReal;
            specieStatsArr[i].targetSizeInt = (int)std::round(targetSizeReal);
            totalTargetSizeInt += specieStatsArr[i].targetSizeInt;
        }
    } else {
        for (int i = 0; i < specieCount; i++) {
            specieStatsArr[i].targetSizeReal =
                (specieStatsArr[i].meanFitness / totalMeanFitness) * (double)_populationSize;
            specieStatsArr[i].targetSizeInt = (int)std::round(specieStatsArr[i].targetSizeReal);
            totalTargetSizeInt += specieStatsArr[i].targetSizeInt;
        }
    }

    // 3. Rounding left the total off by a few: hand out (in order) or take back (at random) the difference.
    int targetSizeDeltaInt = totalTargetSizeInt - _populationSize;

    if (targetSizeDeltaInt < 0) {
        targetSizeDeltaInt *= -1;
        int idx = 0;
        for (int i = 0; i < targetSizeDeltaInt; i++) {
            while (idx < specieCount && specieStatsArr[idx].targetSizeInt <= 0) idx++;
            if (idx < specieCount) {
                specieStatsArr[idx].targetSizeInt++;
            }
            idx = (idx + 1) % specieCount;
        }
    } else if (targetSizeDeltaInt > 0) {
        for (int i = 0; i < targetSizeDeltaInt;) {
            int s = rng.nextInt(0, specieCount);
            if (specieStatsArr[s].targetSizeInt > 0) {
                specieStatsArr[s].targetSizeInt--;
                i++;
            }
        }
    }

    // 4. The best genome's species always survives: give it a slot, taken from another species.
    if (_bestSpecieIdx >= 0 && _bestSpecieIdx < specieCount && specieStatsArr[_bestSpecieIdx].targetSizeInt == 0) {
        specieStatsArr[_bestSpecieIdx].targetSizeInt = 1;
        int idx = rng.nextInt(0, specieCount - 1);
        if (idx == _bestSpecieIdx) idx++;
        if (idx < specieCount && specieStatsArr[idx].targetSizeInt > 0) specieStatsArr[idx].targetSizeInt--;
    }

    // 5. Per species: elites kept, offspring to make (asexual / sexual split) and size of the parent pool.
    offspringCount = 0;
    for (int i = 0; i < specieCount; i++) {
        SpecieStats& inst = specieStatsArr[i];
        if (inst.targetSizeInt == 0) {
            inst.eliteSizeInt = 0;
            continue;
        }

        double eliteSizeReal = specieList[i].genomeList.size() * eaElitismProportion();
        int eliteSizeInt = (int)std::round(eliteSizeReal);
        inst.eliteSizeInt = std::min(eliteSizeInt, inst.targetSizeInt);

        if ((int)i == _bestSpecieIdx && inst.eliteSizeInt == 0) inst.eliteSizeInt = 1;

        inst.offspringCount = inst.targetSizeInt - inst.eliteSizeInt;
        offspringCount += inst.offspringCount;

        double asexualReal = (double)inst.offspringCount * eaOffspringAsexualProportion();
        inst.offspringAsexualCount = (int)std::round(asexualReal);
        inst.offspringSexualCount = inst.offspringCount - inst.offspringAsexualCount;

        double selectionReal = specieList[i].genomeList.size() * eaSelectionProportion();
        inst.selectionSizeInt = std::max(1, (int)std::round(selectionReal));
    }

    return specieStatsArr;
}

std::vector<NEATGenome> GeneticAlgorithm::createOffspring(const std::vector<SpecieStats>& stats, int offspringCount) {
    std::vector<RouletteWheelLayout> rwlArr(stats.size());
    for (size_t i = 0; i < stats.size(); ++i) {
        const auto& gl = specieList[i].genomeList;
        std::vector<double> probs(stats[i].selectionSizeInt);
        for (int j = 0; j < stats[i].selectionSizeInt; ++j) probs[j] = gl[j].fitness;
        rwlArr[i] = RouletteWheelLayout(probs);
    }

    std::vector<NEATGenome> offspringList;
    offspringList.reserve(offspringCount);

    for (size_t si = 0; si < stats.size(); ++si) {
        const SpecieStats& inst = stats[si];
        const auto& gl = specieList[si].genomeList;
        const auto& rwl = rwlArr[si];

        for (int i = 0; i < inst.offspringAsexualCount; ++i)
            offspringList.push_back(gl[RouletteWheel::singleThrow(rwl)].createOffspring());

        if (inst.selectionSizeInt == 1) {
            for (int i = 0; i < inst.offspringSexualCount; ++i)
                offspringList.push_back(gl[RouletteWheel::singleThrow(rwl)].createOffspring());
        } else {
            for (int i = 0; i < inst.offspringSexualCount; ++i) {
                const int p1 = RouletteWheel::singleThrow(rwl);
                // Second parent: roulette without p1 (avoids cloning prob vector)
                const int p2 = RouletteWheel::singleThrowExcluding(rwl, p1);
                if (p2 >= 0) {
                    NEATGenome child = gl[p1].createOffspring(gl[p2]);
                    // Mutation chance: at 1 (default) always, without an extra RNG draw.
                    if (_mutationChance >= 1.0 || rng.nextDouble() < _mutationChance)
                        child.mutate(_mutationChance, stagnationFactor());
                    offspringList.push_back(std::move(child));
                } else {
                    offspringList.push_back(gl[p1].createOffspring());
                }
            }
        }
    }
    return offspringList;
}

std::vector<std::reference_wrapper<NEATGenome>> GeneticAlgorithm::genomes() {
    std::vector<std::reference_wrapper<NEATGenome>> view;
    size_t count = 0;
    for (auto& s : specieList) count += s.genomeList.size();
    view.reserve(count);
    for (auto& s : specieList)
        for (auto& g : s.genomeList) view.push_back(std::ref(g));
    return view;
}

std::vector<std::reference_wrapper<const NEATGenome>> GeneticAlgorithm::genomes() const {
    std::vector<std::reference_wrapper<const NEATGenome>> view;
    size_t count = 0;
    for (auto& s : specieList) count += s.genomeList.size();
    view.reserve(count);
    for (auto& s : specieList)
        for (auto& g : s.genomeList) view.push_back(std::cref(g));
    return view;
}

void GeneticAlgorithm::sortSpecieGenomes() {
    for (auto& s : specieList) {
        std::sort(s.genomeList.begin(), s.genomeList.end(),
                  [](const NEATGenome& a, const NEATGenome& b) { return a.fitness > b.fitness; });
    }
}

void GeneticAlgorithm::updateBestGenome() {
    NEATGenome* bestGenome = nullptr;
    double bestFitness = -1.0;
    int bestSpecieIdx = -1;

    for (int i = 0; i < (int)specieList.size(); i++) {
        if (specieList[i].genomeList.empty()) continue;
        NEATGenome& genome = specieList[i].genomeList[0];
        if (genome.fitness > bestFitness) {
            bestGenome = &genome;
            bestFitness = genome.fitness;
            bestSpecieIdx = i;
        }
    }
    _currentBestGenome = bestGenome;
    _bestSpecieIdx = bestSpecieIdx;
}

}  // namespace mech
