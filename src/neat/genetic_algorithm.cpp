#include "neat/genetic_algorithm.h"
#include "math.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace mech {

void GeneticAlgorithm::initialize(const NEATGenome& seedNetwork,
                                   const GeneticAlgorithmParams& params) {
    _populationSize = params.populationSize;
    _mutationChance = params.mutationChance;
    _percentToMate = params.percentBreeding;
    _matingPopulationPercent = params.breedingPoolPercentage;
    _elitism = params.elitism;

    genomeList.clear();
    for (int i = 0; i < _populationSize; i++) {
        NEATGenome ng(seedNetwork);
        ng.randomize();
        genomeList.push_back(std::move(ng));
    }

    // initial speciation
    specieList.clear();
    int specieCount = 4;
    for (int i = 0; i < specieCount; i++)
        specieList.emplace_back((uint32_t)i, i);
    _speciationStrategy.speciateGenomes(genomeList, specieList);
    sortSpecieGenomes();
    updateBestGenome();

    _generationsSinceImprovement = 0;
    _bestFitnessEver = _currentBestGenome ? _currentBestGenome->fitness : -1.0;
}

void GeneticAlgorithm::nextGeneration() {
    // Sync fitness from genomeList into species before evolving
    syncFitnessToSpecies();
    sortSpecieGenomes();

    // --- Rank-based fitness scaling within each specie to keep selection pressure
    // as the population converges, and to neutralize near-zero/negative fitness.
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
    bool anyEmpty = false;
    for (size_t i = 0; i < specieList.size(); i++) {
        Specie& s = specieList[i];
        const SpecieStats& st = specieStatsArr[i];
        int keep = std::min(st.eliteSizeInt, (int)s.genomeList.size());
        if (keep < 0) keep = 0;
        s.genomeList.erase(s.genomeList.begin() + keep, s.genomeList.end());
        if (st.eliteSizeInt == 0) anyEmpty = true;
    }

    // Rebuild genome list from elites, append offspring, then re-speciate everything.
    rebuildGenomeList();
    genomeList.insert(genomeList.end(),
                      std::make_move_iterator(offspringList.begin()),
                      std::make_move_iterator(offspringList.end()));

    clearAllSpecies();
    _speciationStrategy.speciateGenomes(genomeList, specieList);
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

    for (int i = 0; i < specieCount; i++) {
        SpecieStats inst;
        double total = 0.0;
        for (auto& g : specieList[i].genomeList) total += g.fitness;
        inst.meanFitness = specieList[i].genomeList.empty() ? 0.0 : total / (double)specieList[i].genomeList.size();
        specieStatsArr[i] = inst;
        totalMeanFitness += inst.meanFitness;
    }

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
            specieStatsArr[i].targetSizeReal = (specieStatsArr[i].meanFitness / totalMeanFitness) * (double)_populationSize;
            specieStatsArr[i].targetSizeInt = (int)std::round(specieStatsArr[i].targetSizeReal);
            totalTargetSizeInt += specieStatsArr[i].targetSizeInt;
        }
    }

    int targetSizeDeltaInt = totalTargetSizeInt - _populationSize;

    if (targetSizeDeltaInt < 0) {
        targetSizeDeltaInt *= -1;
        int idx = 0;
        for (int i = 0; i < targetSizeDeltaInt; i++) {
            while (idx < specieCount && specieStatsArr[idx].targetSizeInt <= 0) idx++;
            if (idx < specieCount) { specieStatsArr[idx].targetSizeInt++; }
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

    // ensure champ has non-zero target
    if (_bestSpecieIdx >= 0 && _bestSpecieIdx < specieCount &&
        specieStatsArr[_bestSpecieIdx].targetSizeInt == 0) {
        specieStatsArr[_bestSpecieIdx].targetSizeInt = 1;
        int idx = rng.nextInt(0, specieCount - 1);
        if (idx == _bestSpecieIdx) idx++;
        if (idx < specieCount && specieStatsArr[idx].targetSizeInt > 0)
            specieStatsArr[idx].targetSizeInt--;
    }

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

        if ((int)i == _bestSpecieIdx && inst.eliteSizeInt == 0)
            inst.eliteSizeInt = 1;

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

std::vector<NEATGenome> GeneticAlgorithm::createOffspring(const std::vector<SpecieStats>& stats,
                                                           int offspringCount) {
    std::vector<RouletteWheelLayout> rwlArr(stats.size());
    std::vector<double> specieFitnessArr(stats.size());

    for (size_t i = 0; i < stats.size(); i++) {
        specieFitnessArr[i] = stats[i].selectionSizeInt;
        const auto& genomeList = specieList[i].genomeList;
        std::vector<double> probs(stats[i].selectionSizeInt);
        for (int j = 0; j < stats[i].selectionSizeInt; j++)
            probs[j] = genomeList[j].fitness;
        rwlArr[i] = RouletteWheelLayout(probs);
    }

    RouletteWheelLayout rwlSpecies(specieFitnessArr);

    std::vector<NEATGenome> offspringList;
    offspringList.reserve(offspringCount);

    for (size_t specieIdx = 0; specieIdx < stats.size(); specieIdx++) {
        const SpecieStats& inst = stats[specieIdx];
        const auto& genomeList = specieList[specieIdx].genomeList;
        const RouletteWheelLayout& rwl = rwlArr[specieIdx];

        // asexual
        for (int i = 0; i < inst.offspringAsexualCount; i++) {
            int gIdx = RouletteWheel::singleThrow(rwl);
            offspringList.push_back(genomeList[gIdx].createOffspring());
        }

        int matingsCount = 0;
        if (inst.selectionSizeInt == 1) {
            for (; matingsCount < inst.offspringSexualCount; matingsCount++) {
                int gIdx = RouletteWheel::singleThrow(rwl);
                offspringList.push_back(genomeList[gIdx].createOffspring());
            }
        } else {
            for (; matingsCount < inst.offspringSexualCount; matingsCount++) {
                int parent1Idx = RouletteWheel::singleThrow(rwl);
                const NEATGenome& parent1 = genomeList[parent1Idx];

                auto probs = rwl.probabilities;
                probs[parent1Idx] = 0.0;
                double total = 0.0;
                for (double p : probs) total += p;
                RouletteWheelLayout rwlTmp(probs);

                if (total != 0.0) {
                    int parent2Idx = RouletteWheel::singleThrow(rwlTmp);
                    const NEATGenome& parent2 = genomeList[parent2Idx];
                    NEATGenome child = parent1.createOffspring(parent2);
                    child.mutate(_mutationChance, stagnationFactor());
                    offspringList.push_back(std::move(child));
                } else {
                    offspringList.push_back(parent1.createOffspring());
                }
            }
        }
    }

    return offspringList;
}

void GeneticAlgorithm::rebuildGenomeList() {
    genomeList.clear();
    for (auto& s : specieList)
        for (auto& g : s.genomeList)
            genomeList.push_back(g);
}

void GeneticAlgorithm::clearAllSpecies() {
    for (auto& s : specieList)
        s.genomeList.clear();
}

void GeneticAlgorithm::sortSpecieGenomes() {
    for (auto& s : specieList) {
        std::sort(s.genomeList.begin(), s.genomeList.end(),
                  [](const NEATGenome& a, const NEATGenome& b) {
                      return a.fitness > b.fitness;
                  });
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

void GeneticAlgorithm::syncFitnessToSpecies() {
    // genomeList order matches flattened species order after rebuildGenomeList().
    size_t gi = 0;
    for (auto& s : specieList) {
        for (auto& g : s.genomeList) {
            if (gi < genomeList.size()) {
                g.setFitness(genomeList[gi].fitness);
                gi++;
            }
        }
    }
}

} // namespace mech
