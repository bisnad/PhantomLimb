/** \file dab_pl_evo_population.cpp
*/

#include "dab_pl_evo_population.h"
#include "dab_pl_evo_random.h"
#include "dab_pl_evo_settings.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

using namespace dab::pl;

const float Population::sWorstFitness = std::numeric_limits<float>::lowest();

Population::Population(const Genotype& pGenotype, int pSize, Start pStart, RandomGenerator& pRandom)
: mGenotypes(std::max(pSize, 1), pGenotype)
, mFitness(mGenotypes.size(), sWorstFitness)
{
    if (pStart == Start::Random)
    {
        for (Genotype& genotype : mGenotypes) genotype.randomize(pRandom);
        return;
    }

    // one mutation makes little difference, so the variations get more and more of them
    const int maxMutationCount = 10;
    for (size_t gI = 1; gI < mGenotypes.size(); ++gI)
    {
        for (size_t mI = 0; mI < 1 + (gI - 1) * maxMutationCount / mGenotypes.size(); ++mI) mGenotypes[gI].mutate(pRandom);
    }
}

Population::Population(const std::vector<Genotype>& pGenotypes)
: mGenotypes(pGenotypes)
, mFitness(pGenotypes.size(), sWorstFitness)
{}

void
Population::setFitness(size_t pIndex, float pFitness)
{
    mFitness[pIndex] = std::isfinite(pFitness) ? pFitness : sWorstFitness;
}

size_t
Population::best() const
{
    return std::max_element(mFitness.begin(), mFitness.end()) - mFitness.begin();
}

float
Population::averageFitness() const
{
    double sum = 0.0;
    int count = 0;
    for (float fitness : mFitness)
    {
        if (fitness == sWorstFitness) continue;
        sum += fitness;
        ++count;
    }

    return count > 0 ? static_cast<float>(sum / count) : sWorstFitness;
}

void
Population::createNextGeneration(const EvolutionSettings& pSettings, RandomGenerator& pRandom)
{
    std::vector<size_t> order(mGenotypes.size());
    std::iota(order.begin(), order.end(), size_t(0));
    std::stable_sort(order.begin(), order.end(), [this](size_t pIndex1, size_t pIndex2) { return mFitness[pIndex1] > mFitness[pIndex2]; });

    std::vector<Genotype> children;
    for (size_t gI = 0; gI < mGenotypes.size(); ++gI)
    {
        if (static_cast<int>(gI) < pSettings.mEliteCount)
        {
            children.push_back(mGenotypes[order[gI]]);
            continue;
        }

        Genotype child = mGenotypes[selectParent(pSettings.mTournamentSize, pRandom)];
        child.recombine(mGenotypes[selectParent(pSettings.mTournamentSize, pRandom)], pSettings.mRecombinationProbability, pRandom);
        child.mutate(pRandom);
        children.push_back(child);
    }

    mGenotypes.swap(children);
    mFitness.assign(mGenotypes.size(), sWorstFitness);
}

size_t
Population::selectParent(int pTournamentSize, RandomGenerator& pRandom) const
{
    size_t winner = 0;
    for (int i = 0; i < std::max(pTournamentSize, 1); ++i)
    {
        const size_t index = pRandom.integer(0, static_cast<int>(mGenotypes.size()) - 1);
        if (i == 0 || mFitness[index] > mFitness[winner]) winner = index;
    }

    return winner;
}
