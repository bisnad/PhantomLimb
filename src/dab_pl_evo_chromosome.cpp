/** \file dab_pl_evo_chromosome.cpp
*/

#include "dab_pl_evo_chromosome.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_random.h"

#include <algorithm>

using namespace dab::pl;

Chromosome::Chromosome()
: mGenes(std::make_shared<Genes>())
{}

/// Changes the description of the genes. Other chromosomes keep the old one.
template<typename Change>
void
Chromosome::changeGenes(Change pChange)
{
    std::shared_ptr<Genes> genes;
    if (mGenes.use_count() == 1) genes = std::const_pointer_cast<Genes>(mGenes);
    else genes = std::make_shared<Genes>(*mGenes);

    pChange(*genes);
    mGenes = genes;
}

template<typename Function>
void
Chromosome::forEachValue(Function pFunction)
{
    size_t vI = 0;
    for (const Gene& gene : *mGenes)
    {
        for (const GeneRange& range : gene.mRanges) pFunction(range, mValues[vI++]);
    }
}

void
Chromosome::add(const Gene& pGene, const std::vector<float>& pValues)
{
    if (pValues.size() != pGene.mRanges.size()) throw EvolutionException("gene " + pGene.mName + " has the wrong number of values");

    Gene gene = pGene;
    gene.mFirstValue = mValues.size();
    for (size_t vI = 0; vI < pValues.size(); ++vI)
    {
        gene.mRanges[vI].mMin = std::min(gene.mRanges[vI].mMin, pValues[vI]);
        gene.mRanges[vI].mMax = std::max(gene.mRanges[vI].mMax, pValues[vI]);
    }

    changeGenes([&gene](Genes& pGenes) { pGenes.push_back(gene); });
    mValues.insert(mValues.end(), pValues.begin(), pValues.end());
}

size_t
Chromosome::valueIndex(size_t pGeneIndex, const std::string& pValueName) const
{
    const Gene& gene = mGenes->at(pGeneIndex);

    for (size_t vI = 0; vI < gene.mRanges.size(); ++vI)
    {
        if (gene.mRanges[vI].mName == pValueName) return gene.mFirstValue + vI;
    }

    throw EvolutionException("gene " + gene.mName + " has no value " + pValueName);
}

float
Chromosome::value(size_t pGeneIndex, const std::string& pValueName) const
{
    return mValues[valueIndex(pGeneIndex, pValueName)];
}

void
Chromosome::setValue(size_t pGeneIndex, const std::string& pValueName, float pValue)
{
    const size_t index = valueIndex(pGeneIndex, pValueName);
    const Gene& gene = mGenes->at(pGeneIndex);

    mValues[index] = gene.mRanges[index - gene.mFirstValue].limit(pValue);
}

void
Chromosome::setValues(const std::vector<float>& pValues)
{
    if (pValues.size() != mValues.size()) throw EvolutionException("a chromosome has the wrong number of values");

    mValues = pValues;
    forEachValue([](const GeneRange& pRange, float& pValue) { pValue = pRange.limit(pValue); });
}

void
Chromosome::configure(const std::string& pValueName, float pMin, float pMax, float pMutationProbability, float pMutationRange)
{
    changeGenes([&](Genes& pGenes)
    {
        for (Gene& gene : pGenes)
        {
            for (GeneRange& range : gene.mRanges)
            {
                if (range.mName == pValueName) range = GeneRange(pValueName, pMin, pMax, pMutationProbability, pMutationRange, range.mInteger);
            }
        }
    });

    forEachValue([](const GeneRange& pRange, float& pValue) { pValue = pRange.limit(pValue); });
}

void
Chromosome::setMutationProbability(float pMutationProbability)
{
    changeGenes([pMutationProbability](Genes& pGenes)
    {
        for (Gene& gene : pGenes)
        {
            for (GeneRange& range : gene.mRanges) range.mMutationProbability = pMutationProbability;
        }
    });
}

void
Chromosome::randomize(RandomGenerator& pRandom)
{
    forEachValue([&pRandom](const GeneRange& pRange, float& pValue) { pValue = pRange.random(pRandom); });
}

void
Chromosome::mutate(RandomGenerator& pRandom)
{
    forEachValue([&pRandom](const GeneRange& pRange, float& pValue) { pValue = pRange.mutate(pValue, pRandom); });
}

void
Chromosome::recombine(const Chromosome& pChromosome, RandomGenerator& pRandom)
{
    if (!hasSameGenes(pChromosome)) throw EvolutionException("chromosomes with different genes can't be combined");
    if (geneCount() < 2) return;

    // genes are not cut into pieces
    const size_t position = gene(pRandom.integer(1, static_cast<int>(geneCount()) - 1)).mFirstValue;
    std::copy(pChromosome.mValues.begin() + position, pChromosome.mValues.end(), mValues.begin() + position);
}

bool
Chromosome::hasSameGenes(const Chromosome& pChromosome) const
{
    if (mGenes == pChromosome.mGenes) return true;

    return std::equal(mGenes->begin(), mGenes->end(), pChromosome.mGenes->begin(), pChromosome.mGenes->end(), [](const Gene& pGene1, const Gene& pGene2)
    {
        return pGene1.mName == pGene2.mName && std::equal(pGene1.mRanges.begin(), pGene1.mRanges.end(), pGene2.mRanges.begin(), pGene2.mRanges.end(),
            [](const GeneRange& pRange1, const GeneRange& pRange2) { return pRange1.mName == pRange2.mName && pRange1.mInteger == pRange2.mInteger; });
    });
}
