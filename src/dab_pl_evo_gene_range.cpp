/** \file dab_pl_evo_gene_range.cpp
*/

#include "dab_pl_evo_gene_range.h"
#include "dab_pl_evo_random.h"

#include <algorithm>
#include <cmath>

using namespace dab::pl;

GeneRange::GeneRange(const std::string& pName, float pMin, float pMax, float pMutationProbability, float pMutationRange, bool pInteger)
: mName(pName)
, mMin(pMin)
, mMax(pMax)
, mMutationProbability(pMutationProbability)
, mMutationRange(pMutationRange)
, mInteger(pInteger)
{}

float
GeneRange::random(RandomGenerator& pRandom) const
{
    if (mInteger) return static_cast<float>(pRandom.integer(static_cast<int>(mMin), static_cast<int>(mMax)));
    return limit(pRandom.number(mMin, mMax));
}

float
GeneRange::mutate(float pValue, RandomGenerator& pRandom) const
{
    if (mMin >= mMax || !pRandom.chance(mMutationProbability)) return pValue;

    const bool up = pValue <= mMin || (pValue < mMax && pRandom.chance(0.5f));
    const float change = std::min(mMutationRange, up ? mMax - pValue : pValue - mMin);
    const float amount = mInteger ? static_cast<float>(pRandom.integer(1, std::max(1, static_cast<int>(change)))) : pRandom.number(0.0f, change);

    return limit(up ? pValue + amount : pValue - amount);
}

float
GeneRange::limit(float pValue) const
{
    const float value = mInteger ? std::round(pValue) : pValue;
    return std::max(mMin, std::min(value, mMax));
}
