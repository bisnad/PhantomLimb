/** \file dab_pl_evo_gene_range.h
*/

#pragma once

#include <string>

namespace dab
{

namespace pl
{

class RandomGenerator;

/// Describes how evolution can change one value of a gene, such as the scale of a neural connection.
/// If minimum and maximum are equal, the value never changes.
struct GeneRange
{
    GeneRange(const std::string& pName, float pMin, float pMax, float pMutationProbability, float pMutationRange, bool pInteger = false);

    float random(RandomGenerator& pRandom) const; ///< anywhere between minimum and maximum
    float mutate(float pValue, RandomGenerator& pRandom) const; ///< often returns the same value
    float limit(float pValue) const;

    std::string mName;
    float mMin;
    float mMax;
    float mMutationProbability;
    float mMutationRange; ///< the largest possible change in one mutation
    bool mInteger; ///< only whole numbers
};

} // namespace pl

} // namespace dab
