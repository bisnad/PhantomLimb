/** \file dab_pl_evo_population.h
*/

#pragma once

#include "dab_pl_evo_genotype.h"

#include <vector>

namespace dab
{

namespace pl
{

struct EvolutionSettings;
class RandomGenerator;

/// The genotypes of one generation and their fitness. Creates the next generation from them.
/// Knows nothing about the simulation.
class Population
{
public:
    enum class Start
    {
        Random, ///< random values
        Variations ///< the original, and others that are similar to it
    };

    /// For genotypes that could not be evaluated. Lower than any other.
    static const float sWorstFitness;

    Population() = default;
    Population(const Genotype& pGenotype, int pSize, Start pStart, RandomGenerator& pRandom);
    explicit Population(const std::vector<Genotype>& pGenotypes);

    size_t size() const { return mGenotypes.size(); }
    const Genotype& genotype(size_t pIndex) const { return mGenotypes[pIndex]; }
    Genotype& genotype(size_t pIndex) { return mGenotypes[pIndex]; }

    /// Not a number becomes the worst fitness.
    float fitness(size_t pIndex) const { return mFitness[pIndex]; }
    void setFitness(size_t pIndex, float pFitness);

    size_t best() const;
    float averageFitness() const; ///< without those that have the worst fitness

    /// The best genotypes come first and stay unchanged. The others are children of two parents.
    void createNextGeneration(const EvolutionSettings& pSettings, RandomGenerator& pRandom);

protected:
    size_t selectParent(int pTournamentSize, RandomGenerator& pRandom) const;

    std::vector<Genotype> mGenotypes;
    std::vector<float> mFitness;
};

} // namespace pl

} // namespace dab
