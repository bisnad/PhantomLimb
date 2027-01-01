/** \file dab_pl_evo_chromosome.h
*/

#pragma once

#include "dab_pl_evo_gene_range.h"

#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// What a gene stands for, such as one neuron, and its values with their ranges.
struct Gene
{
    std::string mName; ///< of the neuron, connection, sensor or motor
    std::vector<GeneRange> mRanges;
    size_t mFirstValue = 0; ///< set by the chromosome
};

/// A list of genes of the same kind, and their values.
/// Copies share the description of the genes, so a large population doesn't need much memory.
class Chromosome
{
public:
    Chromosome();

    /// The gene needs one value for each of its ranges. Ranges are extended if a value is outside.
    void add(const Gene& pGene, const std::vector<float>& pValues);

    size_t geneCount() const { return mGenes->size(); }
    const Gene& gene(size_t pGeneIndex) const { return (*mGenes)[pGeneIndex]; }

    /// These functions throw an EvolutionException if the gene has no such value.
    float value(size_t pGeneIndex, const std::string& pValueName) const;
    void setValue(size_t pGeneIndex, const std::string& pValueName, float pValue); ///< limited to the range

    /// All values of all genes.
    const std::vector<float>& values() const { return mValues; }
    void setValues(const std::vector<float>& pValues); ///< throws an EvolutionException if the number is wrong

    /// Changes the range of all values with this name, and limits the values to it. Affects only this copy,
    /// so call it before the evolution starts.
    void configure(const std::string& pValueName, float pMin, float pMax, float pMutationProbability, float pMutationRange);
    void setMutationProbability(float pMutationProbability); ///< of all values

    void randomize(RandomGenerator& pRandom);
    void mutate(RandomGenerator& pRandom);

    /// Takes over the genes at the end of another chromosome, beginning at a random position.
    /// Throws an EvolutionException if the other one has different genes.
    void recombine(const Chromosome& pChromosome, RandomGenerator& pRandom);

    /// Whether the genes have the same names and values. Their ranges can differ.
    bool hasSameGenes(const Chromosome& pChromosome) const;

protected:
    using Genes = std::vector<Gene>;

    size_t valueIndex(size_t pGeneIndex, const std::string& pValueName) const;
    template<typename Change> void changeGenes(Change pChange);
    template<typename Function> void forEachValue(Function pFunction);

    std::shared_ptr<const Genes> mGenes;
    std::vector<float> mValues;
};

} // namespace pl

} // namespace dab
