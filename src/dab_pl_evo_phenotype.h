/** \file dab_pl_evo_phenotype.h
*/

#pragma once

#include "dab_pl_evo_creature.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Genotype;

/// Springs that don't get motors when a new network is created.
struct MotorExclusion
{
    std::string mSegmentName; ///< empty: all segments
    int mFirstSpring = -1; ///< negative: all springs
    int mLastSpring = -1; ///< negative: only the first one
};

/// Turns genotypes into the neural network, sensors and motors of a creature.
class Phenotype
{
public:
    explicit Phenotype(const Creature& pCreature, const std::vector<MotorExclusion>& pMotorExclusions = {});

    const Creature& creature() const { return mCreature; }

    /// Depending on the kind of the genotype, this changes the existing network, or replaces it with a new
    /// one. Afterwards, no neuron has fired and no signals are on their way. The body is not affected.
    ///
    /// Throws an EvolutionException, and changes nothing, if the creature or a part of its network is missing.
    void build(const Genotype& pGenotype) const;

protected:
    void changeNetwork(const Genotype& pGenotype) const;
    void createNetwork(const Genotype& pGenotype) const;
    bool isExcluded(const std::string& pSegmentName, int pSpringIndex) const;

    Creature mCreature;
    std::vector<MotorExclusion> mMotorExclusions;
};

} // namespace pl

} // namespace dab
