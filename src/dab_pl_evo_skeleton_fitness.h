/** \file dab_pl_evo_skeleton_fitness.h
*/

#pragma once

#include "dab_pl_evo_fitness_function.h"

namespace dab
{

namespace pl
{

// Fitness functions for creatures that respond to a person. For a fair comparison, the skeleton should move in
// the same way for each genotype. See SkeletonRecorder.

/// Compares the activities of the direction sensors of the creature with those of the skeleton, one after the
/// other. 1: always the same, 0: as different as possible
class SkeletonSensorFitness : public AverageFitness
{
public:
    explicit SkeletonSensorFitness(int pSkeletonId = 0) : mSkeletonId(pSkeletonId) {}

    std::string name() const override { return "skeleton sensors"; }
    void check() const override;

protected:
    float measure(const Creature& pCreature) const override;

    int mSkeletonId;
};

/// The creature spreads its springs in the same way as the person spreads arms and legs. 0 is the best value,
/// all others are negative. If the skeleton format doesn't contain limbs, all bones of the person are used.
class SkeletonSpreadFitness : public AverageFitness
{
public:
    explicit SkeletonSpreadFitness(int pSkeletonId = 0) : mSkeletonId(pSkeletonId) {}

    std::string name() const override { return "skeleton spread"; }
    void check() const override;

protected:
    float measure(const Creature& pCreature) const override;

    int mSkeletonId;
};

} // namespace pl

} // namespace dab
