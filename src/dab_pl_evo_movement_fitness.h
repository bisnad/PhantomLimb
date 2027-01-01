/** \file dab_pl_evo_movement_fitness.h
*/

#pragma once

#include "dab_pl_evo_fitness_function.h"
#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

// Fitness functions for creatures that move. A wrapping boundary makes creatures jump to the other side, so
// don't use these functions together with one.

/// Distance between the positions at the beginning and at the end. This is the function that was used last in
/// the original software.
class DistanceFitness : public FitnessFunction
{
public:
    std::string name() const override { return "distance"; }
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override { return (mEnd - mStart).norm(); }

protected:
    Vectorf<3> mStart = Vectorf<3>::Zero();
    Vectorf<3> mEnd = Vectorf<3>::Zero();
};

/// Distance in one direction. Movement to the side is subtracted.
class DirectionFitness : public DistanceFitness
{
public:
    explicit DirectionFitness(const Vectorf<3>& pDirection, float pSidewaysScale = 0.5f);

    std::string name() const override { return "direction"; }
    float value() const override;

protected:
    Vectorf<3> mDirection;
    float mSidewaysScale;
};

/// Length of the path, which doesn't have to lead anywhere.
class PathFitness : public FitnessFunction
{
public:
    std::string name() const override { return "path"; }
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override { return mLength; }

protected:
    Vectorf<3> mPosition = Vectorf<3>::Zero();
    float mLength = 0.0f;
};

/// Average speed of all parts of the body, also if the creature stays at the same place.
class ActivityFitness : public AverageFitness
{
public:
    std::string name() const override { return "activity"; }

protected:
    float measure(const Creature& pCreature) const override;
};

} // namespace pl

} // namespace dab
