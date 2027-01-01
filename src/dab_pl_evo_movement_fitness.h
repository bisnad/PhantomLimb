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

/// Distance along the ground, for creatures that walk. Needs an active ground, or a boundary with friction.
///
/// The distance is multiplied by groundContact() to the power of the strictness. So it counts fully if some part of
/// the body always touches the ground. A creature that hops, and is in the air for half of the time, only keeps 1/16
/// of it with the default strictness. With a strictness of 0, hopping is as good as walking.
class WalkingFitness : public DistanceFitness
{
public:
    explicit WalkingFitness(float pStrictness = 4.0f) : mStrictness(pStrictness) {}

    std::string name() const override { return "walking"; }
    static bool groundExists(); ///< or a boundary with friction
    void check() const override;
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override;

    /// Part of the time during which the creature touched the ground, 0 to 1. Collision boundaries also count.
    float groundContact() const { return mStepCount > 0 ? static_cast<float>(mContact / mStepCount) : 0.0f; }

protected:
    virtual float distance() const;

    float mStrictness;
    double mContact = 0.0;
    int mStepCount = 0;
};

/// Length of the path along the ground, for creatures that walk around, for example within a box. As with the
/// WalkingFitness, hopping is not rewarded.
///
/// The path consists of straight lines between the positions after each interval. So rocking to and fro, or pushing
/// against a wall, has little effect. Default: 66 steps, which are 2 seconds.
class WalkingPathFitness : public WalkingFitness
{
public:
    explicit WalkingPathFitness(float pStrictness = 4.0f, int pIntervalSteps = 66) : WalkingFitness(pStrictness), mIntervalSteps(pIntervalSteps) {}

    std::string name() const override { return "walking path"; }
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;

protected:
    float distance() const override;

    int mIntervalSteps;
    int mIntervalStep = 0;
    float mPathLength = 0.0f; ///< of the complete intervals
    Vectorf<3> mIntervalStart = Vectorf<3>::Zero();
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
