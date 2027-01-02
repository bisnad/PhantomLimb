/** \file dab_pl_evo_movement_fitness.h
*/

#pragma once

#include "dab_pl_evo_fitness_function.h"
#include "dab_pl_math_tools.h"

#include <array>
#include <set>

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

/// Distance in the direction of the body: from the first to the last point of the root segment. Movement in the
/// opposite direction is subtracted, and movement to the side doesn't count. With a negative weight, the creature
/// moves backward.
class ForwardFitness : public FitnessFunction
{
public:
    std::string name() const override { return "forward"; }
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override { return mDistance; }

protected:
    Vectorf<3> mPosition = Vectorf<3>::Zero();
    Vectorf<3> mDirection = Vectorf<3>::Zero();
    float mDistance = 0.0f;
};

/// How many new fields the creature enters, multiplied by the size of a field. So the value is similar to the length
/// of the path if this always leads to new places. Coming back, or moving in circles, brings nothing more.
class NewAreaFitness : public FitnessFunction
{
public:
    explicit NewAreaFitness(float pFieldSize = 0.2f) : mFieldSize(pFieldSize) {}

    std::string name() const override { return "new area"; }
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override { return (mFields.size() - 1.0f) * mFieldSize; } ///< without the first field

protected:
    std::array<int, 3> field(const Vectorf<3>& pPosition) const;

    float mFieldSize;
    Vectorf<3> mStart = Vectorf<3>::Zero(); ///< in the middle of the first field
    std::set<std::array<int, 3>> mFields = { { { 0, 0, 0 } } };
};

/// Length of the path, which doesn't have to lead anywhere.
///
/// The path consists of straight lines between the positions after each interval. With a longer interval, such as 66
/// steps (2 seconds), rocking to and fro or pushing against a wall has little effect.
class PathFitness : public FitnessFunction
{
public:
    explicit PathFitness(int pIntervalSteps = 1) : mIntervalSteps(pIntervalSteps) {}

    std::string name() const override { return "path"; }
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override { return mLength + (mPosition - mIntervalStart).norm(); }

protected:
    int mIntervalSteps;
    int mIntervalStep = 0;
    Vectorf<3> mIntervalStart = Vectorf<3>::Zero();
    Vectorf<3> mPosition = Vectorf<3>::Zero();
    float mLength = 0.0f; ///< of the complete intervals
};

/// Part of the time during which some part of the body touches the ground, 0 to 1. Collision boundaries also count.
/// Needs an active ground, or a boundary with friction.
///
/// Use it as a factor, so that creatures walk instead of hopping:
///
///     fitness.add(std::make_unique<DistanceFitness>());
///     fitness.multiply(std::make_unique<GroundContactFitness>(), 4.0f);
class GroundContactFitness : public AverageFitness
{
public:
    std::string name() const override { return "ground contact"; }
    static bool groundExists(); ///< or a boundary with friction
    void check() const override;

protected:
    float measure(const Creature& pCreature) const override;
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
