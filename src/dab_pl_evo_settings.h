/** \file dab_pl_evo_settings.h
*/

#pragma once

namespace dab
{

namespace pl
{

/// Time is counted in steps of the simulation, not in seconds. So the result doesn't depend on how fast the
/// computer is, and an evolution can run faster than real time.
struct EvolutionSettings
{
    int mPopulationSize = 30;
    int mTournamentSize = 3; ///< the best one of this many random genotypes becomes a parent
    int mEliteCount = 1; ///< the best genotypes that are kept unchanged
    float mRecombinationProbability = 0.6f; ///< for each chromosome

    // defaults: 4 and 8 seconds at 33 steps per second

    int mOffsetSteps = 132; ///< before the fitness is measured, so that the creature can start to move
    int mDurationSteps = 264; ///< during which the fitness is measured

    /// Turns the creature to a random direction in the XY plane. The direction changes with each generation,
    /// but it is the same for all genotypes of a generation. Motors at the first spring pull it back.
    bool mRandomDirection = false;

    /// A creature gets the worst possible fitness if a spring becomes this many times longer than its rest
    /// length. Otherwise, evolution would prefer creatures that make the simulation unstable.
    float mMaxStretch = 5.0f;
};

} // namespace pl

} // namespace dab
