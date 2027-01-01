/** \file dab_pl_evo_movement_fitness.cpp
*/

#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

namespace
{

float horizontalDistance(const Vectorf<3>& pStart, const Vectorf<3>& pEnd) { return std::hypot(pEnd.x() - pStart.x(), pEnd.z() - pStart.z()); }

} // namespace

void
DistanceFitness::start(const Creature& pCreature)
{
    mStart = mEnd = pCreature.center();
}

void
DistanceFitness::update(const Creature& pCreature)
{
    mEnd = pCreature.center();
}

DirectionFitness::DirectionFitness(const Vectorf<3>& pDirection, float pSidewaysScale)
: mDirection(pDirection.normalized())
, mSidewaysScale(pSidewaysScale)
{}

float
DirectionFitness::value() const
{
    const Vectorf<3> movement = mEnd - mStart;
    const float forward = movement.dot(mDirection);

    return forward - mSidewaysScale * (movement - forward * mDirection).norm();
}

bool
WalkingFitness::groundExists()
{
    const std::vector<Boundary*>& boundaries = BodySimulation::get().boundaries();

    return SpringSimulation::get().ground().active() || std::any_of(boundaries.begin(), boundaries.end(), [](const Boundary* pBoundary) { return pBoundary->rubs(); });
}

void
WalkingFitness::check() const
{
    if (!groundExists()) throw EvolutionException("the walking fitness needs a ground or a boundary with friction");
}

void
WalkingFitness::start(const Creature& pCreature)
{
    DistanceFitness::start(pCreature);
    mContact = 0.0;
    mStepCount = 0;
}

void
WalkingFitness::update(const Creature& pCreature)
{
    DistanceFitness::update(pCreature);

    // several parts of the body can take turns within one step of the simulation
    float touch = 0.0f;
    for (const MassPoint* point : pCreature.massPoints()) touch += point->touch();
    mContact += std::min(touch, 1.0f);
    ++mStepCount;
}

float
WalkingFitness::value() const
{
    return distance() * std::pow(groundContact(), mStrictness);
}

float
WalkingFitness::distance() const
{
    return horizontalDistance(mStart, mEnd);
}

void
WalkingPathFitness::start(const Creature& pCreature)
{
    WalkingFitness::start(pCreature);
    mIntervalStep = 0;
    mPathLength = 0.0f;
    mIntervalStart = mStart;
}

void
WalkingPathFitness::update(const Creature& pCreature)
{
    WalkingFitness::update(pCreature);
    if (++mIntervalStep < mIntervalSteps) return;

    mPathLength += horizontalDistance(mIntervalStart, mEnd);
    mIntervalStart = mEnd;
    mIntervalStep = 0;
}

float
WalkingPathFitness::distance() const
{
    return mPathLength + horizontalDistance(mIntervalStart, mEnd);
}

void
PathFitness::start(const Creature& pCreature)
{
    mPosition = pCreature.center();
    mLength = 0.0f;
}

void
PathFitness::update(const Creature& pCreature)
{
    const Vectorf<3> position = pCreature.center();
    mLength += (position - mPosition).norm();
    mPosition = position;
}

float
ActivityFitness::measure(const Creature& pCreature) const
{
    return pCreature.speed();
}
