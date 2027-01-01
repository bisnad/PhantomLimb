/** \file dab_pl_evo_movement_fitness.cpp
*/

#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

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

void
WalkingFitness::check() const
{
    if (!SpringSimulation::get().ground().active()) throw EvolutionException("the walking fitness needs a ground");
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
    const Vectorf<3> movement = mEnd - mStart;

    return std::hypot(movement.x(), movement.z()) * std::pow(groundContact(), mStrictness);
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
