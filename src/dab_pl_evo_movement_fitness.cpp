/** \file dab_pl_evo_movement_fitness.cpp
*/

#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_creature.h"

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
