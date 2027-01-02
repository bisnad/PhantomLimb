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
ForwardFitness::start(const Creature& pCreature)
{
    mDistance = 0.0f;
    mPosition = pCreature.center();
    mDirection = pCreature.direction();
}

void
ForwardFitness::update(const Creature& pCreature)
{
    const Vectorf<3> position = pCreature.center();
    const Vectorf<3> direction = pCreature.direction();
    mDistance += (position - mPosition).dot(0.5f * (mDirection + direction));
    mPosition = position;
    mDirection = direction;
}

void
NewAreaFitness::start(const Creature& pCreature)
{
    mStart = pCreature.center();
    mFields = { field(mStart) };
}

void
NewAreaFitness::update(const Creature& pCreature)
{
    const Vectorf<3> position = pCreature.center();
    if (position.allFinite()) mFields.insert(field(position));
}

std::array<int, 3>
NewAreaFitness::field(const Vectorf<3>& pPosition) const
{
    std::array<int, 3> result;
    for (int d = 0; d < 3; ++d) result[d] = static_cast<int>(std::floor((pPosition[d] - mStart[d]) / mFieldSize + 0.5f));

    return result;
}

void
PathFitness::start(const Creature& pCreature)
{
    mPosition = mIntervalStart = pCreature.center();
    mIntervalStep = 0;
    mLength = 0.0f;
}

void
PathFitness::update(const Creature& pCreature)
{
    mPosition = pCreature.center();
    if (++mIntervalStep < mIntervalSteps) return;

    mLength += (mPosition - mIntervalStart).norm();
    mIntervalStart = mPosition;
    mIntervalStep = 0;
}

bool
GroundContactFitness::groundExists()
{
    const std::vector<Boundary*>& boundaries = BodySimulation::get().boundaries();

    return SpringSimulation::get().ground().active() || std::any_of(boundaries.begin(), boundaries.end(), [](const Boundary* pBoundary) { return pBoundary->rubs(); });
}

void
GroundContactFitness::check() const
{
    if (!groundExists()) throw EvolutionException("the fitness needs a ground or a boundary with friction");
}

float
GroundContactFitness::measure(const Creature& pCreature) const
{
    // several parts of the body can take turns within one step of the simulation
    float touch = 0.0f;
    for (const MassPoint* point : pCreature.massPoints()) touch += point->touch();

    return std::min(touch, 1.0f);
}

float
ActivityFitness::measure(const Creature& pCreature) const
{
    return pCreature.speed();
}
