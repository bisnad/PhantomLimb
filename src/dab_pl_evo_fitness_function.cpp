/** \file dab_pl_evo_fitness_function.cpp
*/

#include "dab_pl_evo_fitness_function.h"

using namespace dab::pl;

void
AverageFitness::start(const Creature& pCreature)
{
    mSum = 0.0;
    mStepCount = 0;
}

void
AverageFitness::update(const Creature& pCreature)
{
    mSum += measure(pCreature);
    ++mStepCount;
}

float
AverageFitness::value() const
{
    return mStepCount > 0 ? static_cast<float>(mSum / mStepCount) : 0.0f;
}
