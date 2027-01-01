/** \file dab_pl_evo_fitness.cpp
*/

#include "dab_pl_evo_fitness.h"
#include "dab_pl_evo_fitness_function.h"

#include <cmath>
#include <sstream>

using namespace dab::pl;

Fitness::Fitness() = default;

Fitness::~Fitness() = default;

void
Fitness::add(std::unique_ptr<FitnessFunction> pFunction, float pWeight)
{
    mParts.push_back({ std::move(pFunction), pWeight });
}

void
Fitness::clear()
{
    mParts.clear();
}

std::string
Fitness::name() const
{
    std::ostringstream stream;
    for (const Part& part : mParts)
    {
        const bool first = &part == &mParts.front();
        if (part.mWeight < 0.0f) stream << (first ? "-" : " - ");
        else if (!first) stream << " + ";

        if (std::abs(part.mWeight) != 1.0f) stream << std::abs(part.mWeight) << " ";
        stream << part.mFunction->name();
    }

    return stream.str();
}

void
Fitness::check() const
{
    for (const Part& part : mParts) part.mFunction->check();
}

void
Fitness::start(const Creature& pCreature)
{
    for (Part& part : mParts) part.mFunction->start(pCreature);
}

void
Fitness::update(const Creature& pCreature)
{
    for (Part& part : mParts) part.mFunction->update(pCreature);
}

float
Fitness::value() const
{
    float sum = 0.0f;
    for (const Part& part : mParts) sum += part.mFunction->value() * part.mWeight;

    return sum;
}
