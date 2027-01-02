/** \file dab_pl_evo_fitness.cpp
*/

#include "dab_pl_evo_fitness.h"
#include "dab_pl_evo_fitness_function.h"

#include <algorithm>
#include <cmath>
#include <sstream>

using namespace dab::pl;

Fitness::Fitness() = default;

Fitness::~Fitness() = default;

void
Fitness::add(std::unique_ptr<FitnessFunction> pFunction, float pWeight)
{
    mTerms.push_back({ std::move(pFunction), pWeight });
}

void
Fitness::multiply(std::unique_ptr<FitnessFunction> pFunction, float pStrictness)
{
    mFactors.push_back({ std::move(pFunction), pStrictness });
}

void
Fitness::clear()
{
    mTerms.clear();
    mFactors.clear();
}

std::string
Fitness::name() const
{
    std::ostringstream stream;
    for (const Part& part : mTerms)
    {
        const bool first = &part == &mTerms.front();
        if (part.mWeight < 0.0f) stream << (first ? "-" : " - ");
        else if (!first) stream << " + ";

        if (std::abs(part.mWeight) != 1.0f) stream << std::abs(part.mWeight) << " ";
        stream << part.mFunction->name();
    }

    std::string name = stream.str();
    if (mTerms.size() > 1 && !mFactors.empty()) name = "(" + name + ")";

    for (const Part& part : mFactors)
    {
        std::ostringstream factor;
        factor << (name.empty() ? "" : " * ") << part.mFunction->name();
        if (part.mWeight != 1.0f) factor << "^" << part.mWeight;
        name += factor.str();
    }

    return name;
}

void
Fitness::check() const
{
    for (const Part& part : mTerms) part.mFunction->check();
    for (const Part& part : mFactors) part.mFunction->check();
}

void
Fitness::start(const Creature& pCreature)
{
    for (Part& part : mTerms) part.mFunction->start(pCreature);
    for (Part& part : mFactors) part.mFunction->start(pCreature);
}

void
Fitness::update(const Creature& pCreature)
{
    for (Part& part : mTerms) part.mFunction->update(pCreature);
    for (Part& part : mFactors) part.mFunction->update(pCreature);
}

float
Fitness::value() const
{
    float value = mTerms.empty() ? 1.0f : 0.0f;
    for (const Part& part : mTerms) value += part.mFunction->value() * part.mWeight;
    if (value <= 0.0f) return value;

    for (const Part& part : mFactors) value *= std::pow(std::max(part.mFunction->value(), 0.0f), part.mWeight);

    return value;
}
