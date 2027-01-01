/** \file dab_pl_evo_random.cpp
*/

#include "dab_pl_evo_random.h"

using namespace dab::pl;

namespace
{

const double sRange = 4294967296.0; // the generator returns 32 bits

} // namespace

RandomGenerator::RandomGenerator()
: mGenerator(std::random_device()())
{}

RandomGenerator::RandomGenerator(unsigned int pSeed)
: mGenerator(pSeed)
{}

float
RandomGenerator::number(float pMin, float pMax)
{
    return static_cast<float>(pMin + (static_cast<double>(pMax) - pMin) * (mGenerator() / (sRange - 1.0)));
}

int
RandomGenerator::integer(int pMin, int pMax)
{
    return static_cast<int>(pMin + static_cast<long long>((static_cast<double>(pMax) - pMin + 1.0) * (mGenerator() / sRange)));
}

bool
RandomGenerator::chance(float pProbability)
{
    return mGenerator() / sRange < pProbability;
}
