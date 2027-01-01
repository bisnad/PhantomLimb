/** \file dab_pl_evo_random.h
*/

#pragma once

#include <random>

namespace dab
{

namespace pl
{

/// Random numbers for the evolution. With the same seed, it returns the same numbers on all platforms.
class RandomGenerator
{
public:
    RandomGenerator(); ///< different numbers each time
    explicit RandomGenerator(unsigned int pSeed);

    float number(float pMin, float pMax); ///< both included
    int integer(int pMin, int pMax); ///< both included
    bool chance(float pProbability); ///< true with this probability

protected:
    std::mt19937 mGenerator; // the distributions of the standard library differ between platforms
};

} // namespace pl

} // namespace dab
