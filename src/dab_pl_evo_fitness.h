/** \file dab_pl_evo_fitness.h
*/

#pragma once

#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Creature;
class FitnessFunction;

/// The sum of several fitness functions with different weights. The values of a function with a negative weight
/// become as small as possible.
///
///     fitness.add(std::make_unique<DistanceFitness>());
///     fitness.add(std::make_unique<ActivityFitness>(), -0.5f); // but without wasting energy
class Fitness
{
public:
    Fitness();
    ~Fitness();

    void add(std::unique_ptr<FitnessFunction> pFunction, float pWeight = 1.0f);
    void clear();
    bool empty() const { return mParts.empty(); }
    std::string name() const; ///< such as "distance - 0.5 activity"

    // see FitnessFunction

    void check() const;
    void start(const Creature& pCreature);
    void update(const Creature& pCreature);
    float value() const;

protected:
    struct Part
    {
        std::unique_ptr<FitnessFunction> mFunction;
        float mWeight;
    };

    std::vector<Part> mParts;
};

} // namespace pl

} // namespace dab
