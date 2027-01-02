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

/// Combines small fitness functions. Each of them measures one thing, and a task can need several of them.
///
/// Terms are added up with different weights. The values of a function with a negative weight become as small as
/// possible. Factors are conditions: the sum is multiplied by them.
///
///     fitness.add(std::make_unique<DistanceFitness>());
///     fitness.add(std::make_unique<ActivityFitness>(), -0.5f); // but without wasting energy
///     fitness.multiply(std::make_unique<GroundContactFitness>(), 4.0f); // and without hopping
///
/// The result is (distance - 0.5 activity) * ground contact^4.
class Fitness
{
public:
    Fitness();
    ~Fitness();

    void add(std::unique_ptr<FitnessFunction> pFunction, float pWeight = 1.0f);

    /// For functions with values from 0 (not fulfilled) to 1. The higher the strictness, the more a small value reduces
    /// the fitness. Factors don't change a negative sum, because this would reward bad creatures.
    void multiply(std::unique_ptr<FitnessFunction> pFunction, float pStrictness = 1.0f);

    void clear();
    bool empty() const { return mTerms.empty() && mFactors.empty(); }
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
        float mWeight; ///< or the strictness of a factor
    };

    std::vector<Part> mTerms;
    std::vector<Part> mFactors;
};

} // namespace pl

} // namespace dab
