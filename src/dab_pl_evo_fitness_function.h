/** \file dab_pl_evo_fitness_function.h
*/

#pragma once

#include <functional>
#include <string>

namespace dab
{

namespace pl
{

class Creature;

/// Measures how well a creature does something. Evolution looks for creatures with a large value.
/// Derive from this class, or use a CustomFitness, to evolve creatures for other purposes.
class FitnessFunction
{
public:
    virtual ~FitnessFunction() = default;

    virtual std::string name() const = 0;

    /// Throws an EvolutionException if something is missing, such as a skeleton. Called once before the evolution.
    virtual void check() const {}

    virtual void start(const Creature& pCreature) = 0; ///< before the first step that is measured
    virtual void update(const Creature& pCreature) = 0; ///< after each step
    virtual float value() const = 0;
};

/// Base class for fitness functions that measure something in each step. The value is the average.
class AverageFitness : public FitnessFunction
{
public:
    void start(const Creature& pCreature) override;
    void update(const Creature& pCreature) override;
    float value() const override;

protected:
    virtual float measure(const Creature& pCreature) const = 0;

private:
    double mSum = 0.0;
    int mStepCount = 0;
};

/// Calls a function in each step. This creature rises as high as possible:
///
///     CustomFitness("height", [](const Creature& pCreature) { return pCreature.center().y(); })
class CustomFitness : public AverageFitness
{
public:
    using Function = std::function<float(const Creature&)>;

    CustomFitness(const std::string& pName, const Function& pFunction) : mName(pName), mFunction(pFunction) {}

    std::string name() const override { return mName; }

protected:
    float measure(const Creature& pCreature) const override { return mFunction(pCreature); }

    std::string mName;
    Function mFunction;
};

} // namespace pl

} // namespace dab
