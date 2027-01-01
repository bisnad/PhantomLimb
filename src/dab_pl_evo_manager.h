/** \file dab_pl_evo_manager.h
*/

#pragma once

#include "dab_pl_evo_fitness.h"
#include "dab_pl_evo_phenotype.h"
#include "dab_pl_evo_population.h"
#include "dab_pl_evo_random.h"
#include "dab_pl_evo_settings.h"
#include "dab_pl_skeleton_recorder.h"

// part of ofxDabBase
#include "dab_singleton.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// The result of one generation.
struct GenerationResult
{
    float mBestFitness;
    float mAverageFitness;
    int mBestIndividual;
};

/// Evolves the neural network of a creature, so that its fitness gets as large as possible. The body of the
/// creature stays the same.
///
/// The genotypes of a generation are tried out one after the other, by the creature in the simulation. Other
/// creatures continue to live at the same time. Example:
///
///     EvolutionManager& evolution = EvolutionManager::get();
///     evolution.fitness().add(std::make_unique<DistanceFitness>());
///     evolution.start("creature0_segment0");
///
///     // in each frame, several times if the evolution should be faster
///     BodySimulation::get().update();
///     evolution.update();
///
/// For a creature without a network, call NetworkBuilder::build() first, or start with Genotype::newNetwork().
class EvolutionManager : public Singleton<EvolutionManager>
{
public:
    EvolutionSettings& settings() { return mSettings; } ///< don't change the population size during an evolution
    const EvolutionSettings& settings() const { return mSettings; }

    /// What the creature should achieve. Don't change this during an evolution.
    Fitness& fitness() { return mFitness; }

    /// If this contains something, it is played for each genotype from the beginning.
    SkeletonRecorder& skeletonRecorder() { return mSkeletonRecorder; }

    /// Only for new networks.
    void setMotorExclusions(const std::vector<MotorExclusion>& pMotorExclusions) { mMotorExclusions = pMotorExclusions; }

    void setSeed(unsigned int pSeed) { mRandom = RandomGenerator(pSeed); } ///< for repeating an evolution
    RandomGenerator& random() { return mRandom; }

    /// Saves each generation in this folder, and the best creature of each generation. Empty: nothing is saved.
    /// The names are the same as in the original software: genotypes_generation0.json and
    /// Generation0_Phenotype5.json.
    void setFolder(const std::string& pFolder) { mFolder = pFolder; }

    /// Evolves the network that the creature has. pSegmentName: any segment of the creature.
    /// The start functions throw an EvolutionException if this is not possible.
    void start(const std::string& pSegmentName, Population::Start pStart = Population::Start::Random);

    /// With a genotype that was created, and possibly configured, before.
    void start(const std::string& pSegmentName, const Genotype& pGenotype, Population::Start pStart);

    /// Continues with a saved generation and its settings. The creature must have the same body and, unless the
    /// evolution creates new networks, neurons with the same names. Also throws a SerializeException.
    void resume(const std::string& pSegmentName, const std::string& pFileName);

    /// Call this after each BodySimulation::update().
    void update();

    /// Ends the evolution. The creature returns to the place where it started, and keeps the best network so far.
    void stop();

    bool active() const { return mActive; }

    /// Why the evolution ended by itself, or why files could not be saved. Usually empty.
    const std::string& error() const { return mError; }

    int generation() const { return mGeneration; }
    int individual() const { return mIndividual; } ///< the genotype that is tried out at the moment
    int direction() const { return mDirection; } ///< see EvolutionSettings::mDirectionCount
    const Population& population() const { return mPopulation; }
    const std::vector<GenerationResult>& results() const { return mResults; } ///< since the start

    /// Gives the current genotype the worst fitness, and continues with the next one.
    void skipIndividual();

    /// Saves the creature as it is at the moment. Returns the name of the file. Throws an EvolutionException if
    /// there is no evolution, and a SerializeException if the file can't be written.
    std::string saveIndividual();

protected:
    void start(const std::string& pSegmentName, const Population& pPopulation, int pGeneration);
    void startIndividual();
    void startDirection();
    void finishDirection(float pFitness);
    void finishIndividual(float pFitness);
    void finishGeneration();
    void end(const std::string& pError);
    void trySave(const std::function<void()>& pSave);
    void saveGeneration();
    void saveCreature(const std::string& pFileName) const;
    void reset(const Genotype& pGenotype); ///< the creature at its original place with a new network
    std::string creatureFileName(int pIndividual, const std::string& pEnding) const;

    EvolutionSettings mSettings;
    Fitness mFitness;
    SkeletonRecorder mSkeletonRecorder;
    std::vector<MotorExclusion> mMotorExclusions;
    RandomGenerator mRandom;
    std::string mFolder;

    bool mActive = false;
    std::string mError;
    std::unique_ptr<Phenotype> mPhenotype;
    Population mPopulation;
    std::vector<GenerationResult> mResults;
    Genotype mBestGenotype; ///< of the last generation
    float mBestFitness = Population::sWorstFitness;
    int mGeneration = 0;
    int mIndividual = 0;
    int mDirection = 0;
    float mFitnessSum = 0.0f; ///< of the directions so far
    int mStep = 0;
    float mAngle = 0.0f;
};

} // namespace pl

} // namespace dab
