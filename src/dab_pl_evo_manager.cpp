/** \file dab_pl_evo_manager.cpp
*/

#include "dab_pl_evo_manager.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_fitness_function.h"
#include "dab_pl_evo_format.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const float sPi = 3.14159265f;

} // namespace

// start and stop

void
EvolutionManager::start(const std::string& pSegmentName, Population::Start pStart)
{
    start(pSegmentName, Genotype::existingNetwork(Creature(pSegmentName)), pStart);
}

void
EvolutionManager::start(const std::string& pSegmentName, const Genotype& pGenotype, Population::Start pStart)
{
    start(pSegmentName, Population(pGenotype, mSettings.mPopulationSize, pStart, mRandom), 0);
}

void
EvolutionManager::resume(const std::string& pSegmentName, const std::string& pFileName)
{
    const EvolutionData data = EvolutionFormat::read(SerializeTools::load(pFileName));

    const EvolutionSettings settings = mSettings;
    mSettings = data.mSettings;
    try
    {
        start(pSegmentName, Population(data.mGenotypes), data.mGeneration);
    }
    catch (const EvolutionException&)
    {
        mSettings = settings;
        throw;
    }
}

void
EvolutionManager::start(const std::string& pSegmentName, const Population& pPopulation, int pGeneration)
{
    if (mActive) throw EvolutionException("an evolution is running already");
    if (mFitness.empty()) throw EvolutionException("there is no fitness function");
    mFitness.check();
    if (pPopulation.genotype(0).motors().geneCount() == 0) throw EvolutionException("the creature has no motors");

    std::unique_ptr<Phenotype> phenotype(new Phenotype(Creature(pSegmentName), mMotorExclusions));
    phenotype->build(pPopulation.genotype(0)); // throws an exception if the genotype doesn't fit to the creature

    mPhenotype = std::move(phenotype);
    mPopulation = pPopulation;
    mGeneration = pGeneration;
    mIndividual = 0;
    mAngle = mSettings.mRandomDirection ? mRandom.number(-sPi, sPi) : 0.0f;
    mResults.clear();
    mBestGenotype = mPopulation.genotype(0);
    mBestFitness = Population::sWorstFitness;
    mError.clear();
    mActive = true;

    saveGeneration();
    startIndividual();
}

void
EvolutionManager::stop()
{
    if (!mActive) return;
    mActive = false;

    // the current generation can be better already
    const size_t best = mPopulation.best();
    if (mPopulation.fitness(best) > mBestFitness) mBestGenotype = mPopulation.genotype(best);

    mAngle = 0.0f;
    mDirection = 0;
    if (mPhenotype->creature().exists()) reset(mBestGenotype);
}

void
EvolutionManager::reset(const Genotype& pGenotype)
{
    mPhenotype->build(pGenotype);
    mPhenotype->creature().reset(mAngle + 2.0f * sPi * mDirection / std::max(mSettings.mDirectionCount, 1), mSettings.mDirectionAxis);
}

// evaluation

void
EvolutionManager::update()
{
    if (!mActive) return;
    if (!mPhenotype->creature().exists())
    {
        end("the creature has been changed or removed");
        return;
    }

    const Creature& creature = mPhenotype->creature();
    ++mStep;
    if (mStep > mSettings.mOffsetSteps) mFitness.update(creature);

    if (!(creature.stretch() <= mSettings.mMaxStretch)) finishIndividual(Population::sWorstFitness);
    else if (mStep >= mSettings.mOffsetSteps + std::max(mSettings.mDurationSteps, 1)) finishDirection(mFitness.value());
    else
    {
        if (mStep == mSettings.mOffsetSteps) mFitness.start(creature);
        mSkeletonRecorder.play();
    }
}

void
EvolutionManager::end(const std::string& pError)
{
    mError = pError;
    mActive = false;
}

void
EvolutionManager::startIndividual()
{
    mDirection = 0;
    mFitnessSum = 0.0f;
    startDirection();
}

void
EvolutionManager::finishDirection(float pFitness)
{
    mFitnessSum += pFitness;
    ++mDirection;

    if (mDirection >= mSettings.mDirectionCount)
    {
        finishIndividual(mFitnessSum / mDirection);
        return;
    }

    try
    {
        startDirection();
    }
    catch (const EvolutionException& exception)
    {
        end(exception.what()); // the creature or a part of its network has been removed
    }
}

void
EvolutionManager::startDirection()
{
    mStep = 0;
    reset(mPopulation.genotype(mIndividual));

    if (!mSkeletonRecorder.empty())
    {
        // the skeleton also starts in the same way each time
        for (Neuron* neuron : NeuralSimulation::get().neurons("^Skeleton"))
        {
            neuron->setActivity(0.0f);
            neuron->refresh();
            neuron->resetCurrentRefractoryPeriod();
        }
        mSkeletonRecorder.rewind();
        mSkeletonRecorder.play();
    }

    if (mSettings.mOffsetSteps <= 0) mFitness.start(mPhenotype->creature());
}

void
EvolutionManager::finishIndividual(float pFitness)
{
    mPopulation.setFitness(mIndividual, pFitness);
    ++mIndividual;
    mDirection = 0;

    try
    {
        if (mIndividual >= static_cast<int>(mPopulation.size())) finishGeneration();
        startIndividual();
    }
    catch (const EvolutionException& exception)
    {
        end(exception.what()); // the creature or a part of its network has been removed
    }
}

void
EvolutionManager::skipIndividual()
{
    if (mActive) finishIndividual(Population::sWorstFitness);
}

void
EvolutionManager::finishGeneration()
{
    const size_t best = mPopulation.best();
    mBestGenotype = mPopulation.genotype(best);
    mBestFitness = mPopulation.fitness(best);
    mResults.push_back({ mBestFitness, mPopulation.averageFitness(), static_cast<int>(best) });

    if (!mFolder.empty())
    {
        reset(mBestGenotype);
        trySave([&] { saveCreature(creatureFileName(static_cast<int>(best), "")); });
    }

    mPopulation.createNextGeneration(mSettings, mRandom);
    ++mGeneration;
    mIndividual = 0;
    if (mSettings.mRandomDirection) mAngle = mRandom.number(-sPi, sPi);

    saveGeneration();
}

// files

/// The evolution continues if a file can't be written.
void
EvolutionManager::trySave(const std::function<void()>& pSave)
{
    try
    {
        pSave();
    }
    catch (const SerializeException& exception)
    {
        mError = exception.what();
    }
}

void
EvolutionManager::saveGeneration()
{
    if (mFolder.empty()) return;

    EvolutionData data;
    data.mGeneration = mGeneration;
    data.mSettings = mSettings;
    for (size_t gI = 0; gI < mPopulation.size(); ++gI) data.mGenotypes.push_back(mPopulation.genotype(gI));

    trySave([&] { SerializeTools::save(EvolutionFormat::write(data), mFolder + "/genotypes_generation" + std::to_string(mGeneration) + ".json"); });
}

void
EvolutionManager::saveCreature(const std::string& pFileName) const
{
    SerializeTools::get().saveCreature(mPhenotype->creature().segments().front()->name(), pFileName);
}

std::string
EvolutionManager::creatureFileName(int pIndividual, const std::string& pEnding) const
{
    return (mFolder.empty() ? "" : mFolder + "/") + "Generation" + std::to_string(mGeneration) + "_Phenotype" + std::to_string(pIndividual) + pEnding + ".json";
}

std::string
EvolutionManager::saveIndividual()
{
    if (!mActive) throw EvolutionException("there is no evolution");

    const std::string fileName = creatureFileName(mIndividual, "_Handpicked");
    saveCreature(fileName);

    return fileName;
}
