/** \file dab_pl_sim_motor_neuron.cpp
*/

#include "dab_pl_sim_motor_neuron.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

MotorNeuron::MotorNeuron(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: mName(pName)
, mNeuron(NeuralSimulation::get().neuron(pNeuronName))
, mBodySegment(BodySimulation::get().bodySegment(pSegmentName))
, mSpring(nullptr)
, mMinNeuralActivity(0.0f)
, mMaxNeuralActivity(1.0f)
, mEffectScale(1.0f)
{
    if (mBodySegment != nullptr)
    {
        mSpring = mBodySegment->spring(pSpringIndex);
        mBodySegment->addMotorNeuron(this);
    }

    BodySimulation::get().addMotorNeuron(this);
}

MotorNeuron::~MotorNeuron()
{
    if (mBodySegment != nullptr) mBodySegment->removeMotorNeuron(this);
    BodySimulation::get().removeMotorNeuron(this);
}

float
MotorNeuron::activity() const
{
    if (mNeuron == nullptr) return 0.0f;

    // without a range, the motor works like a switch
    if (mMinNeuralActivity == mMaxNeuralActivity) return mNeuron->activity() < mMinNeuralActivity ? 0.0f : 1.0f;

    return (mNeuron->activity() - mMinNeuralActivity) / (mMaxNeuralActivity - mMinNeuralActivity);
}

float
MotorNeuron::limitedActivity() const
{
    return std::max(0.0f, std::min(activity(), 1.0f));
}

MotorNeuron::operator std::string() const
{
    return "name : " + mName + "\n"
        "neuron : " + (mNeuron != nullptr ? mNeuron->name() : "") + "\n"
        "bodySegment : " + (mBodySegment != nullptr ? mBodySegment->name() : "") + "\n"
        "minNeuralActivity : " + std::to_string(mMinNeuralActivity) + "\n"
        "maxNeuralActivity : " + std::to_string(mMaxNeuralActivity) + "\n"
        "effectScale : " + std::to_string(mEffectScale) + "\n";
}
