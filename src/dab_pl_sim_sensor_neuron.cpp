/** \file dab_pl_sim_sensor_neuron.cpp
*/

#include "dab_pl_sim_sensor_neuron.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"

using namespace dab;
using namespace dab::pl;

SensorNeuron::SensorNeuron(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: mName(pName)
, mNeuron(NeuralSimulation::get().neuron(pNeuronName))
, mBodySegment(BodySimulation::get().bodySegment(pSegmentName))
, mSpring(nullptr)
, mEffectScale(1.0f)
{
    if (mBodySegment != nullptr)
    {
        mSpring = mBodySegment->spring(pSpringIndex);
        mBodySegment->addSensorNeuron(this);
    }

    BodySimulation::get().addSensorNeuron(this);
}

SensorNeuron::SensorNeuron(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring)
: mName(pName)
, mNeuron(pNeuron)
, mBodySegment(nullptr)
, mSpring(pSpring)
, mEffectScale(1.0f)
{
    BodySimulation::get().addSensorNeuron(this);
}

SensorNeuron::~SensorNeuron()
{
    if (mBodySegment != nullptr) mBodySegment->removeSensorNeuron(this);
    BodySimulation::get().removeSensorNeuron(this);
}

float
SensorNeuron::activity() const
{
    return mNeuron != nullptr ? mNeuron->activity() : 0.0f;
}

void
SensorNeuron::setNeuralActivity(float pSensorValue)
{
    const float newActivity = mNeuron->minActivity() + (mNeuron->maxActivity() - mNeuron->minActivity()) * pSensorValue;

    mNeuron->setActivity(mNeuron->activity() + (newActivity - mNeuron->activity()) * mEffectScale);
    mNeuron->update();
}

SensorNeuron::operator std::string() const
{
    return "name : " + mName + "\n"
        "neuron : " + (mNeuron != nullptr ? mNeuron->name() : "") + "\n"
        "bodySegment : " + (mBodySegment != nullptr ? mBodySegment->name() : "") + "\n"
        "effectScale : " + std::to_string(mEffectScale) + "\n";
}
