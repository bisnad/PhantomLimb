/** \file dab_pl_sim_neuron.cpp
*/

#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"

using namespace dab;
using namespace dab::pl;

unsigned int Neuron::sId = 0;

Neuron::Neuron()
: Neuron(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0)
{}

Neuron::Neuron(float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod)
: Neuron("neuron" + std::to_string(sId), pActivity, pMinActivity, pMaxActivity, pGain, pDecay, pFireThreshold, pFireDecay, pRefractoryPeriod)
{}

Neuron::Neuron(const std::string& pName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod)
: mId(sId++)
, mName(pName)
, mActivity(pActivity)
, mBackupActivity(pActivity)
, mMinActivity(pMinActivity)
, mMaxActivity(pMaxActivity)
, mGain(pGain)
, mDecay(pDecay)
, mFireThreshold(pFireThreshold)
, mFireDecay(pFireDecay)
, mRefractoryPeriod(pRefractoryPeriod)
, mCurrentRefractoryPeriod(0)
{
    NeuralSimulation::get().addNeuron(this);
}

Neuron::~Neuron()
{
    BodySimulation::get().removeNeuron(this);
    NeuralSimulation::get().removeNeuron(this);

    // connections remove themselves from both of their neurons
    while (!mInputConnections.empty()) delete mInputConnections.back();
    while (!mOutputConnections.empty()) delete mOutputConnections.back();
}

bool
Neuron::isConnected(const Neuron* pNeuron) const
{
    return outputConnection(pNeuron) != nullptr || pNeuron->outputConnection(this) != nullptr;
}

NeuralConnection*
Neuron::outputConnection(const Neuron* pNeuron) const
{
    for (NeuralConnection* connection : mOutputConnections)
    {
        if (connection->neuron2() == pNeuron) return connection;
    }

    return nullptr;
}

NeuralConnection*
Neuron::connect(Neuron* pNeuron)
{
    if (outputConnection(pNeuron) != nullptr) return nullptr;

    return new NeuralConnection(this, pNeuron, 1.0f, 0);
}

NeuralConnection*
Neuron::connect(Neuron* pNeuron, float pScale, int pDelay)
{
    NeuralConnection* connection = outputConnection(pNeuron);

    if (connection != nullptr)
    {
        connection->setScale(pScale);
        connection->setDelay(pDelay);

        return nullptr;
    }

    return new NeuralConnection(this, pNeuron, pScale, pDelay);
}

void
Neuron::disconnect(Neuron* pNeuron)
{
    delete outputConnection(pNeuron);
}

void
Neuron::limitActivity()
{
    if (mBackupActivity < mMinActivity) mBackupActivity = mMinActivity;
    else if (mBackupActivity > mMaxActivity) mBackupActivity = mMaxActivity;
}

void
Neuron::update()
{
    if (mCurrentRefractoryPeriod > 0) mCurrentRefractoryPeriod -= 1;

    const bool fires = mCurrentRefractoryPeriod <= 0 && !(mActivity < mFireThreshold);

    for (NeuralConnection* connection : mOutputConnections)
    {
        if (fires) connection->queue(mActivity);
        connection->update();
    }

    if (fires)
    {
        mBackupActivity -= mFireDecay;
        mCurrentRefractoryPeriod = mRefractoryPeriod;
    }

    mBackupActivity += mGain;
    limitActivity();

    mBackupActivity -= mDecay;
    limitActivity();
}

Neuron::operator std::string() const
{
    return "Neuron\n"
        "id : " + std::to_string(mId) + "\n"
        "name : " + mName + "\n"
        "activity : " + std::to_string(mActivity) + "\n"
        "minActivity : " + std::to_string(mMinActivity) + "\n"
        "maxActivity : " + std::to_string(mMaxActivity) + "\n"
        "fireThreshold : " + std::to_string(mFireThreshold) + "\n"
        "fireDecay : " + std::to_string(mFireDecay) + "\n"
        "gain : " + std::to_string(mGain) + "\n"
        "decay : " + std::to_string(mDecay) + "\n"
        "refractoryPeriod : " + std::to_string(mRefractoryPeriod) + "\n";
}
