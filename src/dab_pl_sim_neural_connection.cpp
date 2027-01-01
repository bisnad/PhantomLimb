/** \file dab_pl_sim_neural_connection.cpp
*/

#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_neural_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

NeuralConnection::NeuralConnection(Neuron* pNeuron1, Neuron* pNeuron2, float pScale, int pDelay)
: mNeuron1(pNeuron1)
, mNeuron2(pNeuron2)
, mName(NeuralSimulation::connectionName(pNeuron1->name(), pNeuron2->name()))
, mActivityScale(pScale)
, mDelay(pDelay)
{
    mNeuron1->mOutputConnections.push_back(this);
    mNeuron2->mInputConnections.push_back(this);

    NeuralSimulation::get().addConnection(this);
}

NeuralConnection::~NeuralConnection()
{
    NeuralSimulation::get().removeConnection(this);

    std::vector<NeuralConnection*>& outputs = mNeuron1->mOutputConnections;
    std::vector<NeuralConnection*>& inputs = mNeuron2->mInputConnections;
    outputs.erase(std::remove(outputs.begin(), outputs.end(), this), outputs.end());
    inputs.erase(std::remove(inputs.begin(), inputs.end(), this), inputs.end());
}

void
NeuralConnection::queue(float pSignalValue)
{
    if (mActivityScale != 0.0f) mSignalQueue.push_back({ mDelay + 1, pSignalValue });
}

void
NeuralConnection::update()
{
    for (int sI = static_cast<int>(mSignalQueue.size()) - 1; sI >= 0; --sI)
    {
        NeuralSignal& signal = mSignalQueue[sI];
        signal.mDelay -= 1;

        if (signal.mDelay <= 0)
        {
            mNeuron2->addActivity(signal.mValue * mActivityScale);
            mSignalQueue.erase(mSignalQueue.begin() + sI);
        }
    }
}

NeuralConnection::operator std::string() const
{
    return "NeuralConnection\n"
        "name : " + mName + "\n"
        "neuron1 : " + mNeuron1->name() + "\n"
        "neuron2 : " + mNeuron2->name() + "\n"
        "activityScale : " + std::to_string(mActivityScale) + "\n"
        "delay : " + std::to_string(mDelay) + "\n";
}
