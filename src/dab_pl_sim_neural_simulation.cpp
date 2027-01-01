/** \file dab_pl_sim_neural_simulation.cpp
 */

#include "dab_pl_sim_neural_simulation.h"

#include <algorithm>
#include <regex>
#include <set>

using namespace dab;
using namespace dab::pl;

void
NeuralSimulation::update()
{
    for (Neuron* neuron : mNeurons) neuron->update(); // also moves the signals in the output connections
    for (Neuron* neuron : mNeurons) neuron->refresh();

    // moves the signals a second time, as in the original software
    for (NeuralConnection* connection : mConnections) connection->update();
}

Neuron*
NeuralSimulation::neuron(unsigned int pIndex) const
{
    return pIndex < mNeurons.size() ? mNeurons[pIndex] : nullptr;
}

Neuron*
NeuralSimulation::neuron(const std::string& pName) const
{
    const auto entry = mNameNeuronMap.find(pName);

    return entry != mNameNeuronMap.end() ? entry->second : nullptr;
}

NeuralConnection*
NeuralSimulation::connection(const std::string& pName) const
{
    const auto entry = mNameConnectionMap.find(pName);

    return entry != mNameConnectionMap.end() ? entry->second : nullptr;
}

NeuralConnection*
NeuralSimulation::connection(const std::string& pNeuron1Name, const std::string& pNeuron2Name) const
{
    return connection(connectionName(pNeuron1Name, pNeuron2Name));
}

std::vector<Neuron*>
NeuralSimulation::neurons(const std::string& pNamePattern) const
{
    std::vector<Neuron*> result;

    try
    {
        const std::regex pattern(pNamePattern);

        for (Neuron* neuron : mNeurons)
        {
            if (std::regex_search(neuron->name(), pattern)) result.push_back(neuron);
        }
    }
    catch (const std::regex_error&)
    {
        result.clear();
    }

    return result;
}

std::vector<NeuralConnection*>
NeuralSimulation::connections(const std::string& pName1Pattern, const std::string& pName2Pattern) const
{
    std::vector<NeuralConnection*> result;

    try
    {
        const std::regex pattern1(pName1Pattern);
        const std::regex pattern2(pName2Pattern);

        for (const auto& entry : mNameConnectionMap)
        {
            if (std::regex_search(entry.first, pattern1) && std::regex_search(entry.first, pattern2)) result.push_back(entry.second);
        }
    }
    catch (const std::regex_error&)
    {
        result.clear();
    }

    return result;
}

void
NeuralSimulation::removeNeurons()
{
    const std::vector<Neuron*> allNeurons = mNeurons;

    for (Neuron* neuron : allNeurons)
    {
        const std::string& name = neuron->name();
        const bool external = name.compare(0, 8, "Skeleton") == 0 || name.find("IMU") != std::string::npos;

        if (!external) delete neuron;
    }
}

void
NeuralSimulation::removeIsolatedNeurons(const std::vector<const Neuron*>& pUsedNeurons)
{
    // follow the connections in both directions, starting from the used neurons
    std::set<const Neuron*> connectedNeurons(pUsedNeurons.begin(), pUsedNeurons.end());
    std::vector<const Neuron*> uncheckedNeurons(connectedNeurons.begin(), connectedNeurons.end());

    while (!uncheckedNeurons.empty())
    {
        const Neuron* neuron = uncheckedNeurons.back();
        uncheckedNeurons.pop_back();

        for (const NeuralConnection* connection : neuron->inputConnections())
        {
            if (connectedNeurons.insert(connection->neuron1()).second) uncheckedNeurons.push_back(connection->neuron1());
        }
        for (const NeuralConnection* connection : neuron->outputConnections())
        {
            if (connectedNeurons.insert(connection->neuron2()).second) uncheckedNeurons.push_back(connection->neuron2());
        }
    }

    const std::vector<Neuron*> allNeurons = mNeurons;

    for (Neuron* neuron : allNeurons)
    {
        if (connectedNeurons.count(neuron) == 0) delete neuron;
    }
}

void
NeuralSimulation::addNeuron(Neuron* pNeuron)
{
    if (mNameNeuronMap.insert({ pNeuron->name(), pNeuron }).second) mNeurons.push_back(pNeuron);
}

void
NeuralSimulation::removeNeuron(Neuron* pNeuron)
{
    // the name can belong to another neuron
    if (neuron(pNeuron->name()) != pNeuron) return;

    mNameNeuronMap.erase(pNeuron->name());
    mNeurons.erase(std::remove(mNeurons.begin(), mNeurons.end(), pNeuron), mNeurons.end());
}

void
NeuralSimulation::addConnection(NeuralConnection* pConnection)
{
    if (mNameConnectionMap.insert({ pConnection->name(), pConnection }).second) mConnections.push_back(pConnection);
}

void
NeuralSimulation::removeConnection(NeuralConnection* pConnection)
{
    if (connection(pConnection->name()) != pConnection) return;

    mNameConnectionMap.erase(pConnection->name());
    mConnections.erase(std::remove(mConnections.begin(), mConnections.end(), pConnection), mConnections.end());
}
