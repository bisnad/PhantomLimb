/** \file dab_pl_sim_neural_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 5/16/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#pragma once

#include "dab_singleton.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_neural_connection.h"

#include <map>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Updates all neurons and the connections between them.
/// Neurons and connections register themselves here. The simulation does not own them.
class NeuralSimulation : public Singleton<NeuralSimulation>
{
public:
    friend class Neuron;
    friend class NeuralConnection;
    friend class SerializeTools;

    /// One simulation step.
    void update();

    const std::vector<Neuron*>& neurons() const { return mNeurons; }
    const std::vector<NeuralConnection*>& connections() const { return mConnections; }

    // these functions return nullptr if there is no match
    Neuron* neuron(unsigned int pIndex) const;
    Neuron* neuron(const std::string& pName) const;
    NeuralConnection* connection(const std::string& pName) const;
    NeuralConnection* connection(const std::string& pNeuron1Name, const std::string& pNeuron2Name) const;

    // these functions use regular expressions, and return an empty list if a pattern is invalid

    std::vector<Neuron*> neurons(const std::string& pNamePattern) const;

    /// Connections with a name that contains both patterns, in any order. Sorted by name.
    std::vector<NeuralConnection*> connections(const std::string& pName1Pattern, const std::string& pName2Pattern) const;

    /// Deletes all neurons, except those of external sensors (names that start with "Skeleton" or contain "IMU").
    void removeNeurons();

    /// Deletes all neurons that have no direct or indirect connection to any of the given neurons.
    /// Usually called with BodySimulation::usedNeurons().
    void removeIsolatedNeurons(const std::vector<const Neuron*>& pUsedNeurons);

    /// Whether a neuron belongs to a skeleton or another device and not to a creature.
    static bool isExternal(const std::string& pNeuronName) { return pNeuronName.compare(0, 8, "Skeleton") == 0 || pNeuronName.find("IMU") != std::string::npos; }

    static std::string connectionName(const std::string& pNeuron1Name, const std::string& pNeuron2Name) { return pNeuron1Name + "_" + pNeuron2Name; }

protected:
    void addNeuron(Neuron* pNeuron);
    void removeNeuron(Neuron* pNeuron);
    void addConnection(NeuralConnection* pConnection);
    void removeConnection(NeuralConnection* pConnection);

    std::vector<Neuron*> mNeurons;
    std::map<std::string, Neuron*> mNameNeuronMap;
    std::vector<NeuralConnection*> mConnections;
    std::map<std::string, NeuralConnection*> mNameConnectionMap;
};

} // namespace pl

} // namespace dab
