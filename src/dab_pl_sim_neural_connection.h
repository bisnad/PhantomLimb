/** \file dab_pl_sim_neural_connection.h
*/

#pragma once

#include <ostream>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Neuron;

/// A signal on its way through a connection.
struct NeuralSignal
{
    int mDelay; ///< remaining delay
    float mValue;
};

/// Transmits signals from neuron 1 to neuron 2, with a delay.
/// Use Neuron::connect() and Neuron::disconnect() to create and delete connections.
class NeuralConnection
{
public:
    friend class Neuron;
    friend class NeuralConnectionSetting;
    friend class SerializeTools;
    friend class SimulationSettingsManager;

    NeuralConnection(const NeuralConnection& pConnection) = delete;
    NeuralConnection& operator=(const NeuralConnection& pConnection) = delete;

    /// The names of both neurons, such as "neuron1_neuron2".
    const std::string& name() const { return mName; }

    const Neuron* neuron1() const { return mNeuron1; }
    Neuron* neuron1() { return mNeuron1; }
    const Neuron* neuron2() const { return mNeuron2; }
    Neuron* neuron2() { return mNeuron2; }

    /// Signals are multiplied by this. Negative values inhibit neuron 2.
    float scale() const { return mActivityScale; }
    void setScale(float pScale) { mActivityScale = pScale; }

    /// Applies to signals that are sent from now on. One simulation step counts as a delay of 2,
    /// because the simulation moves signals twice per step, as in the original software.
    int delay() const { return mDelay; }
    void setDelay(int pDelay) { mDelay = pDelay; }

    const std::vector<NeuralSignal>& signalQueue() const { return mSignalQueue; }
    void clearQueue() { mSignalQueue.clear(); }

    /// Sends a signal.
    void queue(float pSignalValue);

    /// Moves all signals forward, and adds those that arrive to the activity of neuron 2.
    void update();

    operator std::string() const;

    friend std::ostream& operator<<(std::ostream& pOstream, const NeuralConnection& pConnection)
    {
        return pOstream << std::string(pConnection);
    }

protected:
    NeuralConnection(Neuron* pNeuron1, Neuron* pNeuron2, float pScale, int pDelay);
    ~NeuralConnection();

    Neuron* mNeuron1;
    Neuron* mNeuron2;
    std::string mName;

    std::vector<NeuralSignal> mSignalQueue;

    float mActivityScale;
    int mDelay;
};

} // namespace pl

} // namespace dab
