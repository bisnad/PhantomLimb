/** \file dab_pl_sim_neuron.h
*/

#pragma once

#include <ostream>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class NeuralConnection;

/// A neuron collects activity, and passes it on to its output connections when it fires.
///
/// It fires if its activity has reached the fire threshold and its refractory period is over.
/// Neurons register themselves with the NeuralSimulation. If the name of a neuron is already
/// taken, the neuron exists but does not take part in the simulation.
/// Deleting a neuron also deletes its connections, motors and sensors.
class Neuron
{
public:
    friend class NeuralConnection;
    friend class NeuronSetting;
    friend class SerializeTools;
    friend class SimulationSettingsManager;

    Neuron();
    Neuron(float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod);
    Neuron(const std::string& pName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod);
    ~Neuron();

    // a copy would have the same name
    Neuron(const Neuron& pNeuron) = delete;
    Neuron& operator=(const Neuron& pNeuron) = delete;

    unsigned int id() const { return mId; }
    const std::string& name() const { return mName; }

    /// Changes of the activity take effect at the end of the next simulation step.
    float activity() const { return mActivity; }
    void setActivity(float pActivity) { mBackupActivity = pActivity; }
    void addActivity(float pActivity) { mBackupActivity += pActivity; }

    /// The limits apply to gain and decay. Signals that arrive later in the same step can go beyond them.
    float minActivity() const { return mMinActivity; }
    void setMinActivity(float pMinActivity) { mMinActivity = pMinActivity; }
    float maxActivity() const { return mMaxActivity; }
    void setMaxActivity(float pMaxActivity) { mMaxActivity = pMaxActivity; }

    float gain() const { return mGain; } ///< added in each step
    void setGain(float pGain) { mGain = pGain; }
    float decay() const { return mDecay; } ///< subtracted in each step
    void setDecay(float pDecay) { mDecay = pDecay; }

    float fireThreshold() const { return mFireThreshold; }
    void setFireThreshold(float pFireThreshold) { mFireThreshold = pFireThreshold; }
    float fireDecay() const { return mFireDecay; } ///< subtracted when the neuron fires
    void setFireDecay(float pFireDecay) { mFireDecay = pFireDecay; }

    int refractoryPeriod() const { return mRefractoryPeriod; } ///< smallest number of steps between firing
    void setRefractoryPeriod(int pRefractoryPeriod) { mRefractoryPeriod = pRefractoryPeriod; }
    void resetCurrentRefractoryPeriod() { mCurrentRefractoryPeriod = 0; }

    unsigned int inputConnectionCount() const { return static_cast<unsigned int>(mInputConnections.size()); }
    unsigned int outputConnectionCount() const { return static_cast<unsigned int>(mOutputConnections.size()); }
    const std::vector<NeuralConnection*>& inputConnections() const { return mInputConnections; }
    const std::vector<NeuralConnection*>& outputConnections() const { return mOutputConnections; }

    /// Whether there is a connection in any direction.
    bool isConnected(const Neuron* pNeuron) const;

    /// Connects the output of this neuron to pNeuron. Returns nullptr if this connection exists already.
    /// In this case, the second version changes the scale and delay of the existing connection.
    NeuralConnection* connect(Neuron* pNeuron);
    NeuralConnection* connect(Neuron* pNeuron, float pScale, int pDelay);
    void disconnect(Neuron* pNeuron);

    /// First part of a simulation step: fires, and calculates the next activity.
    void update();

    /// Second part of a simulation step: the next activity becomes the current one.
    void refresh() { mActivity = mBackupActivity; }

    operator std::string() const;

    friend std::ostream& operator<<(std::ostream& pOstream, const Neuron& pNeuron)
    {
        return pOstream << std::string(pNeuron);
    }

protected:
    NeuralConnection* outputConnection(const Neuron* pNeuron) const;
    void limitActivity();

    std::vector<NeuralConnection*> mInputConnections;
    std::vector<NeuralConnection*> mOutputConnections;

    static unsigned int sId;
    unsigned int mId;
    std::string mName;

    float mActivity;
    float mBackupActivity; ///< the next activity
    float mMinActivity;
    float mMaxActivity;
    float mGain;
    float mDecay;
    float mFireThreshold;
    float mFireDecay;
    int mRefractoryPeriod;
    int mCurrentRefractoryPeriod; ///< remaining steps
};

} // namespace pl

} // namespace dab
