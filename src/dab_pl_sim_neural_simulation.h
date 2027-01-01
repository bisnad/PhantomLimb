/** \file dab_pl_sim_neural_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 5/16/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _dab_pl_sim_neural_simulation_h_
#define _dab_pl_sim_neural_simulation_h_

#include <string>
#include <vector>
#include <map>
#include "dab_singleton.h"

namespace dab
{

namespace pl
{

class NeuralConnection;

#pragma mark NeuralSignal Definition

class NeuralSignal
{
public:
    NeuralSignal();
    NeuralSignal(int pDelay, float pValue);
    NeuralSignal(const NeuralSignal& pSignal);
    ~NeuralSignal();

    const NeuralSignal& operator=(const NeuralSignal& pSignal);

    int mDelay;
    float mValue;
};

#pragma mark Neuron Definition

class Neuron
{
public:
    friend class NeuronSetting;
    friend class SimulationSettingsManager;

    Neuron();
    Neuron(float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod);
    Neuron(const std::string& pName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod);
    Neuron(const Neuron& pNeuron);
    ~Neuron();

    int id() const;
    const std::string& name() const;
    float minActivity() const;
    float maxActivity() const;
    float activity() const;
    float gain() const;
    float decay() const;
    float fireThreshold() const;
    float fireDecay() const;
    int refractoryPeriod() const;
    unsigned int inputConnectionCount() const;
    unsigned int outputConnectionCount() const;
    std::vector< NeuralConnection* >& inputConnections();
    std::vector< NeuralConnection* >& outputConnections();
    const std::vector< NeuralConnection* >& inputConnections() const;
    const std::vector< NeuralConnection* >& outputConnections() const;

    bool isConnected(Neuron* pNode) const;
    NeuralConnection* connect(Neuron* pNode);
    NeuralConnection* connect(Neuron* pNode, float pScale, unsigned int pDelay);
    void disconnect(Neuron* pNode);

    void setActivity(float pActivity);
    void addActivity(float pActivity);
    void setMinActivity(float pMinActivity);
    void setMaxActivity(float pMaxActivity);
    void setGain(float pGain);
    void setDecay(float pDecay);
    void setFireThreshold(float pFireThreshold);
    void setFireDecay(float pFireDecay);
    void setRefractoryPeriod(int pRefractoryPeriod);
    void resetCurrentRefractoryPeriod();

    void update();
    void refresh();

    void updateNew();

    operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const Neuron& pNeuron)
    {
        pOstream << std::string(pNeuron);
        return pOstream;
    };


protected:
    NeuralConnection* inputConnection(Neuron* pNode);
    NeuralConnection* outputConnection(Neuron* pNode);
    void removeInputConnection(NeuralConnection* pConnection);
    void removeOutputConnection(NeuralConnection* pConnection);

    std::vector< NeuralConnection* > mInputConnections;
    std::vector< NeuralConnection* > mOutputConnections;

    static unsigned int sId;
    unsigned int mId;
    std::string mName;

    float mActivity; /**< activity level of neuron */
    float mBackupActivity;
    float mMinActivity;
    float mMaxActivity;
    float mFireThreshold; /**< activity threshold above which it fires */
    float mFireDecay;
    float mGain;
    float mDecay;
    int mRefractoryPeriod;
    int mCurrentRefractoryPeriod;
};

class NeuralConnection
{
public:
    friend class NeuralConnectionSetting;
    friend class SimulationSettingsManager;

    NeuralConnection();
    NeuralConnection(Neuron* pNode1, Neuron* pNode2);
    NeuralConnection(Neuron* pNode1, Neuron* pNode2, float pScale, unsigned int pDelay);
    ~NeuralConnection();

    const std::string& name() const;

    const Neuron* neuron1() const;
    Neuron* neuron1();
    const Neuron* neuron2() const;
    Neuron* neuron2();

    const std::vector< NeuralSignal >& signalQueue() const;

    float scale() const;
    int delay() const;
    void setScale(float pScale);
    void setDelay(int pDelay);

    void clearQueue();

    void update();
    void update(float pSignalValue);
    void update(NeuralSignal& pOutSignal);

    void queue(float pSignalValue);

    operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const NeuralConnection& pConnection)
    {
        pOstream << std::string(pConnection);
        return pOstream;
    };

protected:
    Neuron* mNeuron1;
    Neuron* mNeuron2;
    std::string mName;

    std::vector< NeuralSignal > mSignalQueue;

    float mActivityScale;
    int mDelay;
};

#pragma mark NeuralSimulation Definition

class NeuralSimulation : public Singleton< NeuralSimulation >
{
public:
    friend class Neuron;
    friend class NeuralConnection;
    friend class SerializeTools;

    NeuralSimulation();
    ~NeuralSimulation();

    void update();
    void updateNew();

    Neuron* neuron(unsigned int pIndex);
    Neuron* neuron(const std::string& pName);
    std::vector<Neuron*> neurons(const std::string& pNamePattern);
    const std::vector< Neuron* >& neurons() const;
    NeuralConnection* connection(const std::string& pName);
    NeuralConnection* connection(const std::string& pNeuron1Name, const std::string& pNeuron2Name);
    std::vector<NeuralConnection*> connections(const std::string& pName1Pattern, const std::string& pName2Pattern);
    const std::vector< NeuralConnection* >& connections() const;

    void removeNeurons();
    void removeIsolatedNeurons(); // removes all neurons that are not directly or indirectly associated with motors and sensors

protected:
    void addNeuron(Neuron* pNeuron);
    void removeNeuron(Neuron* pNeuron);
    void addConnection(NeuralConnection* pConnection);
    void removeConnection(NeuralConnection* pConnection);

    std::vector< Neuron* > mNeurons;
    std::map< std::string, Neuron* > mNameNeuronMap;
    std::vector< NeuralConnection* > mConnections;
    std::map< std::string, NeuralConnection* > mNameConnectionMap;
};

};
};
            
#endif
