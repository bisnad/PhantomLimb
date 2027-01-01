/** \file neural_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 5/16/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _neural_simulation_h_
#define _neural_simulation_h_

#include <iso_base/iso_base_includes.h>
#include <iso_data/iso_data_singleton.h>

namespace iso
{
    
    class NeuralConnection;
    
#pragma mark NeuralSignal Definition
    
    class NeuralSignal
    {
    public:
        NeuralSignal();
        NeuralSignal( int pDelay, float pValue );
        NeuralSignal( const NeuralSignal& pSignal );
        ~NeuralSignal();
        
        const NeuralSignal& operator=( const NeuralSignal& pSignal );
        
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
        Neuron( float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod );
        Neuron( const base::String& pName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod );
        Neuron( const Neuron& pNeuron );
        ~Neuron();
        
        int id() const;
        const base::String& name() const;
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
        QVector< NeuralConnection* >& inputConnections();
        QVector< NeuralConnection* >& outputConnections();
        const QVector< NeuralConnection* >& inputConnections() const;
        const QVector< NeuralConnection* >& outputConnections() const;
        
        bool isConnected( Neuron* pNode ) const;
        NeuralConnection* connect( Neuron* pNode );
        NeuralConnection* connect( Neuron* pNode, float pScale, unsigned int pDelay );
        void disconnect( Neuron* pNode );
        
        void setActivity( float pActivity );
        void addActivity( float pActivity );
        void setMinActivity( float pMinActivity );
        void setMaxActivity( float pMaxActivity );
        void setGain( float pGain );
        void setDecay( float pDecay );
        void setFireThreshold( float pFireThreshold );
        void setFireDecay( float pFireDecay );
        void setRefractoryPeriod( int pRefractoryPeriod );
        void resetCurrentRefractoryPeriod();
        
        void update();
        void refresh();
        
        void updateNew();
        
        operator base::String() const;
        
        friend std::ostream& operator << ( std::ostream& pOstream, const Neuron& pNeuron )
        {
            pOstream << base::String( pNeuron ).toStdString();
            return pOstream;
            };
            
            
        protected:
            NeuralConnection* inputConnection( Neuron* pNode );
            NeuralConnection* outputConnection( Neuron* pNode );
            void removeInputConnection( NeuralConnection* pConnection );
            void removeOutputConnection( NeuralConnection* pConnection );
            
            QVector< NeuralConnection* > mInputConnections;
            QVector< NeuralConnection* > mOutputConnections;
            
            static unsigned int sId;
            unsigned int mId;
            base::String mName;
            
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
                NeuralConnection( Neuron* pNode1, Neuron* pNode2 );
                NeuralConnection( Neuron* pNode1, Neuron* pNode2, float pScale, unsigned int pDelay );
                ~NeuralConnection();
                
                const base::String& name() const;
                
                const Neuron* neuron1() const;
                Neuron* neuron1();
                const Neuron* neuron2() const;
                Neuron* neuron2();
                
                const QVector< NeuralSignal >& signalQueue() const;
                
                float scale() const;
                int delay() const;
                void setScale( float pScale );
                void setDelay( int pDelay );
                
                void clearQueue();
                
                void update();
                void update( float pSignalValue );
                void update( NeuralSignal& pOutSignal );
                
                void queue(float pSignalValue );
                
                operator base::String() const;
                
                friend std::ostream& operator << ( std::ostream& pOstream, const NeuralConnection& pConnection)
                {
                    pOstream << base::String( pConnection ).toStdString();
                    return pOstream;
                };
                
            protected:
                Neuron* mNeuron1;
                Neuron* mNeuron2;
                base::String mName;
                
                QVector< NeuralSignal > mSignalQueue;
                
                float mActivityScale;
                int mDelay;
            };
            
#pragma mark NeuralSimulation Definition
            
            class NeuralSimulation : public data::Singleton< NeuralSimulation >
            {
            public:
                friend class Neuron;
                friend class NeuralConnection;
                friend class SerializeTools;
                
                NeuralSimulation();
                ~NeuralSimulation();
                
                void update();
                void updateNew();
                
                Neuron* neuron( unsigned int pIndex );
                Neuron* neuron( const base::String& pName );
                QVector<Neuron*> neurons( const base::String& pNamePattern );
                const QVector< Neuron* >& neurons() const;
                NeuralConnection* connection( const base::String& pName );
                NeuralConnection* connection( const base::String& pNeuron1Name, const base::String& pNeuron2Name );
                QVector<NeuralConnection*> connections( const base::String& pName1Pattern, const base::String& pName2Pattern );
                const QVector< NeuralConnection* >& connections() const;
                
                void removeNeurons();
                void removeIsolatedNeurons(); // removes all neurons that are not directly or indirectly associated with motors and sensors
                
            protected:
                void addNeuron( Neuron* pNeuron );
                void removeNeuron( Neuron* pNeuron );
                void addConnection( NeuralConnection* pConnection );
                void removeConnection( NeuralConnection* pConnection );
                
                QVector< Neuron* > mNeurons;
                QHash< base::String, Neuron* > mNameNeuronMap;
                QVector< NeuralConnection* > mConnections;
                QHash< base::String, NeuralConnection* > mNameConnectionMap;
            };
            
            };
            
#endif
