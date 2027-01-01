/** \file simulation_settings.h
//
//  Plant
//
//  Created by Daniel Bisig on 8/3/14.
//
*/

#ifndef _simulation_settings_h_
#define _simulation_settings_h_

#include <iostream>
#include <iso_base/iso_base_includes.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_array.h>
#include <iso_data/iso_data_singleton.h>
#include "spring_simulation.h"
#include "body_simulation.h"

namespace iso
{
    class Neuron;
    class NeuralConnection;
    class DirMotor;
    class LengthMotor;
    class DirSensor;
    class LengthSensor;
//    class MassPoint<3>;
//    class Spring3D;
    class BodyNode;
    class BodySegment;
    class SerializeData;
    
#pragma mark SimulationData definition
    
    class SimulationData
    {
    public:
        friend class SimulationSettingsManager;
        friend class SimulationSettings;
        
        SimulationData();
        SimulationData( const base::String& pCreatureName );
        SimulationData( const SimulationData& pData );
        ~SimulationData();
        
        const SimulationData& operator=( const SimulationData& pData );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const SimulationData& pSimData)
        {
            pOstream << base::String( pSimData ).toStdString();
            return pOstream;
        }
        
    protected:
        void gatherSimulationData( const BodySegment* pStartSegment );
        void gatherSegments( const BodyNode* pNode );
        void gatherSprings();
        void gatherMotors();
        void gatherSensors();
        void gatherNeurons();
        void gatherNeurons( const Neuron* pNeuron );
        
        base::String mCreatureName;
        QVector<const BodyNode*> mBodyNodes;
        QVector<const BodySegment*> mBodySegments;
        QVector<const DirSpring3D*> mSprings;
        QVector<const MassPoint3D*> mMassPoints;
        QVector<const Neuron*> mNeurons;
        QVector<const NeuralConnection*> mNeuralConnections;
        QVector<const MotorNeuron*> mMotors;
        QVector<const SensorNeuron*> mSensors;
    };

    
#pragma mark NeuronSetting definition
    
    class NeuronSetting
    {
    public:
        NeuronSetting();
        NeuronSetting( const NeuronSetting& pSetting );
        NeuronSetting( const Neuron* pNeuron );
        NeuronSetting( const SerializeData& pData );
        ~NeuronSetting();
        
        const NeuronSetting& operator=( const NeuronSetting& pSetting );
        
        void apply( Neuron* pNeuron );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const NeuronSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }

        base::String mName;
        float mActivity;
        float mMinActivity;
        float mMaxActivity;
        float mFireThreshold;
        float mFireDecay;
        float mGain;
        float mDecay;
        float mRefractoryPeriod;
    };
    
#pragma mark NeuralConnectionSetting definition
    
    class NeuralConnectionSetting
    {
    public:
        NeuralConnectionSetting();
        NeuralConnectionSetting( const NeuralConnectionSetting& pSetting );
        NeuralConnectionSetting( const NeuralConnection* pNeuralConnection );
        NeuralConnectionSetting( const SerializeData& pData );
        ~NeuralConnectionSetting();
        
        const NeuralConnectionSetting& operator=( const NeuralConnectionSetting& pSetting );
        
        void apply( NeuralConnection* pNeuralConnection );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const NeuralConnectionSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        float mActivityScale;
        float mDelay;
        
        base::String mNeuron1;
        base::String mNeuron2;
    };
    
#pragma mark MotorSetting definition
    
    class MotorSetting
    {
    public:
        MotorSetting();
        MotorSetting( const MotorSetting& pSetting );
        MotorSetting( const MotorNeuron* pMotor );
        MotorSetting( const SerializeData& pData );
        virtual ~MotorSetting();
        
        virtual const MotorSetting& operator=( const MotorSetting& pSetting );
      
        virtual void apply( MotorNeuron* pMotor );
        
        virtual operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const MotorSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        base::String mName;
        float mMinNeuralActivity;
        float mMaxNeuralActivity;
        float mEffectScale;
        
        base::String mNeuron;
        base::String mBodySegment;
        int mSpring;
    };
    
#pragma mark DirMotorSetting definition
    
    class DirMotorSetting : public MotorSetting
    {
    public:
        DirMotorSetting();
        DirMotorSetting( const DirMotorSetting& pSetting );
        DirMotorSetting( const DirMotor* pMotor );
        DirMotorSetting( const SerializeData& pData );
        ~DirMotorSetting();
        
        const DirMotorSetting& operator=( const DirMotorSetting& pSetting );
        
        void apply( DirMotor* pMotor );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const DirMotorSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        vis2::Vector3f mMinDir;
        vis2::Vector3f mMaxDir;
    };
    
#pragma mark LengthMotorSetting definition
    
    class LengthMotorSetting : public MotorSetting
    {
    public:
        LengthMotorSetting();
        LengthMotorSetting( const LengthMotorSetting& pSetting );
        LengthMotorSetting( const LengthMotor* pMotor );
        LengthMotorSetting( const SerializeData& pData );
        ~LengthMotorSetting();
        
        const LengthMotorSetting& operator=( const LengthMotorSetting& pSetting );
        
        void apply( LengthMotor* pMotor );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const LengthMotorSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        float mMinLength;
        float mMaxLength;
    };
    
#pragma mark SensorSetting definition
    
    class SensorSetting
    {
    public:
        SensorSetting();
        SensorSetting( const SensorSetting& pSetting );
        SensorSetting( const SensorNeuron* pSensor );
        SensorSetting( const SerializeData& pData );
        ~SensorSetting();
        
        virtual const SensorSetting& operator=( const SensorSetting& pSetting );
        
        void apply( SensorNeuron* pSensor );
        
        virtual operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const SensorSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        base::String mName;
        
        base::String mNeuron;
        base::String mBodySegment;
        int mSpring;
    };
    
#pragma mark DirSensorSetting definition
    
    class DirSensorSetting : public SensorSetting
    {
    public:
        DirSensorSetting();
        DirSensorSetting( const DirSensorSetting& pSetting );
        DirSensorSetting( const DirSensor* pSensor );
        DirSensorSetting( const SerializeData& pData );
        ~DirSensorSetting();
        
        const DirSensorSetting& operator=( const DirSensorSetting& pSetting );
        
        void apply( DirSensor* pSensor );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const DirSensorSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        vis2::Vector3f mMinDir;
        vis2::Vector3f mMaxDir;
    };
    
#pragma mark LengthSensorSetting definition
    
    class LengthSensorSetting : public SensorSetting
    {
    public:
        LengthSensorSetting();
        LengthSensorSetting( const LengthSensorSetting& pSetting );
        LengthSensorSetting( const LengthSensor* pSensor );
        LengthSensorSetting( const SerializeData& pData );
        ~LengthSensorSetting();
        
        const LengthSensorSetting& operator=( const LengthSensorSetting& pSetting );
        
        void apply( LengthSensor* pSensor );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const LengthSensorSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        float mMinLength;
        float mMaxLength;
    };
    
#pragma mark MassPointSetting definition
    
    class MassPointSetting
    {
    public:
        MassPointSetting();
        MassPointSetting( const MassPointSetting& pSetting );
        MassPointSetting( const MassPoint3D* pMassPoint );
        MassPointSetting( const SerializeData& pData );
        ~MassPointSetting();
        
        const MassPointSetting& operator=( const MassPointSetting& pSetting );
        
        void apply( MassPoint3D* pMassPoint );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const MassPointSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
        float mMass;
        vis2::Vector3f mPosition;
        
        //QVector< int > mSprings;
    };
    
#pragma mark SpringSetting definition
    
    class SpringSetting
    {
    public:
        SpringSetting();
        SpringSetting( const SpringSetting& pSetting );
        SpringSetting( const DirSpring3D* pSpring );
        SpringSetting( const SerializeData& pData );
        ~SpringSetting();
        
        const SpringSetting& operator=( const SpringSetting& pSetting );
        
        void apply( DirSpring3D* pSpring );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const SpringSetting& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
                
        float mLength;
        float mRestLength;
        float mStiffness;
        vis2::Vector3d mDirection;
        vis2::Vector3f mRestDir;
        float mDirStiffness;
        float mDamping;
        
        //int mMassPoint1;
        //int mMassPoint2;
    };
    
#pragma mark BodySegmentSetting definition
    
    class BodySegmentSetting
    {
    public:
        friend class SerializeTools;
        
        BodySegmentSetting();
        BodySegmentSetting( BodySegment* pBodySegment );
        BodySegmentSetting( SerializeData& pBodySegment );
        BodySegmentSetting( const BodySegmentSetting& pBodySegmentSetting );
        ~BodySegmentSetting();
        
        const BodySegmentSetting& operator=( const BodySegmentSetting& pBodySegmentSetting );
        
    protected:
        int mId;
        base::String mName;
        
        float mSpringLength;
        float mPointMass;
        float mSpringLengthStiffness;
        float mSpringDirStiffness;
        float mSpringDamping;
        bool mRootFixed;
        bool mTipFixed;
        float mWidth;
        
        vis2::Vector3f mRootPosition;
        QVector<float> mWidthProfile;
        
        QVector< int > mSprings;
        int mBodyNode;
        QVector< base::String > mMotorNeurons;
        QVector< base::String > mSensorNeurons;
    };
    
#pragma mark BodyNodeSetting definition
    
    class BodyNodeSetting
    {
    public:
        friend class SerializeTools;
        
    protected:
        int mIndex;
        int mAttachmentIndex;
        
        int mPreviousNode;
        QVector< int > mNextNodes;
        base::String mBodySegment;
    };
    
#pragma mark CreatureSettings definition
    
    class SimulationSettings
    {
    public:
        friend class SimulationSettingsManager;
        
        SimulationSettings();
        SimulationSettings( const SerializeData& pSerializeData );
        SimulationSettings( const SimulationData& pSimulationData );
        SimulationSettings( const SimulationSettings& pSettings );
        ~SimulationSettings();
        
        const SimulationSettings& operator=( const SimulationSettings& pSettings );
        
        operator base::String() const;
        
        friend std::ostream& operator<< (std::ostream & pOstream, const SimulationSettings& pSetting)
        {
            pOstream << base::String( pSetting ).toStdString();
            return pOstream;
        }
        
    protected:
        void clear();
        
//        QVector<BodyNodeSetting> mBodyNodeSettings;
//        QVector<BodySegmentSetting> mBodySegmentSettings;
        QVector<SpringSetting*> mSpringSettings;
        QVector<MassPointSetting*> mMassPointSettings;
        QVector<NeuronSetting*> mNeuronSettings;
        QVector<NeuralConnectionSetting*> mNeuralConnectionSettings;
        QVector<MotorSetting*> mMotorSettings;
        QVector<SensorSetting*> mSensorSettings;
    };
    
    #pragma mark SimulationSettingsManager definition
    
    class SimulationSettingsManager : public data::Singleton<SimulationSettingsManager>
    {
    public:
        void storeCreatureData( const SimulationData& pSimulationData );
        void storeCreatureSettings( const base::String& pSettingsName, const SimulationData& pSimulationData );
        void storeCreatureSettings( const base::String& pSettingsName, const SerializeData& pSerializeData );
        void applyCreatureSettings( const base::String& pSettingsName, const base::String& pCreatureName );
        void applyCreatureSettings( const base::String& pSettingsName, const base::String& pCreatureName, float pMixValue );
        void applyCreatureSettings( const base::String& pSettings1Name, const base::String& pSettings2Name, const base::String& pCreatureName, float pMixValue );
        
//        void removeSettings();
//        void removeSettings( const base::String& pSettingsName );
//        void removeData( const base::String& pCreatureName );
        
    protected:
        QHash< base::String, SimulationSettings > mSettingsPool;
        QHash< base::String, SimulationData > mDataPool;
        
        SimulationSettings mixSettings(const vis2::Array< base::String >& pSettingNames, const vis2::Array<float>& pSettingScales);
        SimulationSettings mixSettings( const SimulationSettings& pSettings, float pMixValue );
        void mixSettings( SimulationSettings& pMixSettings, const SimulationSettings& pSettings, float pMixValue );
        
        void applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData );
        void applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData, float pScale );
        
    };

};

#endif
