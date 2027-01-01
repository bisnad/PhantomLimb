/** \file simulation_settings.cpp
//  Plant
//
//  Created by Daniel Bisig on 10/26/14.
//
**/

#include "simulation_settings.h"
#include "body_simulation.h"
#include "neural_simulation.h"
#include "serialize_tools.h"

using namespace iso;

#pragma mark SimulationData implementation

SimulationData::SimulationData()
: mCreatureName("")
{}

SimulationData::SimulationData( const base::String& pCreatureName )
: mCreatureName( pCreatureName )
{
    QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(pCreatureName);
    if( bodySegments.size() > 0 ) gatherSimulationData( BodySimulation::get().bodySegment( bodySegments[0]->name() ) );
}

SimulationData::SimulationData( const SimulationData& pData )
: mCreatureName( pData.mCreatureName )
{
    int bodyNodeCount = pData.mBodyNodes.size();
    mBodyNodes.resize(bodyNodeCount);
    for(int i=0; i<bodyNodeCount; ++i) mBodyNodes[i] = pData.mBodyNodes[i];
    
    int bodySegmenCount = pData.mBodySegments.size();
    mBodySegments.resize(bodySegmenCount);
    for(int i=0; i<bodySegmenCount; ++i) mBodySegments[i] = pData.mBodySegments[i];

    int springCount = pData.mSprings.size();
    mSprings.resize(springCount);
    for(int i=0; i<springCount; ++i) mSprings[i] = pData.mSprings[i];
    
    int massPointCount = pData.mMassPoints.size();
    mMassPoints.resize(massPointCount);
    for(int i=0; i<massPointCount; ++i) mMassPoints[i] = pData.mMassPoints[i];

    int neuronCount = pData.mNeurons.size();
    mNeurons.resize(neuronCount);
    for(int i=0; i<neuronCount; ++i) mNeurons[i] = pData.mNeurons[i];
    
    int connectionCount = pData.mNeuralConnections.size();
    mNeuralConnections.resize(connectionCount);
    for(int i=0; i<connectionCount; ++i) mNeuralConnections[i] = pData.mNeuralConnections[i];

    int motorCount = pData.mMotors.size();
    mMotors.resize(motorCount);
    for(int i=0; i<motorCount; ++i) mMotors[i] = pData.mMotors[i];
    
    int sensorCount = pData.mSensors.size();
    mSensors.resize(sensorCount);
    for(int i=0; i<sensorCount; ++i) mSensors[i] = pData.mSensors[i];
}

SimulationData::~SimulationData()
{}

const SimulationData&
SimulationData::operator=( const SimulationData& pData )
{
    mCreatureName = pData.mCreatureName;
    
    int bodyNodeCount = pData.mBodyNodes.size();
    mBodyNodes.resize(bodyNodeCount);
    for(int i=0; i<bodyNodeCount; ++i) mBodyNodes[i] = pData.mBodyNodes[i];
    
    int bodySegmenCount = pData.mBodySegments.size();
    mBodySegments.resize(bodySegmenCount);
    for(int i=0; i<bodySegmenCount; ++i) mBodySegments[i] = pData.mBodySegments[i];
    
    int springCount = pData.mSprings.size();
    mSprings.resize(springCount);
    for(int i=0; i<springCount; ++i) mSprings[i] = pData.mSprings[i];
    
    int massPointCount = pData.mMassPoints.size();
    mMassPoints.resize(massPointCount);
    for(int i=0; i<massPointCount; ++i) mMassPoints[i] = pData.mMassPoints[i];
    
    int neuronCount = pData.mNeurons.size();
    mNeurons.resize(neuronCount);
    for(int i=0; i<neuronCount; ++i) mNeurons[i] = pData.mNeurons[i];
    
    int connectionCount = pData.mNeuralConnections.size();
    mNeuralConnections.resize(connectionCount);
    for(int i=0; i<connectionCount; ++i) mNeuralConnections[i] = pData.mNeuralConnections[i];
    
    int motorCount = pData.mMotors.size();
    mMotors.resize(motorCount);
    for(int i=0; i<motorCount; ++i) mMotors[i] = pData.mMotors[i];
    
    int sensorCount = pData.mSensors.size();
    mSensors.resize(sensorCount);
    for(int i=0; i<sensorCount; ++i) mSensors[i] = pData.mSensors[i];
    
    return *this;
}

void
SimulationData::gatherSimulationData( const BodySegment* pStartSegment )
{
    //std::cout << "SimulationData::gatherSimulationData( const BodySegment* pStartSegment ) begin\n";
    
    if( pStartSegment == NULL ) return;
    
    const BodyNode* startNode = pStartSegment->node();
    while( startNode->previousNode() != NULL ) startNode = startNode->previousNode();
    gatherSegments( startNode );
    gatherSprings();
    gatherMotors();
    gatherSensors();
    gatherNeurons();
    
    //std::cout << "SimulationData::gatherSimulationData( const BodySegment* pStartSegment ) end\n";
    
//    // debug
//    int neuronCount = mNeurons.size();
//    for(int i=0; i<neuronCount; ++i) std::cout << "neuron " << i << " : " << mNeurons[i]->name().toStdString() << "\n";
//    
//    int connectionCount = mNeuralConnections.size();
//    for(int i=0; i<connectionCount; ++i) std::cout << "connection " << i << " : " << mNeuralConnections[i]->name().toStdString() << "\n";
//    
//    int motorCount = mMotors.size();
//    for(int i=0; i<motorCount; ++i)
//    {
//        if( dynamic_cast<const DirMotor*>(mMotors[i]) != NULL ) std::cout << "dirMotor " << i << " : " << mMotors[i]->name().toStdString() << "\n";
//        else if( dynamic_cast<const LengthMotor*>(mMotors[i]) != NULL ) std::cout << "lengthMotor " << i << " : " << mMotors[i]->name().toStdString() << "\n";
//    }
//
//    int sensorCount = mSensors.size();
//    for(int i=0; i<sensorCount; ++i)
//    {
//        if( dynamic_cast<const DirSensor*>(mSensors[i]) != NULL ) std::cout << "dirSensor " << i << " : " << mSensors[i]->name().toStdString() << "\n";
//        else if( dynamic_cast<const LengthSensor*>(mSensors[i]) != NULL ) std::cout << "lengthSensor " << i << " : " << mSensors[i]->name().toStdString() << "\n";
//    }
//    
//    std::cout << "SimulationData::gatherSimulationData( const BodySegment* pStartSegment ) end\n";
}

SimulationData::operator base::String() const
{
    base::String returnString("SimulationData\n");
    
    int neuronCount = mNeurons.size();
    returnString.append(base::String("neurons: %1\n").arg(neuronCount) );
    for(int i=0; i<neuronCount; ++i) returnString.append( base::String("neuron %1 : %2\n" ).arg(i).arg( mNeurons[i]->name() ) );

    int connectionCount = mNeuralConnections.size();
    returnString.append(base::String("connections: %1\n").arg(connectionCount) );
    for(int i=0; i<connectionCount; ++i) returnString.append( base::String("connection %1 : %2\n" ).arg(i).arg( mNeuralConnections[i]->name() ) );
    
    int motorCount = mMotors.size();
    returnString.append(base::String("motors: %1\n").arg(motorCount) );
    for(int i=0; i<motorCount; ++i)
    {
       if( dynamic_cast<const DirMotor*>(mMotors[i]) != NULL ) returnString.append( base::String("dirMotor %1 : %2\n" ).arg(i).arg( mMotors[i]->name() ) );
       else if( dynamic_cast<const LengthMotor*>(mMotors[i]) != NULL ) returnString.append( base::String("lengthMotor %1 : %2\n" ).arg(i).arg( mMotors[i]->name() ) );
    }
    
    int sensorCount = mSensors.size();
    returnString.append(base::String("sensors: %1\n").arg(sensorCount) );
    for(int i=0; i<sensorCount; ++i)
    {
        if( dynamic_cast<const DirSensor*>(mSensors[i]) != NULL ) returnString.append( base::String("dirSensor %1 : %2\n" ).arg(i).arg( mSensors[i]->name() ) );
        else if( dynamic_cast<const LengthSensor*>(mSensors[i]) != NULL ) returnString.append( base::String("lengthSensor %1 : %2\n" ).arg(i).arg( mSensors[i]->name() ) );
    }
    
	return returnString;
}

void
SimulationData::gatherSegments( const BodyNode* pNode )
{
    mBodyNodes.append( pNode );
    mBodySegments.append( pNode->bodySegment() );
    
    const QVector<BodyNode*>& nextNodes = pNode->nextNodes();
    int nextNodeCount = nextNodes.size();
    
    for(int nnI=0; nnI<nextNodeCount; ++nnI) gatherSegments( nextNodes[nnI] );
}

void
SimulationData::gatherSprings()
{
    int bodySegmentCount = mBodySegments.size();
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        const QVector< DirSpring3D* > springs = mBodySegments[bsI]->springs();
        int springCount = springs.size();
        
        for(int sI=0; sI<springCount; ++sI)
        {
            DirSpring3D* spring = springs[sI];
            
            mSprings.append( spring );
            
            const MassPoint3D* mass1 = spring->massPoint1();
            const MassPoint3D* mass2 = spring->massPoint2();
            
            if( mMassPoints.contains( mass1 ) == false ) mMassPoints.append(mass1);
            if( mMassPoints.contains( mass2 ) == false ) mMassPoints.append(mass2);
        }
    }
}

void
SimulationData::gatherMotors()
{
    int bodySegmentCount = mBodySegments.size();
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        const QVector<MotorNeuron*>& motorNeurons = mBodySegments[bsI]->motorNeurons();
        int motorNeuronCount = motorNeurons.size();
        
        for(int mnI=0; mnI<motorNeuronCount; ++mnI)
        {
//            if( dynamic_cast<DirMotor*>( motorNeurons[mnI] ) != NULL ) mDirMotors.append( static_cast<DirMotor*>( motorNeurons[mnI] ) );
//            else if( dynamic_cast<LengthMotor*>( motorNeurons[mnI] ) != NULL ) mLengthMotors.append( static_cast<LengthMotor*>( motorNeurons[mnI] ) );
            
            mMotors.append(motorNeurons[mnI]);
        }
    }
}

void
SimulationData::gatherSensors()
{
    int bodySegmentCount = mBodySegments.size();
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        const QVector<SensorNeuron*>& sensorNeurons = mBodySegments[bsI]->sensorNeurons();
        int sensorNeuronCount = sensorNeurons.size();
        
        for(int snI=0; snI<sensorNeuronCount; ++snI)
        {
//            if( dynamic_cast<DirSensor*>( sensorNeurons[snI] ) != NULL ) mDirSensors.append( static_cast<DirSensor*>( sensorNeurons[snI] ) );
//            else if( dynamic_cast<LengthSensor*>( sensorNeurons[snI] ) != NULL ) mLengthSensors.append( static_cast<LengthSensor*>( sensorNeurons[snI] ) );
            
            mSensors.append(sensorNeurons[snI]);
        }
    }
}

void
SimulationData::gatherNeurons()
{
    //std::cout << "SimulationData::gatherNeurons() begin\n";
    
    QVector<const Neuron*> mainNeurons;
    
    int motorCount = mMotors.size();
    int sensorCount = mSensors.size();
    
    for(int mnI=0; mnI<motorCount; ++mnI) mainNeurons.append( mMotors[mnI]->neuron() );
    for(int snI=0; snI<sensorCount; ++snI) mainNeurons.append( mSensors[snI]->neuron() );
    
    int mainNeuronCount = mainNeurons.size();
    for(int nI=0; nI<mainNeuronCount; ++nI) gatherNeurons( mainNeurons[nI] );
    
    //std::cout << "SimulationData::gatherNeurons() end\n";
}

void
SimulationData::gatherNeurons( const Neuron* pNeuron )
{
    if( mNeurons.contains(pNeuron) == false ) mNeurons.append( pNeuron );
    else return;
    
    //std::cout << "gatherNeurons neuron " << pNeuron->name().toStdString() << " begin\n";
    
    const QVector< NeuralConnection* >& inputConnections = pNeuron->inputConnections();
    const QVector< NeuralConnection* >& outputConnections = pNeuron->outputConnections();
    
    //std::cout << "input connection count " << inputConnections.size() << " output connection count " << outputConnections.size() << "\n";
    
    int inputConnectionCount = inputConnections.size();
    for(int icI=0; icI<inputConnectionCount; ++icI)
    {
        NeuralConnection* inputConnection = inputConnections[icI];
        if( mNeuralConnections.contains( inputConnection ) == false )
        {
            mNeuralConnections.append( inputConnection );
            gatherNeurons( inputConnection->neuron1() );
        }
    }
    
    int outputConnectionCount = outputConnections.size();
    for(int ocI=0; ocI<outputConnectionCount; ++ocI)
    {
        NeuralConnection* outputConnection = outputConnections[ocI];
        if( mNeuralConnections.contains( outputConnection ) == false )
        {
            mNeuralConnections.append( outputConnection );
            gatherNeurons( outputConnection->neuron2() );
        }
    }
}

#pragma mark NeuronSetting implementation

NeuronSetting::NeuronSetting()
: mName("")
, mActivity(0.0)
, mMinActivity(0.0)
, mMaxActivity(0.0)
, mFireThreshold(0.0)
, mFireDecay(0.0)
, mGain(0.0)
, mDecay(0.0)
, mRefractoryPeriod(0.0)
{}

NeuronSetting::NeuronSetting( const NeuronSetting& pSetting )
: mName(pSetting.mName)
, mActivity(pSetting.mActivity)
, mMinActivity(pSetting.mMinActivity)
, mMaxActivity(pSetting.mMaxActivity)
, mFireThreshold(pSetting.mFireThreshold)
, mFireDecay(pSetting.mFireDecay)
, mGain(pSetting.mGain)
, mDecay(pSetting.mDecay)
, mRefractoryPeriod(pSetting.mRefractoryPeriod)
{
//    std::cout << "NeuronSetting::NeuronSetting( const NeuronSetting& pSetting )\n";
//    std::cout << "mName " << mName.toStdString() << "\n";
//    std::cout << "mActivity " << mActivity << "\n";
//    std::cout << "mMinActivity " << mMinActivity << "\n";
//    std::cout << "mMaxActivity " << mMaxActivity << "\n";
//    std::cout << "mFireThreshold " << mFireThreshold << "\n";
//    std::cout << "mFireDecay " << mFireDecay << "\n";
//    std::cout << "mGain " << mGain << "\n";
//    std::cout << "mDecay " << mDecay << "\n";
//    std::cout << "mRefractoryPeriod " << mRefractoryPeriod << "\n";
}

NeuronSetting::NeuronSetting( const Neuron* pNeuron )
: mName(pNeuron->mName)
, mActivity(pNeuron->mActivity)
, mMinActivity(pNeuron->mMinActivity)
, mMaxActivity(pNeuron->mMaxActivity)
, mFireThreshold(pNeuron->mFireThreshold)
, mFireDecay(pNeuron->mFireDecay)
, mGain(pNeuron->mGain)
, mDecay(pNeuron->mDecay)
, mRefractoryPeriod( static_cast<float>( pNeuron->mRefractoryPeriod ) )
{
//    std::cout << "NeuronSetting::NeuronSetting( const Neuron* pNeuron )\n";
//    std::cout << "mName " << mName.toStdString() << "\n";
//    std::cout << "mActivity " << mActivity << "\n";
//    std::cout << "mMinActivity " << mMinActivity << "\n";
//    std::cout << "mMaxActivity " << mMaxActivity << "\n";
//    std::cout << "mFireThreshold " << mFireThreshold << "\n";
//    std::cout << "mFireDecay " << mFireDecay << "\n";
//    std::cout << "mGain " << mGain << "\n";
//    std::cout << "mDecay " << mDecay << "\n";
//    std::cout << "mRefractoryPeriod " << mRefractoryPeriod << "\n";
}

NeuronSetting::NeuronSetting( const SerializeData& pData )
{
    try
    {
        //std::cout << "NeuronSetting::NeuronSetting( const SerializeData& pData )\n";
        base::String name = pData.data("Name");
        mName = name;
        mActivity = pData.data("Activity");
        mMinActivity = pData.data("MinActivity");
        mMaxActivity = pData.data("MaxActivity");
        mGain = pData.data("Gain");
        mDecay = pData.data("Decay");
        mFireThreshold = pData.data("FireThreshold");
        mFireDecay = pData.data("FireDecay");
        int refractoryPeriod = pData.data("RefractoryPeriod");
        mRefractoryPeriod = static_cast<float>(refractoryPeriod);
        
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

NeuronSetting::~NeuronSetting()
{}

const NeuronSetting&
NeuronSetting::operator=( const NeuronSetting& pSetting )
{
    mName = pSetting.mName;
    mActivity = pSetting.mActivity;
    mMinActivity = pSetting.mMinActivity;
    mMaxActivity = pSetting.mMaxActivity;
    mFireThreshold = pSetting.mFireThreshold;
    mFireDecay = pSetting.mFireDecay;
    mGain = pSetting.mGain;
    mDecay = pSetting.mDecay;
    mRefractoryPeriod = pSetting.mRefractoryPeriod;
    
    return *this;
}

NeuronSetting::operator base::String() const
{
    base::String returnString("NeuronSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("activity : %1\n").arg(mActivity) );
    returnString.append( base::String("minActivity : %1\n").arg(mMinActivity) );
    returnString.append( base::String("maxActivity : %1\n").arg(mMaxActivity) );
    returnString.append( base::String("fireThreshold : %1\n").arg(mFireThreshold) );
    returnString.append( base::String("fireDecay : %1\n").arg(mFireDecay) );
    returnString.append( base::String("gain : %1\n").arg(mGain) );
    returnString.append( base::String("decay : %1\n").arg(mDecay) );
    returnString.append( base::String("refractoryPeriod : %1\n").arg(mRefractoryPeriod) );
    
	return returnString;
}

#pragma mark NeuralConnectionSetting implementation

NeuralConnectionSetting::NeuralConnectionSetting()
: mActivityScale(0.0)
, mDelay(0.0)
, mNeuron1("")
, mNeuron2("")
{}

NeuralConnectionSetting::NeuralConnectionSetting( const NeuralConnectionSetting& pSetting )
: mActivityScale(pSetting.mActivityScale)
, mDelay(pSetting.mDelay)
, mNeuron1(pSetting.mNeuron1)
, mNeuron2(pSetting.mNeuron2)
{}

NeuralConnectionSetting::NeuralConnectionSetting( const NeuralConnection* pNeuralConnection )
: mActivityScale(pNeuralConnection->mActivityScale)
, mDelay(static_cast<float>( pNeuralConnection->mDelay) )
, mNeuron1(pNeuralConnection->mNeuron1->name())
, mNeuron2(pNeuralConnection->mNeuron2->name())
{}

NeuralConnectionSetting::NeuralConnectionSetting( const SerializeData& pData )
{
    //std::cout << "NeuralConnectionSetting::NeuralConnectionSetting( const SerializeData& pData )\n";
    
    try
    {
        mNeuron1 = base::String( pData.data("Neuron1") );
        mNeuron2 = base::String( pData.data("Neuron2") );
        mActivityScale = pData.data("Scale");
        mDelay = static_cast<float>( int( pData.data("Delay") ) );
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

NeuralConnectionSetting::~NeuralConnectionSetting()
{}

const NeuralConnectionSetting&
NeuralConnectionSetting::operator=( const NeuralConnectionSetting& pSetting )
{
    mNeuron1 = pSetting.mNeuron1;
    mNeuron2 = pSetting.mNeuron2;
    mActivityScale = pSetting.mActivityScale;
    mDelay = pSetting.mDelay;
    
    return *this;
}

void
NeuralConnectionSetting::apply( NeuralConnection* pNeuralConnection )
{
    pNeuralConnection->mActivityScale = mActivityScale;
    pNeuralConnection->mDelay = static_cast<int>( mDelay );
}

NeuralConnectionSetting::operator base::String() const
{
    base::String returnString("NeuralConnectionSetting\n");
    
    returnString.append( base::String("neuron1 : %1\n").arg(mNeuron1) );
    returnString.append( base::String("neuron2 : %1\n").arg(mNeuron2) );
    returnString.append( base::String("activityScale : %1\n").arg(mActivityScale) );
    returnString.append( base::String("delay : %1\n").arg(mDelay) );
    
	return returnString;
}

#pragma mark MotorSetting implementation

MotorSetting::MotorSetting()
: mName("")
, mMinNeuralActivity(0.0)
, mMaxNeuralActivity(0.0)
, mEffectScale(0.0)
, mNeuron("")
, mBodySegment("")
, mSpring(0)
{}

MotorSetting::MotorSetting( const MotorSetting& pSetting )
: mName(pSetting.mName)
, mMinNeuralActivity(pSetting.mMinNeuralActivity)
, mMaxNeuralActivity(pSetting.mMaxNeuralActivity)
, mEffectScale(pSetting.mEffectScale)
, mNeuron(pSetting.mNeuron)
, mBodySegment(pSetting.mBodySegment)
, mSpring(pSetting.mSpring)
{}

MotorSetting::MotorSetting( const MotorNeuron* pMotor )
: mName(pMotor->mName)
, mMinNeuralActivity(pMotor->mMinNeuralActivity)
, mMaxNeuralActivity(pMotor->mMaxNeuralActivity)
, mEffectScale(pMotor->mEffectScale)
, mNeuron(pMotor->mNeuron->name())
, mBodySegment(pMotor->mBodySegment->name())
{
    mSpring = pMotor->mBodySegment->springIndex( pMotor->mSpring );
}

MotorSetting::MotorSetting( const SerializeData& pData )
{
    try
    {
        mName = base::String( pData.data("Name") );
        mNeuron = base::String( pData.data("Neuron") );
        mBodySegment = base::String( pData.data("BodySegment") );
        mSpring = pData.data("Spring");
        mMinNeuralActivity = pData.data("MinActivity");
        mMaxNeuralActivity = pData.data("MaxActivity");
        // mEffectScale = 1.0; // TODO: store effect scale in serialize information
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

MotorSetting::~MotorSetting()
{}
    
const MotorSetting&
MotorSetting::operator=( const MotorSetting& pSetting )
{
    mName = pSetting.mName;
    mMinNeuralActivity = pSetting.mMinNeuralActivity;
    mMaxNeuralActivity = pSetting.mMaxNeuralActivity;
    mEffectScale = pSetting.mEffectScale;
    mNeuron = pSetting.mNeuron;
    mBodySegment = pSetting.mBodySegment;
    mSpring = pSetting.mSpring;
}
    
void
MotorSetting::apply( MotorNeuron* pMotor )
{
    pMotor->mMinNeuralActivity = mMinNeuralActivity;
    pMotor->mMaxNeuralActivity = mMaxNeuralActivity;
    //pMotor->mEffectScale = mEffectScale;
}

MotorSetting::operator base::String() const
{
    base::String returnString("MotorSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment) );
    returnString.append( base::String("spring : %1\n").arg(mSpring) );
    returnString.append( base::String("minNeuralActivity : %1\n").arg(mMinNeuralActivity) );
    returnString.append( base::String("maxNeuralActivity : %1\n").arg(mMaxNeuralActivity) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark DirMotorSetting implementation

DirMotorSetting::DirMotorSetting()
: MotorSetting()
, mMinDir(0.0, 0.0, 0.0)
, mMaxDir(0.0, 0.0, 0.0)
{}

DirMotorSetting::DirMotorSetting( const DirMotorSetting& pSetting )
: MotorSetting( pSetting )
, mMinDir(pSetting.mMinDir)
, mMaxDir(pSetting.mMaxDir)
{}

DirMotorSetting::DirMotorSetting( const DirMotor* pMotor )
: MotorSetting( pMotor )
, mMinDir( pMotor->mMinDir )
, mMaxDir( pMotor->mMaxDir )
{}

DirMotorSetting::DirMotorSetting( const SerializeData& pData )
: MotorSetting( pData )
{
    try
    {
        base::String type = pData.data("Type");
        
        if( type == base::String("DirMotor") )
        {
            vis2::Array<float> minDir = pData.data("MinDirection");
            vis2::Array<float> maxDir = pData.data("MaxDirection");
            
            mMinDir = vis2::Vector3f(minDir[0], minDir[1], minDir[2]);
            mMaxDir = vis2::Vector3f(maxDir[0], maxDir[1], maxDir[2]);
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
}

DirMotorSetting::~DirMotorSetting()
{}

const DirMotorSetting&
DirMotorSetting::operator=( const DirMotorSetting& pSetting )
{
    MotorSetting::operator=(pSetting);
    
    mMinDir = pSetting.mMinDir;
    mMaxDir = pSetting.mMaxDir;
    
    return *this;
}

void
DirMotorSetting::apply( DirMotor* pMotor )
{
    MotorSetting::apply(pMotor);
    
    pMotor->mMinDir = mMinDir;
    pMotor->mMaxDir = mMaxDir;
}

DirMotorSetting::operator base::String() const
{
    base::String returnString("DirMotorSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment) );
    returnString.append( base::String("spring : %1\n").arg(mSpring) );
    returnString.append( base::String("minNeuralActivity : %1\n").arg(mMinNeuralActivity) );
    returnString.append( base::String("maxNeuralActivity : %1\n").arg(mMaxNeuralActivity) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    returnString.append( base::String("minDir : %1\n").arg(mMinDir) );
    returnString.append( base::String("maxDir : %1\n").arg(mMaxDir) );
    
	return returnString;
}

#pragma mark LengthMotorSetting implementation

LengthMotorSetting::LengthMotorSetting()
: MotorSetting()
, mMinLength(0.0)
, mMaxLength(0.0)
{}

LengthMotorSetting::LengthMotorSetting( const LengthMotorSetting& pSetting )
: MotorSetting( pSetting )
, mMinLength(pSetting.mMinLength)
, mMaxLength(pSetting.mMaxLength)
{}

LengthMotorSetting::LengthMotorSetting( const LengthMotor* pMotor )
: MotorSetting( pMotor )
, mMinLength( pMotor->mMinLength )
, mMaxLength( pMotor->mMaxLength )
{}

LengthMotorSetting::LengthMotorSetting( const SerializeData& pData )
: MotorSetting( pData )
{
    try
    {
        base::String type = pData.data("Type");
        
        if( type == base::String("LengthMotor") )
        {
            mMinLength = pData.data("MinLength");
            mMaxLength = pData.data("MaxLength");
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

LengthMotorSetting::~LengthMotorSetting()
{}

const LengthMotorSetting&
LengthMotorSetting::operator=( const LengthMotorSetting& pSetting )
{
    MotorSetting::operator=(pSetting);
    
    mMinLength = pSetting.mMinLength;
    mMaxLength = pSetting.mMaxLength;
    
    return *this;
}

void
LengthMotorSetting::apply( LengthMotor* pMotor )
{
    MotorSetting::apply(pMotor);
    
    pMotor->mMinLength = mMinLength;
    pMotor->mMaxLength = mMaxLength;
}

LengthMotorSetting::operator base::String() const
{
    base::String returnString("LengthMotorSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment) );
    returnString.append( base::String("spring : %1\n").arg(mSpring) );
    returnString.append( base::String("minNeuralActivity : %1\n").arg(mMinNeuralActivity) );
    returnString.append( base::String("maxNeuralActivity : %1\n").arg(mMaxNeuralActivity) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    returnString.append( base::String("minLength : %1\n").arg(mMinLength) );
    returnString.append( base::String("maxLength : %1\n").arg(mMaxLength) );
    
	return returnString;
}

#pragma mark DirSensorSetting implementation

SensorSetting::SensorSetting()
: mName("")
, mNeuron("")
, mBodySegment("")
, mSpring(0)
{}

SensorSetting::SensorSetting( const SensorSetting& pSetting )
: mName(pSetting.mName)
, mNeuron(pSetting.mNeuron)
, mBodySegment(pSetting.mBodySegment)
, mSpring(pSetting.mSpring)
{}

SensorSetting::SensorSetting( const SensorNeuron* pSensor )
: mName(pSensor->mName)
, mNeuron(pSensor->mNeuron->name())
, mBodySegment(pSensor->mBodySegment->name())
{
    mSpring = pSensor->mBodySegment->springIndex( pSensor->mSpring );
}

SensorSetting::SensorSetting( const SerializeData& pData )
{
    try
    {
        mName = base::String( pData.data("Name") );
        mNeuron = base::String( pData.data("Neuron") );
        mBodySegment = base::String( pData.data("BodySegment") );
        mSpring = pData.data("Spring");
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

SensorSetting::~SensorSetting()
{}

const SensorSetting&
SensorSetting::operator=( const SensorSetting& pSetting )
{
    mName = pSetting.mName;
    mNeuron = pSetting.mNeuron;
    mBodySegment = pSetting.mBodySegment;
    mSpring = pSetting.mSpring;
    
    return *this;
}

void
SensorSetting::apply( SensorNeuron* pSensor )
{}

SensorSetting::operator base::String() const
{
    base::String returnString("SensorSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment) );
    returnString.append( base::String("spring : %1\n").arg(mSpring) );
    
	return returnString;
}

#pragma mark DirSensorSetting implementation

DirSensorSetting::DirSensorSetting()
: SensorSetting()
, mMinDir(0.0, 0.0, 0.0)
, mMaxDir(0.0, 0.0, 0.0)
{}

DirSensorSetting::DirSensorSetting( const DirSensorSetting& pSetting )
: SensorSetting(pSetting)
, mMinDir(pSetting.mMinDir)
, mMaxDir(pSetting.mMaxDir)
{}

DirSensorSetting::DirSensorSetting( const DirSensor* pSensor )
: SensorSetting(pSensor)
, mMinDir(pSensor->mMinDir)
, mMaxDir(pSensor->mMaxDir)
{}

DirSensorSetting::DirSensorSetting( const SerializeData& pData )
: SensorSetting(pData)
{
    try
    {
        base::String type = pData.data("Type");
        
        if( type == base::String("DirSensor") )
        {
            vis2::Array<float> minDir = pData.data("MinDirection");
            vis2::Array<float> maxDir = pData.data("MaxDirection");
            
            mMinDir = vis2::Vector3f(minDir[0], minDir[1], minDir[2]);
            mMaxDir = vis2::Vector3f(maxDir[0], maxDir[1], maxDir[2]);
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
}

DirSensorSetting::~DirSensorSetting()
{}

const DirSensorSetting&
DirSensorSetting::operator=( const DirSensorSetting& pSetting )
{
    SensorSetting::operator=(pSetting);
    
    mMinDir = pSetting.mMinDir;
    mMaxDir = pSetting.mMaxDir;
    
    return *this;
}

void
DirSensorSetting::apply( DirSensor* pSensor )
{
    pSensor->mMinDir = mMinDir;
    pSensor->mMaxDir = mMaxDir;
}

DirSensorSetting::operator base::String() const
{
    base::String returnString("DirSensorSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment) );
    returnString.append( base::String("spring : %1\n").arg(mSpring) );
    returnString.append( base::String("minDir : %1\n").arg(mMinDir) );
    returnString.append( base::String("maxDir : %1\n").arg(mMaxDir) );
    
	return returnString;
}

#pragma mark LengthSensorSetting implementation

LengthSensorSetting::LengthSensorSetting()
: SensorSetting()
, mMinLength(0.0)
, mMaxLength(0.0)
{}

LengthSensorSetting::LengthSensorSetting( const LengthSensorSetting& pSetting )
: SensorSetting(pSetting)
, mMinLength(pSetting.mMinLength)
, mMaxLength(pSetting.mMaxLength)
{}

LengthSensorSetting::LengthSensorSetting( const LengthSensor* pSensor )
: SensorSetting(pSensor)
, mMinLength(pSensor->mMinLength)
, mMaxLength(pSensor->mMaxLength)
{}

LengthSensorSetting::LengthSensorSetting( const SerializeData& pData )
: SensorSetting(pData)
{
    try
    {
        base::String type = pData.data("Type");
        
        if( type == base::String("LengthSensor") )
        {
            mMinLength = pData.data("MinLength");
            mMaxLength = pData.data("MaxLength");
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

LengthSensorSetting::~LengthSensorSetting()
{}

const LengthSensorSetting&
LengthSensorSetting::operator=( const LengthSensorSetting& pSetting )
{
    SensorSetting::operator=(pSetting);
    
    mMinLength = pSetting.mMinLength;
    mMaxLength = pSetting.mMaxLength;
}

void
LengthSensorSetting::apply( LengthSensor* pSensor )
{
    pSensor->mMinLength = mMinLength;
    pSensor->mMaxLength = mMaxLength;
}

LengthSensorSetting::operator base::String() const
{
    base::String returnString("LengthSensorSetting\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment) );
    returnString.append( base::String("spring : %1\n").arg(mSpring) );
    returnString.append( base::String("minLength : %1\n").arg(mMinLength) );
    returnString.append( base::String("maxLength : %1\n").arg(mMaxLength) );
    
	return returnString;
}

#pragma mark MassPointSetting implementation

MassPointSetting::MassPointSetting()
: mMass(1.0)
, mPosition(0.0,0.0,0.0)
{}

MassPointSetting::MassPointSetting( const MassPointSetting& pSetting )
: mMass(pSetting.mMass)
, mPosition(pSetting.mPosition)
{}

MassPointSetting::MassPointSetting( const MassPoint3D* pMassPoint )
: mMass( pMassPoint->mass() )
, mPosition( pMassPoint->position() )
{}

MassPointSetting::MassPointSetting( const SerializeData& pData )
{
    try
    {
        mMass = pData.data("Mass");
        vis2::Array<float> position = pData.data("Position");
        mPosition = vis2::Vector3f( position[0], position[1], position[1] );
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
}

MassPointSetting::~MassPointSetting()
{}

const MassPointSetting&
MassPointSetting::operator=( const MassPointSetting& pSetting )
{
    mMass = pSetting.mMass;
    mPosition = pSetting.mPosition;
    
    return *this;
}

void
MassPointSetting::apply( MassPoint3D* pMassPoint )
{
    pMassPoint->setMass( mMass );
    //pMassPoint->setPosition( mPosition );
}

MassPointSetting::operator base::String() const
{
    base::String returnString("MassPointSetting\n");
    
    returnString.append( base::String("mass : %1\n").arg(mMass) );
    returnString.append( base::String("position : %1\n").arg(mPosition) );
    
	return returnString;
}

#pragma mark SpringSetting implementation

SpringSetting::SpringSetting()
: mLength(0.1)
, mRestLength(0.1)
, mStiffness(0.1)
, mDirection(1.0, 0.0, 0.0)
, mRestDir(1.0, 0.0, 0.0)
, mDirStiffness(0.1)
, mDamping(0.1)
{}

SpringSetting::SpringSetting( const SpringSetting& pSetting )
: mLength(pSetting.mLength)
, mRestLength(pSetting.mRestLength)
, mStiffness(pSetting.mStiffness)
, mDirection(pSetting.mDirection)
, mRestDir(pSetting.mRestDir)
, mDirStiffness(pSetting.mDirStiffness)
, mDamping(pSetting.mDamping)
{}

SpringSetting::SpringSetting( const DirSpring3D* pSpring )
: mLength( pSpring->length() )
, mRestLength( pSpring->restLength() )
, mStiffness( pSpring->stiffness() )
, mDirection( pSpring->direction() )
, mRestDir( pSpring->restDir() )
, mDirStiffness( pSpring->dirStiffness() )
, mDamping( pSpring->damping() )
{}

SpringSetting::SpringSetting( const SerializeData& pData )
{
    try
    {
        mRestLength = pData.data("RestLength");
        mStiffness = pData.data("Stiffness");
        vis2::Array<float> restDir = pData.data("RestDirection");
        mRestDir = vis2::Vector3f( restDir[0], restDir[1], restDir[2] );
        mDirStiffness = pData.data("DirStiffness");
        mDamping= pData.data("Damping");
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
}

SpringSetting::~SpringSetting()
{}

const SpringSetting&
SpringSetting::operator=( const SpringSetting& pSetting )
{
    mLength = pSetting.mLength;
    mRestLength = pSetting.mRestLength;
    mStiffness = pSetting.mStiffness;
    mDirection = pSetting.mDirection;
    mRestDir = pSetting.mRestDir;
    mDirStiffness = pSetting.mDirStiffness;
    mDamping = pSetting.mDamping;
    
    return *this;
}

void
SpringSetting::apply( DirSpring3D* pSpring )
{
    pSpring->setRestLength(mRestLength);
    pSpring->setRestDir(mRestDir);
    pSpring->setStiffness(mStiffness);
    pSpring->setDirStiffness(mDirStiffness);
    pSpring->setDamping(mDamping);
}

SpringSetting::operator base::String() const
{
    base::String returnString("SpringSetting\n");
    
    returnString.append( base::String("length : %1\n").arg(mLength) );
    returnString.append( base::String("restLength : %1\n").arg(mRestLength) );
    returnString.append( base::String("direction : %1\n").arg(mDirection) );
    returnString.append( base::String("restDirection : %1\n").arg(mRestDir) );
    returnString.append( base::String("stiffness : %1\n").arg(mStiffness) );
    returnString.append( base::String("dirStiffness : %1\n").arg(mDirStiffness) );
    returnString.append( base::String("damping : %1\n").arg(mDamping) );
    
	return returnString;
}


#pragma mark BodySegmentSetting implementation

BodySegmentSetting::BodySegmentSetting()
{}

BodySegmentSetting::BodySegmentSetting( BodySegment* pBodySegment )
{}

BodySegmentSetting::BodySegmentSetting( SerializeData& pBodySegment )
{}

BodySegmentSetting::BodySegmentSetting( const BodySegmentSetting& pBodySegmentSetting )
{}

BodySegmentSetting::~BodySegmentSetting()
{}

const BodySegmentSetting&
BodySegmentSetting::operator=( const BodySegmentSetting& pBodySegmentSetting )
{}

#pragma mark BodyNodeSetting implementation



#pragma mark SimulationSettings implementation

SimulationSettings::SimulationSettings()
{}

SimulationSettings::SimulationSettings( const SerializeData& pSerializeData )
{
    //std::cout << "SimulationSettings::SimulationSettings( const SerializeData& pSerializeData ) begin\n";
    
    try
    {
        
        ////////////////////
        // Neural Network //
        ////////////////////
        
        SerializeData neuralNetworkData = pSerializeData.data("NeuralNetwork");
        
        // neurons
        vis2::Array<SerializeData> neuronsData = neuralNetworkData.data("Neurons");
        int neuronCount = neuronsData.size();
        NeuronSetting* neuronSetting;
        
        for(int nI=0; nI<neuronCount; ++nI)
        {
            SerializeData neuronSerializeData = neuronsData[nI].data("Neuron");
            neuronSetting = new NeuronSetting(neuronSerializeData);
            mNeuronSettings.append( neuronSetting );
            
            //std::cout << "neuron " << nI << " " << neuronSetting << " : " << neuronSetting->mName.toStdString() << "\n";
        }
        
        // neural connections
        vis2::Array<SerializeData> connectionsData = neuralNetworkData.data("Connections");
        int connectionCount = connectionsData.size();
        
        //std::cout << "connectionCount " << connectionCount << "\n";
        
        NeuralConnectionSetting* connectionSetting;
        
        for(int cI=0; cI<connectionCount; ++cI)
        {
            //std::cout << "cI " << cI << "\n";
            
            SerializeData connectionSerializeData = connectionsData[cI].data("Connection");
            connectionSetting = new NeuralConnectionSetting(connectionSerializeData);
            mNeuralConnectionSettings.append( connectionSetting );
            
            //std::cout << "connection " << cI << " " << connectionSetting << " : " << connectionSetting->mNeuron1.toStdString() << "_" << connectionSetting->mNeuron2.toStdString() << "\n";
        }
        
        ////////////
        // Motors //
        ////////////
        
        vis2::Array<SerializeData> motorsSerializeData = pSerializeData.data("MotorNeurons");
        int motorCount = motorsSerializeData.size();
        MotorSetting* motorSetting;
        
        for(int mI=0; mI<motorCount; ++mI)
        {
            SerializeData motorSerializeData = motorsSerializeData[mI].data("MotorNeuron");
            base::String type = motorSerializeData.data("Type");
            
            if( type == base::String("DirMotor") )
            {
                motorSetting = new DirMotorSetting(motorSerializeData);
                mMotorSettings.append( motorSetting );
                
                //std::cout << "dirMotor " << mI << " " << motorSetting << " : " << motorSetting->mName.toStdString() << "\n";
            }
            else if( type == base::String("LengthMotor") )
            {
                motorSetting = new LengthMotorSetting(motorSerializeData);
                mMotorSettings.append( motorSetting );
                
                //std::cout << "lengthMotor " << mI << " " << motorSetting << " : " << motorSetting->mName.toStdString() << "\n";
            }
        }

        /////////////
        // Sensors //
        /////////////
        
        vis2::Array<SerializeData> sensorsSerializeData = pSerializeData.data("SensorNeurons");
        int sensorCount = sensorsSerializeData.size();
        SensorSetting* sensorSetting;
        
        for(int sI=0; sI<sensorCount; ++sI)
        {
            SerializeData sensorSerializeData = sensorsSerializeData[sI].data("SensorNeuron");
            base::String type = sensorSerializeData.data("Type");
            
            if( type == base::String("DirSensor") )
            {
                sensorSetting = new DirSensorSetting(sensorSerializeData);
                mSensorSettings.append( sensorSetting );
                
                //std::cout << "dirSensor " << sI << " " << sensorSetting << " : " << sensorSetting->mName.toStdString() << "\n";
            }
            else if( type == base::String("LengthSensor") )
            {
                sensorSetting = new LengthSensorSetting(sensorSerializeData);
                mSensorSettings.append( sensorSetting );
                
                //std::cout << "lengthSensor " << sI << " " << sensorSetting << " : " << sensorSetting->mName.toStdString() << "\n";
            }
        }
        
        /////////////////
        // Mass Points //
        /////////////////
        
        SerializeData springSystemData = pSerializeData.data("SpringSystem");
        
        vis2::Array<SerializeData> massPointsData = springSystemData.data("MassPoints");
        int massPointCount = massPointsData.size();
        vis2::Array< MassPoint3D* > massPointsArray( massPointCount );
        
        MassPointSetting* massPointSetting;
        
        for(int mpI=0; mpI<massPointCount; ++mpI)
        {
            SerializeData massPointData = massPointsData[mpI].data("MassPoint");
            
            massPointSetting = new MassPointSetting( massPointData );
            mMassPointSettings.append( massPointSetting );
        }
        
        /////////////
        // Springs //
        /////////////
        
        vis2::Array<SerializeData> springsData = springSystemData.data("Springs");
        int springCount = springsData.size();
        vis2::Array< DirSpring3D* > springsArray( springCount );
        
        SpringSetting* springSetting;
        
        for(int spI=0; spI<springCount; ++spI)
        {
            SerializeData springData = springsData[spI].data("Spring");
            
            springSetting = new SpringSetting(springData);
            mSpringSettings.append(springSetting);
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "SimulationSettings::SimulationSettings( const SerializeData& pSerializeData ) end\n";
}

SimulationSettings::SimulationSettings( const SimulationData& pSimulationData )
{
    //std::cout << "SimulationSettings::SimulationSettings( const SimulationData& pSimulationData ) begin\n";
    
    ////////////////////
    // Neural Network //
    ////////////////////
    
    // neurons
    
    const QVector<const Neuron*>& neuronsData = pSimulationData.mNeurons;
    int neuronCount = neuronsData.size();
    const Neuron* neuron;
    NeuronSetting* neuronSetting;
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        neuron = neuronsData[nI];
        neuronSetting = new NeuronSetting(neuron);
        
        if( neuronSetting->mName.startsWith("creature") ) neuronSetting->mName.remove(0, neuronSetting->mName.indexOf('_') + 1 );
        
        //std::cout << "nI " << nI << " neuron " << neuron->name().toStdString() << "\n";
        
        mNeuronSettings.append( neuronSetting );
        
        //std::cout << "neuron " << nI << " " << neuronSetting << " : " << neuronSetting->mName.toStdString() << "\n";
    }
    
    // neural connections

    const QVector<const NeuralConnection*>& neuralConnectionsData = pSimulationData.mNeuralConnections;
    int neuralConnectionCount = neuralConnectionsData.size();
    const NeuralConnection* neuralConnection;
    NeuralConnectionSetting* neuralConnectionSetting;
    
    for(int cI=0; cI<neuralConnectionCount; ++cI)
    {
        neuralConnection = neuralConnectionsData[cI];
        neuralConnectionSetting = new NeuralConnectionSetting(neuralConnection);
        
        //std::cout << "cI " << cI << " neural connection " << neuralConnection->name().toStdString() << "\n";
        
        if( neuralConnectionSetting->mNeuron1.startsWith("creature") ) neuralConnectionSetting->mNeuron1.remove(0, neuralConnectionSetting->mNeuron1.indexOf('_') + 1 );
        if( neuralConnectionSetting->mNeuron2.startsWith("creature") ) neuralConnectionSetting->mNeuron2.remove(0, neuralConnectionSetting->mNeuron2.indexOf('_') + 1 );
        
        //std::cout << "cI " << cI << " neural connection " << neuralConnection->name().toStdString() << "\n";
        
        mNeuralConnectionSettings.append( neuralConnectionSetting );
        
        //std::cout << "connection " << cI << " " << neuralConnectionSetting << " : " << neuralConnectionSetting->mNeuron1.toStdString() << "_" << neuralConnectionSetting->mNeuron2.toStdString() << "\n";
    }
    
    ////////////
    // Motors //
    ////////////
    
    const QVector<const MotorNeuron*>& motorsData = pSimulationData.mMotors;
    int motorsCount = motorsData.size();
    const MotorNeuron* motor;
    MotorSetting* motorSetting;
    
    for(int mI=0; mI<motorsCount; ++mI)
    {
        motor = motorsData[mI];
        
        if( dynamic_cast<const DirMotor*>(motor) != NULL )
        {
            motorSetting = new DirMotorSetting( static_cast<const DirMotor*>( motor ) );
            mMotorSettings.append(motorSetting);
            
            //std::cout << "dirMotor " << mI << " " << motorSetting << " : " << motorSetting->mName.toStdString() << "\n";
        }
        else if( dynamic_cast<const LengthMotor*>(motor) != NULL )
        {
            motorSetting = new LengthMotorSetting( static_cast<const LengthMotor*>( motor ) );
            mMotorSettings.append(motorSetting);
            
            //std::cout << "lengthMotor " << mI << " " << motorSetting << " : " << motorSetting->mName.toStdString() << "\n";
        }
        else continue;
        
        if( motorSetting->mName.startsWith("creature") ) motorSetting->mName.remove(0, motorSetting->mName.indexOf('_') + 1 );
        if( motorSetting->mNeuron.startsWith("creature") ) motorSetting->mNeuron.remove(0, motorSetting->mNeuron.indexOf('_') + 1 );
        if( motorSetting->mBodySegment.startsWith("creature") ) motorSetting->mBodySegment.remove(0, motorSetting->mBodySegment.indexOf('_') + 1 );
    }
    
    /////////////
    // Sensors //
    /////////////
    
    const QVector<const SensorNeuron*>& sensorsData = pSimulationData.mSensors;
    int sensorsCount = sensorsData.size();
    const SensorNeuron* sensor;
    SensorSetting* sensorSetting;
    
    for(int sI=0; sI<sensorsCount; ++sI)
    {
        sensor = sensorsData[sI];
        
        if( dynamic_cast<const DirSensor*>(sensor) != NULL )
        {
            sensorSetting = new DirSensorSetting( static_cast<const DirSensor*>( sensor ) );
            mSensorSettings.append(sensorSetting);
            
            //std::cout << "dirSensor " << sI << " " << sensorSetting << " : " << sensorSetting->mName.toStdString() << "\n";
        }
        else if( dynamic_cast<const LengthSensor*>(sensor) != NULL )
        {
            sensorSetting = new LengthSensorSetting( static_cast<const LengthSensor*>( sensor ) );
            mSensorSettings.append(sensorSetting);
            
            //std::cout << "lengthSensor " << sI << " " << sensorSetting << " : " << sensorSetting->mName.toStdString() << "\n";
        }
        else continue;
        
        if( sensorSetting->mName.startsWith("creature") ) sensorSetting->mName.remove(0, sensorSetting->mName.indexOf('_') + 1 );
        if( sensorSetting->mNeuron.startsWith("creature") ) sensorSetting->mNeuron.remove(0, sensorSetting->mNeuron.indexOf('_') + 1 );
        if( sensorSetting->mBodySegment.startsWith("creature") ) sensorSetting->mBodySegment.remove(0, sensorSetting->mBodySegment.indexOf('_') + 1 );
    }
    
    /////////////////
    // Mass Points //
    /////////////////
    
    const QVector<const MassPoint3D*> massPointsData = pSimulationData.mMassPoints;
    int massPointCount = massPointsData.size();
    const MassPoint3D* massPoint;
    MassPointSetting* massPointSetting;
    
    for(int pI=0; pI<massPointCount; ++pI)
    {
        massPoint = massPointsData[pI];
        massPointSetting = new MassPointSetting(massPoint);
        
        mMassPointSettings.append( massPointSetting );
    }
    
    /////////////
    // Springs //
    /////////////
    
    const QVector<const DirSpring3D*> springsData = pSimulationData.mSprings;
    int springCount = springsData.size();
    const DirSpring3D* spring;
    SpringSetting* springSetting;
    
    for(int sI=0; sI<springCount; ++sI)
    {
        spring = springsData[sI];
        springSetting = new SpringSetting(spring);
        
        mSpringSettings.append( springSetting );
    }
    
    //std::cout << "SimulationSettings::SimulationSettings( const SimulationData& pSimulationData ) end\n";
}

SimulationSettings::SimulationSettings( const SimulationSettings& pSettings )
{
    //std::cout << "SimulationSettings::SimulationSettings( const SimulationSettings& pSettings ) begin\n";
    
    // neurons
    int neuronCount = pSettings.mNeuronSettings.size();
    mNeuronSettings.resize(neuronCount);
    for(int i=0; i<neuronCount; ++i)
    {
        mNeuronSettings[i] = new NeuronSetting( *( pSettings.mNeuronSettings[i] ) );
        
        //std::cout << "neuron " << i << " : " << mNeuronSettings[i]->mName.toStdString() << "\n";
    }
    
    // neural connections
    int neuralConnectionCount = pSettings.mNeuralConnectionSettings.size();
    mNeuralConnectionSettings.resize(neuralConnectionCount);
    for(int i=0; i<neuralConnectionCount; ++i)
    {
        mNeuralConnectionSettings[i] = new NeuralConnectionSetting( *( pSettings.mNeuralConnectionSettings[i] ) );
        
        //std::cout << "connection " << i << " : " << mNeuralConnectionSettings[i]->mNeuron1.toStdString() << "_" << mNeuralConnectionSettings[i]->mNeuron2.toStdString() << "\n";
    }
    
    // motors
    int motorCount = pSettings.mMotorSettings.size();
    mMotorSettings.resize(motorCount);
    for(int i=0; i<motorCount; ++i)
    {
        if( dynamic_cast<DirMotorSetting*>(pSettings.mMotorSettings[i]) != NULL )
        {
            mMotorSettings[i] = new DirMotorSetting( *(static_cast<DirMotorSetting*>( pSettings.mMotorSettings[i]) ) );
            
            //std::cout << "dirMotor " << i << " : " << mMotorSettings[i]->mName.toStdString() << "\n";
        }
        else if( dynamic_cast<LengthMotorSetting*>(pSettings.mMotorSettings[i]) != NULL )
        {
            mMotorSettings[i] = new LengthMotorSetting( *(static_cast<LengthMotorSetting*>( pSettings.mMotorSettings[i]) ) );
            
            //std::cout << "lengthMotor " << i << " : " << mMotorSettings[i]->mName.toStdString() << "\n";
        }
    }
    
    // sensors
    int sensorCount = pSettings.mSensorSettings.size();
    mSensorSettings.resize(sensorCount);
    for(int i=0; i<sensorCount; ++i)
    {
        if( dynamic_cast<DirSensorSetting*>(pSettings.mSensorSettings[i]) != NULL )
        {
            mSensorSettings[i] = new DirSensorSetting( *(static_cast<DirSensorSetting*>( pSettings.mSensorSettings[i]) ) );
            
            //std::cout << "dirSensor " << i << " : " << mSensorSettings[i]->mName.toStdString() << "\n";
        }
        else if( dynamic_cast<LengthSensorSetting*>(pSettings.mSensorSettings[i]) != NULL )
        {
            mSensorSettings[i] = new LengthSensorSetting( *(static_cast<LengthSensorSetting*>( pSettings.mSensorSettings[i]) ) );
            
            //std::cout << "lengthSensor " << i << " : " << mSensorSettings[i]->mName.toStdString() << "\n";
        }
    }
    
    // mass points
    int massPointCount = pSettings.mMassPointSettings.size();
    mMassPointSettings.resize(massPointCount);
    for(int i=0; i<massPointCount; ++i)
    {
        mMassPointSettings[i] = new MassPointSetting( *( pSettings.mMassPointSettings[i] ) );
    }
    
    // springs
    int springCount = pSettings.mSpringSettings.size();
    mSpringSettings.resize(springCount);
    for(int i=0; i<springCount; ++i)
    {
        mSpringSettings[i] = new SpringSetting( *( pSettings.mSpringSettings[i] ) );
    }
    
    //std::cout << "SimulationSettings::SimulationSettings( const SimulationSettings& pSettings ) end\n";
}

SimulationSettings::~SimulationSettings()
{
    clear();
}

void
SimulationSettings::clear()
{
    int neuronSettingCount = mNeuronSettings.size();
    for(int sI=0; sI<neuronSettingCount; ++sI) delete mNeuronSettings[sI];
    mNeuronSettings.clear();
    
    int connectionSettingCount = mNeuralConnectionSettings.size();
    for(int sI=0; sI<connectionSettingCount; ++sI) delete mNeuralConnectionSettings[sI];
    mNeuralConnectionSettings.clear();
    
    int motorSettingCount = mMotorSettings.size();
    for(int sI=0; sI<motorSettingCount; ++sI) delete mMotorSettings[sI];
    mMotorSettings.clear();
    
    int sensorSettingCount = mSensorSettings.size();
    for(int sI=0; sI<sensorSettingCount; ++sI) delete mSensorSettings[sI];
    mSensorSettings.clear();
    
    int massPointSettingCount = mMassPointSettings.size();
    for(int sI=0; sI<massPointSettingCount; ++sI) delete mMassPointSettings[sI];
    mMassPointSettings.clear();
    
    int springSettingCount = mSpringSettings.size();
    for(int sI=0; sI<springSettingCount; ++sI) delete mSpringSettings[sI];
    mSpringSettings.clear();
}

const SimulationSettings&
SimulationSettings::operator=( const SimulationSettings& pSettings )
{
    clear();
    
    // neurons
    int neuronCount = pSettings.mNeuronSettings.size();
    mNeuronSettings.resize(neuronCount);
    for(int i=0; i<neuronCount; ++i) mNeuronSettings[i] = new NeuronSetting( *( pSettings.mNeuronSettings[i] ) );
    
    // neural connections
    int neuralConnectionCount = pSettings.mNeuralConnectionSettings.size();
    mNeuralConnectionSettings.resize(neuralConnectionCount);
    for(int i=0; i<neuralConnectionCount; ++i) mNeuralConnectionSettings[i] = new NeuralConnectionSetting( *( pSettings.mNeuralConnectionSettings[i] ) );
    
    // motors
    int motorCount = pSettings.mMotorSettings.size();
    mMotorSettings.resize(motorCount);
    for(int i=0; i<motorCount; ++i)
    {
        if( dynamic_cast<DirMotorSetting*>(pSettings.mMotorSettings[i]) != NULL ) mMotorSettings[i] = new DirMotorSetting( *(static_cast<DirMotorSetting*>( pSettings.mMotorSettings[i]) ) );
        else if( dynamic_cast<LengthMotorSetting*>(pSettings.mMotorSettings[i]) != NULL ) mMotorSettings[i] = new LengthMotorSetting( *(static_cast<LengthMotorSetting*>( pSettings.mMotorSettings[i]) ) );
    }
    
    // sensors
    int sensorCount = pSettings.mSensorSettings.size();
    mSensorSettings.resize(sensorCount);
    for(int i=0; i<sensorCount; ++i)
    {
        if( dynamic_cast<DirSensorSetting*>(pSettings.mSensorSettings[i]) != NULL ) mSensorSettings[i] = new DirSensorSetting( *(static_cast<DirSensorSetting*>( pSettings.mSensorSettings[i]) ) );
        else if( dynamic_cast<LengthSensorSetting*>(pSettings.mSensorSettings[i]) != NULL ) mSensorSettings[i] = new LengthSensorSetting( *(static_cast<LengthSensorSetting*>( pSettings.mSensorSettings[i]) ) );
    }
    
    // mass points
    int massPointCount = pSettings.mMassPointSettings.size();
    mMassPointSettings.resize(massPointCount);
    for(int i=0; i<massPointCount; ++i) mMassPointSettings[i] = new MassPointSetting( *( pSettings.mMassPointSettings[i] ) );
    
    // springs
    int springCount = pSettings.mSpringSettings.size();
    mSpringSettings.resize(springCount);
    for(int i=0; i<springCount; ++i) mSpringSettings[i] = new SpringSetting( *( pSettings.mSpringSettings[i] ) );

    return *this;
}

SimulationSettings::operator base::String() const
{
    base::String returnString("SimulationSettings\n");
    
    int neuronCount = mNeuronSettings.size();
    returnString.append( base::String("neurons : %1\n").arg(neuronCount) );
    for(int i=0; i<neuronCount; ++i) returnString.append( base::String("neuron %1 : %2\n").arg(i).arg( *(mNeuronSettings[i] ) ) );
    
    int connectionCount = mNeuralConnectionSettings.size();
    returnString.append( base::String("connections : %1\n").arg(connectionCount) );
    for(int i=0; i<connectionCount; ++i) returnString.append( base::String("connection %1 : %2\n").arg(i).arg( *(mNeuralConnectionSettings[i] ) ) );
 
    int motorCount = mMotorSettings.size();
    returnString.append( base::String("motors : %1\n").arg(motorCount) );
    for(int i=0; i<motorCount; ++i) returnString.append( base::String("motor %1 : %2\n").arg(i).arg( *(mMotorSettings[i]) ) );

    int sensorCount = mSensorSettings.size();
    returnString.append( base::String("sensors : %1\n").arg(sensorCount) );
    for(int i=0; i<sensorCount; ++i) returnString.append( base::String("sensor %1 : %2\n").arg(i).arg( *(mSensorSettings[i]) ) );
    
    // mass points
    int massPointCount = mMassPointSettings.size();
    returnString.append( base::String("mass points : %1\n").arg(massPointCount) );
    for(int i=0; i<massPointCount; ++i) returnString.append( base::String("massPoint %1 : %2\n").arg(i).arg( *(mMassPointSettings[i]) ) );
    
    // springs
    int springCount = mSpringSettings.size();
    returnString.append( base::String("springs : %1\n").arg(springCount) );
    for(int i=0; i<springCount; ++i) returnString.append( base::String("spring %1 : %2\n").arg(i).arg( *(mSpringSettings[i]) ) );

    
	return returnString;
}

#pragma mark SimulationSettingsManager implementation

void
SimulationSettingsManager::storeCreatureData( const SimulationData& pSimulationData )
{
    mDataPool[pSimulationData.mCreatureName] = pSimulationData;
}

void
SimulationSettingsManager::storeCreatureSettings( const base::String& pSettingsName, const SimulationData& pSimulationData )
{
    std::cout << "storeCreatureSettings settings " << pSettingsName.toStdString() << " pSimulationData\n";
    
    mSettingsPool[pSettingsName] = SimulationSettings( pSimulationData );
}

void
SimulationSettingsManager::storeCreatureSettings( const base::String& pSettingsName, const SerializeData& pSerializeData )
{
    std::cout << "storeCreatureSettings settings " << pSettingsName.toStdString() << " pSerializeData\n";
    
    mSettingsPool[pSettingsName] = SimulationSettings( pSerializeData );
}

void
SimulationSettingsManager::applyCreatureSettings( const base::String& pSettingsName, const base::String& pCreatureName )
{
    //std::cout << "SimulationSettingsManager::applySettings( const base::String& pSettingsName, SimulationData& pSimulationData )\n";
    
    std::cout << "applyCreatureSettings settings " << pSettingsName.toStdString() << " creature " << pCreatureName.toStdString() << "\n";
    
    if(mSettingsPool.contains(pSettingsName) == false) return;
    if(mDataPool.contains(pCreatureName) == false) return;
    
    const SimulationSettings& settings = mSettingsPool[pSettingsName];
    SimulationData& data = mDataPool[pCreatureName];
    
    //std::cout << "pSettingsName " << pSettingsName.toStdString() << " pCreatureName " << pCreatureName.toStdString() << "\n";
    
    //    std::cout << "settings\n" << settings << "\n";
    //    std::cout << "data\n" << data << "\n";
    
    //std::cout << "data " << data.mCreatureName.toStdString() << "\n";
    
    applySettings(settings, data);
    
    //    std::cout << "settings:\n" << settings << "\n";
    //    std::cout << "simulation:\n" << pSimulationData << "\n";
}

void
SimulationSettingsManager::applyCreatureSettings( const base::String& pSettingsName, const base::String& pCreatureName, float pMixValue )
{
    //std::cout << "SimulationSettingsManager::applySettings( const base::String& pSettingsName, const base::String& pCreatureName, float pMixValue )\n";
    
    if(mSettingsPool.contains(pSettingsName) == false) return;
    if(mDataPool.contains(pCreatureName) == false) return;
    
    const SimulationSettings& settings = mSettingsPool[pSettingsName];
    SimulationData& data = mDataPool[pCreatureName];
    
    applySettings( settings, data, pMixValue );
}

void
SimulationSettingsManager::applyCreatureSettings( const base::String& pSettings1Name, const base::String& pSettings2Name, const base::String& pCreatureName, float pMixValue )
{
    if(mSettingsPool.contains(pSettings1Name) == false) return;
    if(mSettingsPool.contains(pSettings2Name) == false) return;
    if(mDataPool.contains(pCreatureName) == false) return;
    
    const SimulationSettings& settings1 = mSettingsPool[pSettings1Name];
    const SimulationSettings& settings2 = mSettingsPool[pSettings2Name];
    SimulationData& data = mDataPool[pCreatureName];
    
    //std::cout << "SimulationSettingsManager::applySettings settings1 " << pSettings1Name.toStdString() << " masspoints " << settings1.mMassPointSettings.size() << " settings2 " << pSettings2Name.toStdString() << " masspoints " << settings2.mMassPointSettings.size() << " data masspoints " << data.mMassPoints.size() << "\n";
    
    SimulationSettings mixedSettings = mixSettings( settings1, 1.0 - pMixValue );
    mixSettings( mixedSettings, settings2, pMixValue );
    
    //std::cout << "mixedSetting\n" << mixedSettings << "\n";
    
    applySettings(mixedSettings, data);
}

void
SimulationSettingsManager::applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData )
{
    std::cout << "SimulationSettingsManager::applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData ) begin\n";
    
    const base::String& creatureName = pSimulationData.mCreatureName;
    
    std::cout << "creatureName " << creatureName.toStdString() << "\n";
    
    // apply neuron settings
    int neuronCount = min( pSettings.mNeuronSettings.size(), pSimulationData.mNeurons.size() );
    for(int nI=0; nI<neuronCount; ++nI)
    {
        const NeuronSetting* neuronSetting = pSettings.mNeuronSettings[nI];
        Neuron* neuron = const_cast<Neuron*>( pSimulationData.mNeurons[nI] );
        
        base::String fullSettingName;
        if( neuronSetting->mName.contains("Skeleton") == false ) fullSettingName = base::String("%1_%2").arg(creatureName).arg(neuronSetting->mName);
        else fullSettingName = neuronSetting->mName;
        
        //std::cout << "nI " << nI << " neuron setting " << fullSettingName.toStdString() << " neuron " << neuron->name().toStdString() << " ";
        
        if( fullSettingName != neuron->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
//        std::cout << "setting\n" << *neuronSetting << "\n";
//        std::cout << "neuron before\n" << *neuron << "\n";
        
        neuron->mActivity = neuronSetting->mActivity;
        neuron->mMinActivity = neuronSetting->mMinActivity;
        neuron->mMaxActivity = neuronSetting->mMaxActivity;
        neuron->mFireThreshold = neuronSetting->mFireThreshold;
        neuron->mFireDecay = neuronSetting->mFireDecay;
        neuron->mGain = neuronSetting->mGain;
        neuron->mDecay = neuronSetting->mDecay;
        neuron->mRefractoryPeriod = static_cast<int>(neuronSetting->mRefractoryPeriod);
        
//        std::cout << "neuron after\n" << *neuron << "\n";
    }
    
    // apply neural connection settings
    
//    std::cout << "apply neural connection settings\n";
    int neuralConnectionCount = min( pSettings.mNeuralConnectionSettings.size(), pSimulationData.mNeuralConnections.size() );
    
    for(int cI=0; cI<neuralConnectionCount; ++cI)
    {
//        std::cout << "connection cI " << cI << "\n";
        
        const NeuralConnectionSetting* neuralConnectionSetting = pSettings.mNeuralConnectionSettings[cI];
        NeuralConnection* neuralConnection = const_cast<NeuralConnection*>( pSimulationData.mNeuralConnections[cI] );
        
//        std::cout << "neuralConnectionSetting " << neuralConnectionSetting->mNeuron1.toStdString() << " " << neuralConnectionSetting->mNeuron2.toStdString() << "\n";
//        std::cout << "neuralConnection " << neuralConnection->name().toStdString() << "\n";
        
        base::String fullSettingName;
        if(neuralConnectionSetting->mNeuron1.contains("Skeleton") == false) fullSettingName = base::String("%1_%2_%3_%4").arg(creatureName).arg(neuralConnectionSetting->mNeuron1).arg(creatureName).arg(neuralConnectionSetting->mNeuron2);
        else fullSettingName = base::String("%1_%2_%3").arg(neuralConnectionSetting->mNeuron1).arg(creatureName).arg(neuralConnectionSetting->mNeuron2);

        //std::cout << "cI " << cI << " connection setting " << fullSettingName.toStdString() << " connection " << neuralConnection->name().toStdString() << " ";
        
        if( fullSettingName != neuralConnection->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        //std::cout << "setting\n" << *neuralConnectionSetting << "\n";
        //std::cout << "connection before\n" << *neuralConnection << "\n";
        
        neuralConnection->mActivityScale = neuralConnectionSetting->mActivityScale;
        neuralConnection->mDelay = static_cast<int>(neuralConnectionSetting->mDelay);
        
        //std::cout << "connection after\n" << *neuralConnection << "\n";
    }
    
    // apply motor settings
    int motorCount = min( pSettings.mMotorSettings.size(), pSimulationData.mMotors.size() );
    
    for(int mI=0; mI<motorCount; ++mI)
    {
        const MotorSetting* motorSetting = pSettings.mMotorSettings[mI];
        MotorNeuron* motor = const_cast<MotorNeuron*>( pSimulationData.mMotors[mI] );
        
        base::String fullSettingName = base::String("%1_%2").arg(creatureName).arg(motorSetting->mName);
        
        //std::cout << "mI " << mI << " motor setting " << fullSettingName.toStdString() << " motor " << motor->name().toStdString() << " ";
        
        if( fullSettingName != motor->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        motor->mMinNeuralActivity = motorSetting->mMinNeuralActivity;
        motor->mMaxNeuralActivity = motorSetting->mMaxNeuralActivity;
        //motor->mEffectScale = motorSetting->mEffectScale;
        
        if( dynamic_cast<const DirMotorSetting*>( motorSetting ) != NULL && dynamic_cast<DirMotor*>(motor) != NULL )
        {
            const DirMotorSetting* dirMotorSetting = static_cast<const DirMotorSetting*>( motorSetting );
            DirMotor* dirMotor = static_cast<DirMotor*>( motor );
            
            //std::cout << "setting\n" << *dirMotorSetting << "\n";
            //std::cout << "dirMotor before\n" << *dirMotor << "\n";
            
            dirMotor->mMinDir = dirMotorSetting->mMinDir;
            dirMotor->mMaxDir = dirMotorSetting->mMaxDir;
            
            //std::cout << "dirMotor after\n" << *dirMotor << "\n";
        }
        else if( dynamic_cast<const LengthMotorSetting*>( motorSetting ) != NULL && dynamic_cast<LengthMotor*>(motor) != NULL )
        {
            const LengthMotorSetting* lengthMotorSetting = static_cast<const LengthMotorSetting*>( motorSetting );
            LengthMotor* lengthMotor = static_cast<LengthMotor*>( motor );
            
            //std::cout << "setting\n" << *lengthMotorSetting << "\n";
            //std::cout << "lengthMotor before\n" << *lengthMotor << "\n";
            
            lengthMotor->mMinLength = lengthMotorSetting->mMinLength;
            lengthMotor->mMaxLength = lengthMotorSetting->mMaxLength;
            
            //std::cout << "lengthMotor after\n" << *lengthMotor << "\n";
        }
    }
    
    // apply sensor settings
    int sensorCount = min( pSettings.mSensorSettings.size(), pSimulationData.mSensors.size() );
        
    for(int sI=0; sI<sensorCount; ++sI)
    {
        const SensorSetting* sensorSetting = pSettings.mSensorSettings[sI];
        SensorNeuron* sensor = const_cast<SensorNeuron*>( pSimulationData.mSensors[sI] );
                
        base::String fullSettingName;
        if( sensorSetting->mName.contains("Skeleton") == false ) fullSettingName = base::String("%1_%2").arg(creatureName).arg(sensorSetting->mName);
        else fullSettingName = sensorSetting->mName;
        
        //std::cout << "sI " << sI << " sensor setting " << fullSettingName.toStdString() << " sensor " << sensor->name().toStdString() << " ";
        
        if( fullSettingName != sensor->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        if( dynamic_cast<const DirSensorSetting*>( sensorSetting ) != NULL && dynamic_cast<DirSensor*>(sensor) != NULL )
        {
            const DirSensorSetting* dirSensorSetting = static_cast<const DirSensorSetting*>( sensorSetting );
            DirSensor* dirSensor = static_cast<DirSensor*>( sensor );
            
            //std::cout << "setting\n" << *dirSensorSetting << "\n";
            //std::cout << "dirSensor before\n" << *dirSensor << "\n";
            
            dirSensor->mMinDir = dirSensorSetting->mMinDir;
            dirSensor->mMaxDir = dirSensorSetting->mMaxDir;
            
            //std::cout << "dirSensor after\n" << *dirSensor << "\n";
        }
        else if( dynamic_cast<const LengthSensorSetting*>( sensorSetting ) != NULL && dynamic_cast<LengthSensor*>(sensor) != NULL )
        {
            const LengthSensorSetting* lengthSensorSetting = static_cast<const LengthSensorSetting*>( sensorSetting );
            LengthSensor* lengthSensor = static_cast<LengthSensor*>( sensor );
            
            //std::cout << "setting\n" << *lengthSensorSetting << "\n";
            //std::cout << "lengthSensor before\n" << *lengthSensor << "\n";
            
            lengthSensor->mMinLength = lengthSensorSetting->mMinLength;
            lengthSensor->mMaxLength = lengthSensorSetting->mMaxLength;
            
            //std::cout << "lengthSensor after\n" << *lengthSensor << "\n";
        }
    }
    
    // apply masspoint settings
    int massPointCount = min( pSettings.mMassPointSettings.size(), pSimulationData.mMassPoints.size() );
    
    //std::cout << " masspoint settings " << pSettings.mMassPointSettings.size() << " data " << pSimulationData.mMassPoints.size() << "\n";
    
    for(int mI=0; mI<massPointCount; ++mI)
    {
        const MassPointSetting* massPointSetting = pSettings.mMassPointSettings[mI];
        MassPoint3D* massPoint = const_cast< MassPoint3D* >( pSimulationData.mMassPoints[mI] );
        
        massPoint->setMass(massPointSetting->mMass);
        
        //std::cout << "mPI " << mI << " mass " << massPointSetting->mMass << "\n";
    }
    
    // apply spring settings
    int springCount = min( pSettings.mSpringSettings.size(), pSimulationData.mSprings.size() );
    
    for(int sI=0; sI<springCount; ++sI)
    {
        const SpringSetting* springSetting = pSettings.mSpringSettings[sI];
        DirSpring3D* spring = const_cast< DirSpring3D* >( pSimulationData.mSprings[sI] );
        
        //std::cout << "spring " << sI << "restLength " << springSetting->mRestLength << " restDir " << springSetting->mRestDir << "\n";
        
        spring->setRestLength(springSetting->mRestLength);
        spring->setRestDir(springSetting->mRestDir);
        spring->setStiffness(springSetting->mStiffness);
        spring->setDirStiffness(springSetting->mDirStiffness);
        spring->setDamping(springSetting->mDamping);
    }

    //std::cout << "SimulationSettingsManager::applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData ) end\n";
}

void
SimulationSettingsManager::applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData, float pScale )
{
    //std::cout << "SimulationSettingsManager::applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData, float pScale ) begin\n";
    
    float scale_ = 1.0 - pScale;
    
    const base::String& creatureName = pSimulationData.mCreatureName;
    
    // apply neuron settings
    int neuronCount = min( pSettings.mNeuronSettings.size(), pSimulationData.mNeurons.size() );
    for(int nI=0; nI<neuronCount; ++nI)
    {
        const NeuronSetting* neuronSetting = pSettings.mNeuronSettings[nI];
        Neuron* neuron = const_cast<Neuron*>( pSimulationData.mNeurons[nI] );
        
        base::String fullSettingName;
        if( neuronSetting->mName.contains("Skeleton") == false ) fullSettingName = base::String("%1_%2").arg(creatureName).arg(neuronSetting->mName);
        else fullSettingName = neuronSetting->mName;
        
        //std::cout << "nI " << nI << " neuron setting " << fullSettingName.toStdString() << " neuron " << neuron->name().toStdString() << " ";
        
        if( fullSettingName != neuron->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        //std::cout << "setting\n" << *neuronSetting << "\n";
        //std::cout << "neuron before\n" << *neuron << "\n";
        
        neuron->mActivity = neuron->mActivity * scale_ + neuronSetting->mActivity * pScale;
        neuron->mMinActivity = neuron->mMinActivity * scale_ + neuronSetting->mMinActivity * pScale;
        neuron->mMaxActivity = neuron->mMaxActivity * scale_ + neuronSetting->mMaxActivity * pScale;
        neuron->mFireThreshold = neuron->mFireThreshold * scale_ + neuronSetting->mFireThreshold * pScale;
        neuron->mFireDecay = neuron->mFireDecay * scale_ + neuronSetting->mFireDecay * pScale;
        neuron->mGain = neuron->mGain * scale_ + neuronSetting->mGain * pScale;
        neuron->mDecay = neuron->mDecay * scale_ + neuronSetting->mDecay * pScale;
        neuron->mRefractoryPeriod = static_cast<int>( neuron->mRefractoryPeriod * scale_ + neuronSetting->mRefractoryPeriod * pScale );
        
        //std::cout << "neuron after\n" << *neuron << "\n";
    }
    
    // apply neural connection settings
    int neuralConnectionCount = min( pSettings.mNeuralConnectionSettings.size(), pSimulationData.mNeuralConnections.size() );
    
    for(int cI=0; cI<neuralConnectionCount; ++cI)
    {
        const NeuralConnectionSetting* neuralConnectionSetting = pSettings.mNeuralConnectionSettings[cI];
        NeuralConnection* neuralConnection = const_cast<NeuralConnection*>( pSimulationData.mNeuralConnections[cI] );
        
        base::String fullSettingName;
        if(neuralConnectionSetting->mNeuron1.contains("Skeleton") == false) fullSettingName = base::String("%1_%2_%3_%4").arg(creatureName).arg(neuralConnectionSetting->mNeuron1).arg(creatureName).arg(neuralConnectionSetting->mNeuron2);
        else fullSettingName = base::String("%1_%2_%3").arg(neuralConnectionSetting->mNeuron1).arg(creatureName).arg(neuralConnectionSetting->mNeuron2);
        
        //std::cout << "cI " << cI << " connection setting " << fullSettingName.toStdString() << " connection " << neuralConnection->name().toStdString() << " ";
        
        if( fullSettingName != neuralConnection->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        //std::cout << "setting\n" << *neuralConnectionSetting << "\n";
        //std::cout << "connection before\n" << *neuralConnection << "\n";
        
        neuralConnection->mActivityScale = neuralConnection->mActivityScale * scale_ + neuralConnectionSetting->mActivityScale * pScale;
        neuralConnection->mDelay = static_cast<int>( neuralConnection->mDelay * scale_ + neuralConnectionSetting->mDelay * pScale );
        
        //std::cout << "connection after\n" << *neuralConnection << "\n";
    }
    
    // apply motor settings
    int motorCount = min( pSettings.mMotorSettings.size(), pSimulationData.mMotors.size() );
    
    for(int mI=0; mI<motorCount; ++mI)
    {
        const MotorSetting* motorSetting = pSettings.mMotorSettings[mI];
        MotorNeuron* motor = const_cast<MotorNeuron*>( pSimulationData.mMotors[mI] );
        
        base::String fullSettingName = base::String("%1_%2").arg(creatureName).arg(motorSetting->mName);
        
        //std::cout << "mI " << mI << " motor setting " << fullSettingName.toStdString() << " motor " << motor->name().toStdString() << " ";
        
        if( fullSettingName != motor->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        motor->mMinNeuralActivity = motorSetting->mMinNeuralActivity;
        motor->mMaxNeuralActivity = motorSetting->mMaxNeuralActivity;
        //motor->mEffectScale = motorSetting->mEffectScale;
        
        if( dynamic_cast<const DirMotorSetting*>( motorSetting ) != NULL && dynamic_cast<DirMotor*>(motor) != NULL )
        {
            const DirMotorSetting* dirMotorSetting = static_cast<const DirMotorSetting*>( motorSetting );
            DirMotor* dirMotor = static_cast<DirMotor*>( motor );
            
            //std::cout << "setting\n" << *dirMotorSetting << "\n";
            //std::cout << "dirMotor before\n" << *dirMotor << "\n";
            
            dirMotor->mMinDir = dirMotor->mMinDir * scale_ + dirMotorSetting->mMinDir * pScale;
            dirMotor->mMaxDir = dirMotor->mMaxDir * scale_ + dirMotorSetting->mMaxDir * pScale;
            
            //std::cout << "dirMotor after\n" << *dirMotor << "\n";
        }
        else if( dynamic_cast<const LengthMotorSetting*>( motorSetting ) != NULL && dynamic_cast<LengthMotor*>(motor) != NULL )
        {
            const LengthMotorSetting* lengthMotorSetting = static_cast<const LengthMotorSetting*>( motorSetting );
            LengthMotor* lengthMotor = static_cast<LengthMotor*>( motor );
            
            //std::cout << "setting\n" << *lengthMotorSetting << "\n";
            //std::cout << "lengthMotor before\n" << *lengthMotor << "\n";
            
            lengthMotor->mMinLength = lengthMotor->mMinLength * scale_ + lengthMotorSetting->mMinLength * pScale;
            lengthMotor->mMaxLength = lengthMotor->mMaxLength * scale_ + lengthMotorSetting->mMaxLength * pScale;
            
            //std::cout << "lengthMotor after\n" << *lengthMotor << "\n";
        }
    }
    
    // apply sensor settings
    int sensorCount = min( pSettings.mSensorSettings.size(), pSimulationData.mSensors.size() );
    
    for(int sI=0; sI<sensorCount; ++sI)
    {
        const SensorSetting* sensorSetting = pSettings.mSensorSettings[sI];
        SensorNeuron* sensor = const_cast<SensorNeuron*>( pSimulationData.mSensors[sI] );
        
        base::String fullSettingName;
        if( sensorSetting->mName.contains("Skeleton") == false ) fullSettingName = base::String("%1_%2").arg(creatureName).arg(sensorSetting->mName);
        else fullSettingName = sensorSetting->mName;
        
        //std::cout << "sI " << sI << " sensor setting " << fullSettingName.toStdString() << " sensor " << sensor->name().toStdString() << " ";
        
        if( fullSettingName != sensor->name() )
        {
            //std::cout << "mismatch\n";
            
            continue;
        }
        
        //std::cout << "match\n";
        
        if( dynamic_cast<const DirSensorSetting*>( sensorSetting ) != NULL && dynamic_cast<DirSensor*>(sensor) != NULL )
        {
            const DirSensorSetting* dirSensorSetting = static_cast<const DirSensorSetting*>( sensorSetting );
            DirSensor* dirSensor = static_cast<DirSensor*>( sensor );
            
            //std::cout << "setting\n" << *dirSensorSetting << "\n";
            //std::cout << "dirSensor before\n" << *dirSensor << "\n";
            
            dirSensor->mMinDir = dirSensor->mMinDir * scale_ + dirSensorSetting->mMinDir * pScale;
            dirSensor->mMaxDir = dirSensor->mMaxDir * scale_ + dirSensorSetting->mMaxDir * pScale;
            
            //std::cout << "dirSensor after\n" << *dirSensor << "\n";
        }
        else if( dynamic_cast<const LengthSensorSetting*>( sensorSetting ) != NULL && dynamic_cast<LengthSensor*>(sensor) != NULL )
        {
            const LengthSensorSetting* lengthSensorSetting = static_cast<const LengthSensorSetting*>( sensorSetting );
            LengthSensor* lengthSensor = static_cast<LengthSensor*>( sensor );
            
            //std::cout << "setting\n" << *lengthSensorSetting << "\n";
            //std::cout << "lengthSensor before\n" << *lengthSensor << "\n";
            
            lengthSensor->mMinLength = lengthSensor->mMinLength * scale_ + lengthSensorSetting->mMinLength * pScale;
            lengthSensor->mMaxLength = lengthSensor->mMaxLength * scale_ + lengthSensorSetting->mMaxLength * pScale;
            
            //std::cout << "lengthSensor after\n" << *lengthSensor << "\n";
        }
    }
    
    // apply masspoint settings
    int massPointCount = min( pSettings.mMassPointSettings.size(), pSimulationData.mMassPoints.size() );
    
    for(int mI=0; mI<massPointCount; ++mI)
    {
        const MassPointSetting* massPointSetting = pSettings.mMassPointSettings[mI];
        MassPoint3D* massPoint = const_cast< MassPoint3D* >( pSimulationData.mMassPoints[mI] );
        
        massPoint->setMass( massPoint->mass() * scale_ + massPointSetting->mMass * pScale );
    }
    
    // apply spring settings
    int springCount = min( pSettings.mSpringSettings.size(), pSimulationData.mSprings.size() );
    
    for(int sI=0; sI<springCount; ++sI)
    {
        const SpringSetting* springSetting = pSettings.mSpringSettings[sI];
        DirSpring3D* spring = const_cast< DirSpring3D* >( pSimulationData.mSprings[sI] );
        
        spring->setRestLength( spring->restLength() * scale_ + springSetting->mRestLength * pScale );
        spring->setRestDir( spring->restDir() * scale_ + springSetting->mRestDir * pScale );
        spring->setStiffness( spring->stiffness() * scale_ + springSetting->mStiffness * pScale );
        spring->setDirStiffness( spring->dirStiffness() * scale_ + springSetting->mDirStiffness * pScale );
        spring->setDamping( spring->damping() * scale_ + springSetting->mDamping * pScale );
    }
    
    //std::cout << "SimulationSettingsManager::applySettings( const SimulationSettings& pSettings, SimulationData& pSimulationData, float pScale ) end\n";
}

SimulationSettings
SimulationSettingsManager::mixSettings(const vis2::Array< base::String >& pSettingNames, const vis2::Array<float>& pSettingScales)
{
    SimulationSettings mixedSettings;
    
    int settingsCount = min( pSettingNames.size(), pSettingScales.size() );
    if( settingsCount == 0 ) return mixedSettings;
    
    int startSettingsIndex = 0;
    while( mSettingsPool.contains( pSettingNames[startSettingsIndex] ) == false && startSettingsIndex < settingsCount ) startSettingsIndex++;
    if( startSettingsIndex >= settingsCount ) return mixedSettings;
    
    mixedSettings = mixSettings( mSettingsPool[ pSettingNames[startSettingsIndex] ], pSettingScales[startSettingsIndex] );
    
    for(int settingsIndex=startSettingsIndex+1; settingsIndex < settingsCount; ++settingsIndex)
    {
        if( mSettingsPool.contains( pSettingNames[settingsIndex] ) == false ) continue;
        
        mixSettings( mixedSettings, mSettingsPool[ pSettingNames[settingsIndex] ], pSettingScales[settingsIndex] );
    }
    
    return mixedSettings;
}

SimulationSettings
SimulationSettingsManager::mixSettings( const SimulationSettings& pSettings, float pMixValue )
{
    //std::cout << "SimulationSettingsManager::mixSettings( const SimulationSettings& pSettings, float pMixValue ) begin\n";
    
    //std::cout << "pMixValue " << pMixValue << "\n";
    //std::cout << "pSettings\n" << pSettings << "\n";
    
    SimulationSettings mixedSettings(pSettings);
    
    // mix neuron settings
    int neuronSettingsCount = mixedSettings.mNeuronSettings.size();
    for(int nsI=0; nsI<neuronSettingsCount; ++nsI)
    {
        NeuronSetting* mixedNeuronSetting = mixedSettings.mNeuronSettings[nsI];
        mixedNeuronSetting->mActivity *= pMixValue;
        mixedNeuronSetting->mMinActivity *= pMixValue;
        mixedNeuronSetting->mMaxActivity *= pMixValue;
        mixedNeuronSetting->mFireThreshold *= pMixValue;
        mixedNeuronSetting->mFireDecay *= pMixValue;
        mixedNeuronSetting->mGain *= pMixValue;
        mixedNeuronSetting->mDecay *= pMixValue;
        mixedNeuronSetting->mRefractoryPeriod *= pMixValue;
    }
    
    // mix neural connection settings
    int connectionSettingsCount = mixedSettings.mNeuralConnectionSettings.size();
    for(int csI=0; csI<connectionSettingsCount; ++csI)
    {
        NeuralConnectionSetting* mixedConnectionSetting = mixedSettings.mNeuralConnectionSettings[csI];
        mixedConnectionSetting->mActivityScale *= pMixValue;
        mixedConnectionSetting->mDelay *= pMixValue;
    }
    
    // mix motor settings
    int motorSettingsCount = mixedSettings.mMotorSettings.size();
    for(int msI=0; msI<motorSettingsCount; ++msI)
    {
        MotorSetting* mixedMotorSetting = mixedSettings.mMotorSettings[msI];
        
        mixedMotorSetting->mMinNeuralActivity *= pMixValue;
        mixedMotorSetting->mMaxNeuralActivity *= pMixValue;
        //mixedMotorSetting->mEffectScale *= pMixValue;
        
        if( dynamic_cast<DirMotorSetting*>(mixedMotorSetting) != NULL )
        {
            DirMotorSetting* mixedDirMotorSetting = static_cast<DirMotorSetting*>( mixedMotorSetting );
            
            mixedDirMotorSetting->mMinDir *= pMixValue;
            mixedDirMotorSetting->mMaxDir *= pMixValue;
        }
        else if( dynamic_cast<LengthMotorSetting*>(mixedMotorSetting) != NULL )
        {
            LengthMotorSetting* mixedLengthMotorSetting = static_cast<LengthMotorSetting*>( mixedMotorSetting );
            
            mixedLengthMotorSetting->mMinLength *= pMixValue;
            mixedLengthMotorSetting->mMaxLength *= pMixValue;
        }
    }
    
    // mix sensor settings
    int sensorSettingsCount = mixedSettings.mSensorSettings.size();
    for(int ssI=0; ssI<sensorSettingsCount; ++ssI)
    {
        SensorSetting* mixedSensorSetting = mixedSettings.mSensorSettings[ssI];

        if( dynamic_cast<DirSensorSetting*>(mixedSensorSetting) != NULL )
        {
            DirSensorSetting* mixedDirSensorSetting = static_cast<DirSensorSetting*>( mixedSensorSetting );
            
            mixedDirSensorSetting->mMinDir *= pMixValue;
            mixedDirSensorSetting->mMaxDir *= pMixValue;
        }
        else if( dynamic_cast<LengthSensorSetting*>(mixedSensorSetting) != NULL )
        {
            LengthSensorSetting* mixedLengthSensorSetting = static_cast<LengthSensorSetting*>( mixedSensorSetting );
            
            mixedLengthSensorSetting->mMinLength *= pMixValue;
            mixedLengthSensorSetting->mMaxLength *= pMixValue;
        }
    }
    
    // mix mass point settings
    int massPointCount = mixedSettings.mMassPointSettings.size();
    for(int mI=0; mI<massPointCount; ++mI)
    {
        MassPointSetting* mixedMassPointSetting = mixedSettings.mMassPointSettings[mI];
        
        mixedMassPointSetting->mMass *= pMixValue;
    }
    
    // mix spring settings
    int springCount = mixedSettings.mSpringSettings.size();
    for(int sI=0; sI<springCount; ++sI)
    {
        SpringSetting* mixedSpringSetting = mixedSettings.mSpringSettings[sI];
        
        mixedSpringSetting->mLength *= pMixValue;
        mixedSpringSetting->mRestLength *= pMixValue;
        mixedSpringSetting->mStiffness *= pMixValue;
        mixedSpringSetting->mDirection *= pMixValue;
        mixedSpringSetting->mRestDir *= pMixValue;
        mixedSpringSetting->mDirStiffness *= pMixValue;
        mixedSpringSetting->mDamping *= pMixValue;
    }
    
    //std::cout << "mixedSettings\n" << mixedSettings << "\n";
    
    //std::cout << "SimulationSettingsManager::mixSettings( const SimulationSettings& pSettings, float pMixValue ) end\n";
    
    return mixedSettings;
}

void
SimulationSettingsManager::mixSettings( SimulationSettings& pMixSettings, const SimulationSettings& pSettings, float pMixValue )
{
    //std::cout << "SimulationSettingsManager::mixSettings masspoints mixSettings " << pMixSettings.mMassPointSettings.size() << " settings " << pSettings.mMassPointSettings.size() << "\n";
    
    //std::cout << "SimulationSettingsManager::mixSettings( SimulationSettings& pMixSettings, const SimulationSettings& pSettings, float pMixValue ) begin\n";
    
    //std::cout << "pMixValue " << pMixValue << "\n";
    //std::cout << "pMixSettings\n" << pMixSettings << "\n";
    //std::cout << "pSettings\n" << pSettings << "\n";
    
    // mix neuron settings
    int neuronSettingsCount = min( pMixSettings.mNeuronSettings.size(), pSettings.mNeuronSettings.size() );

    for(int nsI=0; nsI<neuronSettingsCount; ++nsI)
    {
        NeuronSetting* mixedNeuronSetting = pMixSettings.mNeuronSettings[nsI];
        const NeuronSetting* neuronSetting = pSettings.mNeuronSettings[nsI];
        
        mixedNeuronSetting->mActivity += neuronSetting->mActivity * pMixValue;
        mixedNeuronSetting->mMinActivity += neuronSetting->mMinActivity * pMixValue;
        mixedNeuronSetting->mMaxActivity += neuronSetting->mMaxActivity * pMixValue;
        mixedNeuronSetting->mFireThreshold += neuronSetting->mFireThreshold * pMixValue;
        mixedNeuronSetting->mFireDecay += neuronSetting->mFireDecay * pMixValue;
        mixedNeuronSetting->mGain += neuronSetting->mGain * pMixValue;
        mixedNeuronSetting->mDecay += neuronSetting->mDecay * pMixValue;
        mixedNeuronSetting->mRefractoryPeriod += neuronSetting->mRefractoryPeriod * pMixValue;
    }
    
    // mix neural connection settings
    int connectionSettingsCount = min( pMixSettings.mNeuralConnectionSettings.size(), pSettings.mNeuralConnectionSettings.size() );
    
    for(int csI=0; csI<connectionSettingsCount; ++csI)
    {
        NeuralConnectionSetting* mixedConnectionSetting = pMixSettings.mNeuralConnectionSettings[csI];
        const NeuralConnectionSetting* connectionSetting = pSettings.mNeuralConnectionSettings[csI];
        
        mixedConnectionSetting->mActivityScale += connectionSetting->mActivityScale * pMixValue;
        mixedConnectionSetting->mDelay += connectionSetting->mDelay * pMixValue;
    }
    
    // mix motor settings
    int motorSettingsCount = min( pMixSettings.mMotorSettings.size(), pSettings.mMotorSettings.size() );
    
    for(int msI=0; msI<motorSettingsCount; ++msI)
    {
        MotorSetting* mixedMotorSetting = pMixSettings.mMotorSettings[msI];
        const MotorSetting* motorSetting = pSettings.mMotorSettings[msI];
        
        mixedMotorSetting->mMinNeuralActivity += motorSetting->mMinNeuralActivity * pMixValue;
        mixedMotorSetting->mMaxNeuralActivity += motorSetting->mMaxNeuralActivity * pMixValue;
        //mixedMotorSetting->mEffectScale += motorSetting->mEffectScale * pMixValue;
        
        if( dynamic_cast<DirMotorSetting*>(mixedMotorSetting) != NULL && dynamic_cast<const DirMotorSetting*>(motorSetting) != NULL )
        {
            DirMotorSetting* mixedDirMotorSetting = static_cast<DirMotorSetting*>( mixedMotorSetting );
            const DirMotorSetting* dirMotorSetting = static_cast<const DirMotorSetting*>( motorSetting );
            
            mixedDirMotorSetting->mMinDir += dirMotorSetting->mMinDir * pMixValue;
            mixedDirMotorSetting->mMaxDir += dirMotorSetting->mMaxDir * pMixValue;
        }
        else if( dynamic_cast<LengthMotorSetting*>(mixedMotorSetting) != NULL && dynamic_cast<const LengthMotorSetting*>(motorSetting) != NULL )
        {
            LengthMotorSetting* mixedLengthMotorSetting = static_cast<LengthMotorSetting*>( mixedMotorSetting );
            const LengthMotorSetting* lengthMotorSetting = static_cast<const LengthMotorSetting*>( motorSetting );
            
            mixedLengthMotorSetting->mMinLength += lengthMotorSetting->mMinLength * pMixValue;
            mixedLengthMotorSetting->mMaxLength += lengthMotorSetting->mMaxLength * pMixValue;
        }
    }
    
    // mix sensor settings
    int sensorSettingsCount = min( pMixSettings.mSensorSettings.size(), pSettings.mSensorSettings.size() );
    
    for(int ssI=0; ssI<sensorSettingsCount; ++ssI)
    {
        SensorSetting* mixedSensorSetting = pMixSettings.mSensorSettings[ssI];
        const SensorSetting* sensorSetting = pSettings.mSensorSettings[ssI];

        if( dynamic_cast<DirSensorSetting*>(mixedSensorSetting) != NULL && dynamic_cast<const DirSensorSetting*>(sensorSetting) != NULL )
        {
            DirSensorSetting* mixedDirSensorSetting = static_cast<DirSensorSetting*>( mixedSensorSetting );
            const DirSensorSetting* dirSensorSetting = static_cast<const DirSensorSetting*>( sensorSetting );
            
            mixedDirSensorSetting->mMinDir += dirSensorSetting->mMinDir * pMixValue;
            mixedDirSensorSetting->mMaxDir += dirSensorSetting->mMaxDir * pMixValue;
        }
        else if( dynamic_cast<LengthSensorSetting*>(mixedSensorSetting) != NULL && dynamic_cast<const LengthSensorSetting*>(sensorSetting) != NULL )
        {
            LengthSensorSetting* mixedLengthSensorSetting = static_cast<LengthSensorSetting*>( mixedSensorSetting );
            const LengthSensorSetting* lengthSensorSetting = static_cast<const LengthSensorSetting*>( sensorSetting );
            
            mixedLengthSensorSetting->mMinLength += lengthSensorSetting->mMinLength * pMixValue;
            mixedLengthSensorSetting->mMaxLength += lengthSensorSetting->mMaxLength * pMixValue;
        }
    }
    
    // mix mass point settings
    int massPointSettingsCount = min( pMixSettings.mMassPointSettings.size(), pSettings.mMassPointSettings.size() );
    
    //std::cout << "masspoint settings " << pMixSettings.mMassPointSettings.size() << " data " << pSettings.mMassPointSettings.size() << "\n";
    
    for(int mI=0; mI<massPointSettingsCount; ++mI)
    {
        MassPointSetting* mixedMassPointSetting = pMixSettings.mMassPointSettings[mI];
        const MassPointSetting* massPointSetting = pSettings.mMassPointSettings[mI];
        
        mixedMassPointSetting->mMass += massPointSetting->mMass * pMixValue;
    }
    
    // mix spring settings
    int springSettingsCount = min( pMixSettings.mSpringSettings.size(), pSettings.mSpringSettings.size() );
    
    for(int sI=0; sI<springSettingsCount; ++sI)
    {
        SpringSetting* mixedSpringSetting = pMixSettings.mSpringSettings[sI];
        const SpringSetting* springSetting = pSettings.mSpringSettings[sI];
        
        mixedSpringSetting->mLength += springSetting->mLength * pMixValue;
        mixedSpringSetting->mRestLength += springSetting->mRestLength * pMixValue;
        mixedSpringSetting->mStiffness += springSetting->mStiffness * pMixValue;
        mixedSpringSetting->mDirection += springSetting->mDirection * pMixValue;
        mixedSpringSetting->mRestDir += springSetting->mRestDir * pMixValue;
        mixedSpringSetting->mDirStiffness += springSetting->mDirStiffness * pMixValue;
        mixedSpringSetting->mDamping += springSetting->mDamping * pMixValue;
    }
    
    //std::cout << "pMixSettings\n" << pMixSettings << "\n";
    
    //std::cout << "SimulationSettingsManager::mixSettings( SimulationSettings& pMixSettings, const SimulationSettings& pSettings, float pMixValue ) end\n";
}
