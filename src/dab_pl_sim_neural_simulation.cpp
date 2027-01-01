/** \file dab_pl_sim_neural_simulation.cpp
 */

#include "dab_pl_sim_neural_simulation.h"
//#include "body_simulation.h"
#include "dab_pl_memory_leak_checker.h"
//#include "iso_com_manager.h"

#include <algorithm>
#include <regex>

using namespace dab;
using namespace dab::pl;

#pragma mark NeuralSignal Implementation

NeuralSignal::NeuralSignal()
: mDelay(0)
, mValue(0.0)
{}

NeuralSignal::NeuralSignal( int pDelay, float pValue )
: mDelay( pDelay )
, mValue( pValue )
{}

NeuralSignal::NeuralSignal( const NeuralSignal& pSignal )
: mDelay( pSignal.mDelay )
, mValue( pSignal.mValue )
{}

NeuralSignal::~NeuralSignal()
{}

const NeuralSignal&
NeuralSignal::operator=( const NeuralSignal& pSignal )
{
    mDelay = pSignal.mDelay;
    mValue = pSignal.mValue;
    
    return *this;
}

#pragma mark Neuron Implementation

unsigned int Neuron::sId = 0;

Neuron::Neuron()
: mId( sId )
, mName("neuron" + std::to_string(mId))
, mActivity( 0.0 )
, mBackupActivity( 0.0 )
, mMinActivity( 0.0 )
, mMaxActivity( 1.0 )
, mGain( 0.0 )
, mDecay( 0.0 )
, mFireThreshold( 1.0 )
, mFireDecay( 1.0 )
, mRefractoryPeriod( 0 )
, mCurrentRefractoryPeriod( 0 )
{
    //std::cout << "create neuron " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::Neuron( float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod )
: mId( sId )
, mName("neuron" + std::to_string(mId))
, mActivity( pActivity )
, mBackupActivity( pActivity )
, mMinActivity( pMinActivity )
, mMaxActivity( pMaxActivity )
, mGain( pGain )
, mDecay( pDecay )
, mFireThreshold( pFireThreshold )
, mFireDecay( pFireDecay )
, mRefractoryPeriod( pRefractoryPeriod )
, mCurrentRefractoryPeriod( 0 )
{
    //std::cout << "create neuron " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::Neuron( const std::string& pName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod )
: mId( sId )
, mName( pName )
, mActivity( pActivity )
, mBackupActivity( pActivity )
, mMinActivity( pMinActivity )
, mMaxActivity( pMaxActivity )
, mGain( pGain )
, mDecay( pDecay )
, mFireThreshold( pFireThreshold )
, mFireDecay( pFireDecay )
, mRefractoryPeriod( pRefractoryPeriod )
, mCurrentRefractoryPeriod( 0 )
{
    //std::cout << "create neuron " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::Neuron( const Neuron& pNeuron )
: mId( sId )
, mName( pNeuron.mName )
, mActivity( pNeuron.mActivity )
, mBackupActivity( pNeuron.mBackupActivity )
, mMinActivity( pNeuron.mMinActivity )
, mMaxActivity( pNeuron.mMaxActivity )
, mGain( pNeuron.mGain )
, mDecay( pNeuron.mDecay )
, mFireThreshold( pNeuron.mFireThreshold )
, mFireDecay( pNeuron.mFireDecay )
, mRefractoryPeriod( pNeuron.mRefractoryPeriod )
, mCurrentRefractoryPeriod( pNeuron.mCurrentRefractoryPeriod )
{
    //std::cout << "create neuron " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::~Neuron()
{
    //std::cout << "delete neuron " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().removeAddress( (int)this, mName );
    
    NeuralSimulation::get().removeNeuron(this);
    //!!ComManager::get().deregisterNeuron(mName);
	
    int inputConnectionCount = mInputConnections.size();
    for(int iI=inputConnectionCount - 1; iI>=0; --iI)
    {
        mInputConnections[iI]->neuron1()->removeOutputConnection(mInputConnections[iI]);
        delete mInputConnections[iI];
    }
    mInputConnections.clear();
	
	int outputConnectionCount = mOutputConnections.size();
	for( int oI=0; oI<outputConnectionCount; ++oI )
    {
        mOutputConnections[oI]->neuron2()->removeInputConnection(mOutputConnections[oI]);
        delete mOutputConnections[oI];
    }
	mOutputConnections.clear();
}

int
Neuron::id() const
{
    return mId;
}

const std::string&
Neuron::name() const
{
    return mName;
}

float
Neuron::minActivity() const
{
    return mMinActivity;
}

float
Neuron::maxActivity() const
{
    return mMaxActivity;
}

float
Neuron::activity() const
{
	return mActivity;
}

float
Neuron::gain() const
{
    return mGain;
}

float
Neuron::decay() const
{
    return mDecay;
}

float
Neuron::fireThreshold() const
{
    return mFireThreshold;
}

float
Neuron::fireDecay() const
{
    return mFireDecay;
}

int
Neuron::refractoryPeriod() const
{
    return mRefractoryPeriod;
}

unsigned int
Neuron::inputConnectionCount() const
{
	return mInputConnections.size();
}

unsigned int
Neuron::outputConnectionCount() const
{
	return mOutputConnections.size();
}

std::vector< NeuralConnection* >&
Neuron::inputConnections()
{
    return mInputConnections;
}

std::vector< NeuralConnection* >&
Neuron::outputConnections()
{
    return mOutputConnections;
}

const std::vector< NeuralConnection* >&
Neuron::inputConnections() const
{
    return mInputConnections;
}

const std::vector< NeuralConnection* >&
Neuron::outputConnections() const
{
    return mOutputConnections;
}

NeuralConnection*
Neuron::inputConnection( Neuron* pNeuron )
{
	int inputConnectionCount = mInputConnections.size();
	for( int iI=0; iI<inputConnectionCount; ++iI )
	{
		if( mInputConnections[iI]->neuron1() == pNeuron ) return mInputConnections[iI];
	}
	return NULL;
}

NeuralConnection*
Neuron::outputConnection( Neuron* pNeuron )
{
	int outputConnectionCount = mOutputConnections.size();
	for( int oI=0; oI<outputConnectionCount; ++oI )
	{
		if( mOutputConnections[oI]->neuron2() == pNeuron ) return mOutputConnections[oI];
	}
	return NULL;
}

void
Neuron::removeInputConnection( NeuralConnection* pConnection )
{
    auto inIt = std::find(mInputConnections.begin(), mInputConnections.end(), pConnection);
    if (inIt != mInputConnections.end())
        mInputConnections.erase(inIt);
}

void
Neuron::removeOutputConnection( NeuralConnection* pConnection )
{
    auto outIt = std::find(mOutputConnections.begin(), mOutputConnections.end(), pConnection);
    if (outIt != mOutputConnections.end())
        mOutputConnections.erase(outIt);
}

bool
Neuron::isConnected( Neuron* pNeuron ) const
{
   	int inputConnectionCount = mInputConnections.size();
	for( int iI=0; iI<inputConnectionCount; ++iI )
	{
		if( mInputConnections[iI]->neuron1() == pNeuron ) return true;
	}
    
    int outputConnectionCount = mOutputConnections.size();
	for( int oI=0; oI<outputConnectionCount; ++oI )
	{
		if( mOutputConnections[oI]->neuron2() == pNeuron ) return true;
	}
    
	return false;
}

NeuralConnection*
Neuron::connect( Neuron* pNeuron )
{
	if( outputConnection( pNeuron ) != NULL ) return NULL;
	
	NeuralConnection* connection = new NeuralConnection( this, pNeuron );
	
	mOutputConnections.push_back( connection );
	
	pNeuron->mInputConnections.push_back( connection );
    
    return connection;
}

NeuralConnection*
Neuron::connect( Neuron* pNeuron, float pScale, unsigned int pDelay )
{
    NeuralConnection* connection = outputConnection( pNeuron );
    
	if( connection != NULL )
    {
        connection->setScale(pScale);
        connection->setDelay(pDelay);
        
        //std::cout << "update connection " << connection->name() << " scale " << connection->scale() << " delay " << connection->delay() << "\n";
        
        return NULL;
    }
	
	connection = new NeuralConnection( this, pNeuron, pScale, pDelay );
    
    //std::cout << "create connection " << connection->name() << " scale " << connection->scale() << " delay " << connection->delay() << "\n";
	
	mOutputConnections.push_back( connection );
	
	pNeuron->mInputConnections.push_back( connection );
    
    return connection;
}

void
Neuron::disconnect( Neuron* pNeuron )
{
	NeuralConnection* connection = outputConnection( pNeuron );
	
	if( connection == NULL ) return;
    
    //std::cout << "remove connection " << connection->name()<< "\n";
	
    auto outIt = std::find(mOutputConnections.begin(), mOutputConnections.end(), connection);
    if (outIt != mOutputConnections.end())
        mOutputConnections.erase(outIt);

    auto inIt = std::find(pNeuron->mInputConnections.begin(), pNeuron->mInputConnections.end(), connection);
    if (inIt != pNeuron->mInputConnections.end())
        pNeuron->mInputConnections.erase(inIt);

    delete connection;
}

void
Neuron::setActivity( float pActivity )
{
    //if( mName.startsWith("Skeleton") == false ) std::cout << "neuron " << mName << " set activity " << pActivity << "\n";
    
    mBackupActivity = pActivity;
    
    //mActivity = 0.0;
}

void
Neuron::addActivity( float pActivity )
{
    //    std::cout << "neuron " << mName << " add activity " << pActivity << "\n";
    //
    //    std::cout << "bAct " << mBackupActivity;
    
	mBackupActivity += pActivity;
    
    //   std::cout << " -> " << mBackupActivity << "\n";
}

void
Neuron::setMinActivity( float pMinActivity )
{
    mMinActivity = pMinActivity;
}

void
Neuron::setMaxActivity( float pMaxActivity )
{
    mMaxActivity = pMaxActivity;
}

void
Neuron::setGain( float pGain )
{
    mGain = pGain;
}

void
Neuron::setDecay( float pDecay )
{
    mDecay = pDecay;
}

void
Neuron::setFireThreshold( float pFireThreshold )
{
    mFireThreshold = pFireThreshold;
}

void
Neuron::setFireDecay( float pFireDecay )
{
    mFireDecay = pFireDecay;
}

void
Neuron::setRefractoryPeriod( int pRefractoryPeriod )
{
	mRefractoryPeriod = pRefractoryPeriod;
}

void
Neuron::resetCurrentRefractoryPeriod()
{
    mCurrentRefractoryPeriod = 0;
}

void
Neuron::update()
{
    // TODO
    
	//std::cout << "NeuralNode::update() begin\n";
    //std::cout << "node " << mName << " input count " << mInputConnections.size() << " output count " << mOutputConnections.size() << "\n";
    
    //if(mName == "creature0_segment0_lengthMotorNeuron0") std::cout << "1: update neuron " << mName << " bActivity " << mBackupActivity << " activity " << mActivity << " threshold " << mFireThreshold << " fireDecay " << mFireDecay << " decay " << mDecay << " refPeriod " << mRefractoryPeriod << " curRefPeriod " << mCurrentRefractoryPeriod << "\n";
    
    //if(mName == "creature0_neuron14") std::cout << "update neuron " << mName << " min " << mMinActivity << " max " << mMaxActivity <<  " 1: " << mBackupActivity;
    
    if( mCurrentRefractoryPeriod > 0 ) mCurrentRefractoryPeriod -= 1;
    
    if( mCurrentRefractoryPeriod > 0 || mActivity < mFireThreshold )
    {
        int outputConnectionCount = mOutputConnections.size();
        for( int oI=0; oI<outputConnectionCount; ++oI ) mOutputConnections[oI]->update();
    }
    else
    {
        int outputConnectionCount = mOutputConnections.size();
        for( int oI=0; oI<outputConnectionCount; ++oI )
        {
            mOutputConnections[oI]->update( mActivity );
        }
        
        mBackupActivity -= mFireDecay;
        mCurrentRefractoryPeriod = mRefractoryPeriod;
    }
    
    //if(mName == "creature0_neuron14") std::cout << " 2: " << mBackupActivity;
    
    mBackupActivity += mGain;
    
    //if(mName == "creature0_neuron14") std::cout << " 3: " << mBackupActivity;
    
    if( mBackupActivity < mMinActivity ) mBackupActivity = mMinActivity;
    else if( mBackupActivity > mMaxActivity ) mBackupActivity = mMaxActivity;
    
    //if(mName == "creature0_neuron14") std::cout << " 4: " << mBackupActivity;
    
    mBackupActivity -= mDecay;
    
    if( mBackupActivity < mMinActivity ) mBackupActivity = mMinActivity;
    else if( mBackupActivity > mMaxActivity ) mBackupActivity = mMaxActivity;
    
    //if(mName == "creature0_segment0_lengthMotorNeuron0") std::cout << " 5: " << mBackupActivity << "\n";
    
    //std::cout << "1: update neuron " << mName << " bAct " << mBackupActivity << " act " << mActivity << "\n";
	
    //if( mBackupActivity != mActivity && mMaxActivity > mMinActivity ) std::cout << mName << ",\n";
        
        //creature0 creature0_segment0_lengthMotorNeuron4 creature1 creature1_segment0_lengthMotorNeuron4
    
	//std::cout << "NeuralNode::update() end\n";
}

void
Neuron::refresh()
{
    //if( mActivity != mBackupActivity ) std::cout << "Neuron " << mName << "\n";
    
    mActivity = mBackupActivity;
}

void
Neuron::updateNew()
{
    if( mCurrentRefractoryPeriod > 0 ) mCurrentRefractoryPeriod -= 1;
    
    if( mCurrentRefractoryPeriod == 0 && mActivity < mFireThreshold )
    {
        int outputConnectionCount = mOutputConnections.size();
        for( int oI=0; oI<outputConnectionCount; ++oI )
        {
            mOutputConnections[oI]->queue( mActivity );
        }
        
        mBackupActivity -= mFireDecay;
        mCurrentRefractoryPeriod = mRefractoryPeriod;
    }
    
    //if(mName == "creature0_neuron14") std::cout << " 2: " << mBackupActivity;
    
    mBackupActivity += mGain;
    
    //if(mName == "creature0_neuron14") std::cout << " 3: " << mBackupActivity;
    
    if( mBackupActivity < mMinActivity ) mBackupActivity = mMinActivity;
    else if( mBackupActivity > mMaxActivity ) mBackupActivity = mMaxActivity;
    
    //if(mName == "creature0_neuron14") std::cout << " 4: " << mBackupActivity;
    
    mBackupActivity -= mDecay;
    
    if( mBackupActivity < mMinActivity ) mBackupActivity = mMinActivity;
    else if( mBackupActivity > mMaxActivity ) mBackupActivity = mMaxActivity;
    
    //if(mName == "creature0_segment0_lengthMotorNeuron0") std::cout << " 5: " << mBackupActivity << "\n";
    
    //std::cout << "1: update neuron " << mName << " bAct " << mBackupActivity << " act " << mActivity << "\n";
	
    //if( mBackupActivity != mActivity && mMaxActivity > mMinActivity ) std::cout << mName << ",\n";
    
    //creature0 creature0_segment0_lengthMotorNeuron4 creature1 creature1_segment0_lengthMotorNeuron4
    
	//std::cout << "NeuralNode::update() end\n";
}


Neuron::operator std::string() const
{
    std::string returnString = "Neuron\n";

    returnString += "id : " + std::to_string(mId) + "\n";
    returnString += "name : " + mName + "\n";
    returnString += "activity : " + std::to_string(mActivity) + "\n";
    returnString += "minActivity : " + std::to_string(mMinActivity) + "\n";
    returnString += "maxActivity : " + std::to_string(mMaxActivity) + "\n";
    returnString += "fireThreshold : " + std::to_string(mFireThreshold) + "\n";
    returnString += "fireDecay : " + std::to_string(mFireDecay) + "\n";
    returnString += "gain : " + std::to_string(mGain) + "\n";
    returnString += "decay : " + std::to_string(mDecay) + "\n";
    returnString += "refractoryPeriod : " + std::to_string(mRefractoryPeriod) + "\n";

    return returnString;
}

#pragma mark NeuralConnection Implementation

NeuralConnection::NeuralConnection()
: mNeuron1( NULL )
, mNeuron2( NULL )
, mActivityScale( 1.0 )
, mDelay( 0 )
{
    //std::cout << "create connection " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
}

NeuralConnection::NeuralConnection( Neuron* pNeuron1, Neuron* pNeuron2 )
: mNeuron1( pNeuron1 )
, mNeuron2( pNeuron2 )
, mActivityScale( 1.0 )
, mDelay( 0 )
{
    if (mNeuron1 != nullptr && mNeuron2 != nullptr) mName = mNeuron1->name() + "_" + mNeuron2->name();
    
    //std::cout << "create connection " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    NeuralSimulation::get().addConnection(this);
}

NeuralConnection::NeuralConnection( Neuron* pNeuron1, Neuron* pNeuron2, float pScale, unsigned int pDelay )
: mNeuron1( pNeuron1 )
, mNeuron2( pNeuron2 )
, mActivityScale( pScale )
, mDelay( pDelay )
{
    if (mNeuron1 != nullptr && mNeuron2 != nullptr) mName = mNeuron1->name() + "_" + mNeuron2->name();
    
    //std::cout << "create connection " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    NeuralSimulation::get().addConnection(this);
    
    //std::cout << "create connection " << mName << "\n";
}

NeuralConnection::~NeuralConnection()
{
    //std::cout << "delete connection " << mName << " " << this << "\n";
    //MemoryLeakChecker::get().removeAddress( (int)this, mName );
    
    NeuralSimulation::get().removeConnection(this);
    
	mSignalQueue.clear();
}

const std::string&
NeuralConnection::name() const
{
    return mName;
}

const Neuron*
NeuralConnection::neuron1() const
{
	return mNeuron1;
}

Neuron*
NeuralConnection::neuron1()
{
	return mNeuron1;
}

const Neuron*
NeuralConnection::neuron2() const
{
	return mNeuron2;
}

Neuron*
NeuralConnection::neuron2()
{
	return mNeuron2;
}

const std::vector< NeuralSignal >&
NeuralConnection::signalQueue() const
{
    return mSignalQueue;
}

float
NeuralConnection::scale() const
{
    return mActivityScale;
}

int
NeuralConnection::delay() const
{
    return mDelay;
}

void
NeuralConnection::setScale( float pScale )
{
    mActivityScale = pScale;
}

void
NeuralConnection::setDelay( int pDelay )
{
    mDelay = pDelay;
}

void
NeuralConnection::clearQueue()
{
    mSignalQueue.clear();
}

void
NeuralConnection::update()
{
	//std::cout << "NeuralConnection::update() begin\n";
	
	//std::cout << "connection neuron1 " << mNeuron1->name() << " neuron2 " << mNeuron2->name() << " delay " << mDelay << " activityScale " << mActivityScale << "\n";
	
	int signalCount = mSignalQueue.size();
    
	for( int sI=signalCount-1; sI >= 0; --sI )
	{
		NeuralSignal& signal = mSignalQueue[sI];
		signal.mDelay -= 1;
		
		//std::cout << "sI " << sI << " delay " << signal.mDelay << " value " << signal.mValue << "\n";
		
		if( signal.mDelay <= 0 )
		{
			mNeuron2->addActivity( signal.mValue * mActivityScale );
            
            // std::cout << "neuron " << mNeuron2->name() << " addActivity " << ( signal.mValue * mActivityScale ) << "\n";
            
            mSignalQueue.erase(mSignalQueue.begin() + sI);
		}
	}
	
	//std::cout << "NeuralConnection::update() end\n";
}

void
NeuralConnection::update( float pSignalValue )
{
    //std::cout << "NeuralConnection::update name" << name() << " delay " << mDelay << " activityScale " << mActivityScale << " signal " << pSignalValue << "\n";
    
    if( mActivityScale != 0.0 )
    {
        mSignalQueue.push_back( NeuralSignal( mDelay + 1, pSignalValue ) );
    }
	
	update();
}

void
NeuralConnection::queue(float pSignalValue )
{
    if( mActivityScale != 0.0 )
    {
        mSignalQueue.push_back( NeuralSignal( mDelay + 1, pSignalValue ) );
    }
}

NeuralConnection::operator std::string() const
{
    std::string returnString("NeuralConnection\n");

    returnString.append("name : " + mName + "\n");
    returnString.append("neuron1 : " + mNeuron1->name() + "\n");
    returnString.append("neuron2 : " + mNeuron2->name() + "\n");
    returnString.append("activityScale : " + std::to_string(mActivityScale) + "\n");
    returnString.append("delay : " + std::to_string(mDelay) + "\n");

    return returnString;
}

#pragma mark NeuralSimulation implementation

NeuralSimulation::NeuralSimulation()
{}

NeuralSimulation::~NeuralSimulation()
{}

void
NeuralSimulation::update()
{
    //std::cout << "NeuralSimulation::update() begin\n";
    
	Neuron* neuron;
	int neuronCount = mNeurons.size();
	
	//std::cout << "NeuralSimulation neuronCount " << neuronCount << "\n";
	
	for( int nI=0; nI<neuronCount; ++nI )
	{
		neuron = mNeurons[nI];
		neuron->update();
	}
    
    for( int nI=0; nI<neuronCount; ++nI )
	{
		neuron = mNeurons[nI];
		neuron->refresh();
	}
    
    //    // debug
    //    int connectionCount = mConnections.size();
    //    int totalSignalCount = 0;
    //    for(int cI=0; cI<connectionCount; ++cI) totalSignalCount += mConnections[cI]->signalQueue().size();
    //
    //    std::cout << "total signal count " << totalSignalCount << "\n";
    //    // debug
    
    //    // debug
    //    std::cout << "NeuralSimulation update\n";
    //    std::cout << "mNameNeuronMap " << mNameNeuronMap.size() << "\n";
    //    std::cout << "mNameConnectionMap " << mNameConnectionMap.size() << "\n";
    //    // debug done
    
    //std::cout << "NeuralSimulation::update() end\n";
}

void
NeuralSimulation::updateNew()
{
    //std::cout << "NeuralSimulation::update() begin\n";
    
	Neuron* neuron;
	int neuronCount = mNeurons.size();
    
	//std::cout << "NeuralSimulation neuronCount " << neuronCount << "\n";
	
	for( int nI=0; nI<neuronCount; ++nI )
	{
		neuron = mNeurons[nI];
		neuron->update();
	}
    
    for( int nI=0; nI<neuronCount; ++nI )
	{
		neuron = mNeurons[nI];
		neuron->refresh();
	}
    
    NeuralConnection* connection;
    int connectionCount = mConnections.size();
    
    for(int cI=0;  cI<connectionCount; ++cI)
    {
        connection = mConnections[cI];
        connection->update();
    }
    
    //    // debug
    //    int connectionCount = mConnections.size();
    //    int totalSignalCount = 0;
    //    for(int cI=0; cI<connectionCount; ++cI) totalSignalCount += mConnections[cI]->signalQueue().size();
    //
    //    std::cout << "total signal count " << totalSignalCount << "\n";
    //    // debug
    
    //    // debug
    //    std::cout << "NeuralSimulation update\n";
    //    std::cout << "mNameNeuronMap " << mNameNeuronMap.size() << "\n";
    //    std::cout << "mNameConnectionMap " << mNameConnectionMap.size() << "\n";
    //    // debug done
    
    //std::cout << "NeuralSimulation::update() end\n";
}


const std::vector< Neuron* >&
NeuralSimulation::neurons() const
{
    return mNeurons;
}

void NeuralSimulation::removeNeurons()
{
    int neuronCount = static_cast<int>(mNeurons.size());

    std::vector<Neuron*> neuronsToRemove;

    for (int nI = 0; nI < neuronCount; ++nI)
    {
        const std::string& name = mNeurons[nI]->name();

        if (name.compare(0, 8, "Skeleton") != 0 &&
            name.find("IMU") == std::string::npos)
        {
            neuronsToRemove.push_back(mNeurons[nI]);
        }

        //if (name.find("creature") != std::string::npos)
        //    neuronsToRemove.push_back(mNeurons[nI]);
    }

    int neuronsToRemoveCount = static_cast<int>(neuronsToRemove.size());

    for (int nI = 0; nI < neuronsToRemoveCount; ++nI)
    {
        //std::cout << "try to delete nI " << nI
        //          << " " << neuronsToRemove[nI]
        //          << " name " << neuronsToRemove[nI]->name() << "\n";

        delete neuronsToRemove[nI];
    }
}

void NeuralSimulation::removeIsolatedNeurons()
{
    //std::cout << "NeuralSimulation::removeIsolatedNeurons() begin\n";

    // gather connected neurons
    int neuronCount = static_cast<int>(mNeurons.size());
    std::vector<const Neuron*> connectedNeurons;

    /*!!
    // collect neurons that are directly associated with motors and sensors
    const std::vector<MotorNeuron*>& motorNeurons = BodySimulation::get().motorNeurons();
    const std::vector<SensorNeuron*>& sensorNeurons = BodySimulation::get().sensorNeurons();
    const Neuron* tmpNeuron;

    int motorCount = static_cast<int>(motorNeurons.size());
    for (int mI = 0; mI < motorCount; ++mI)
    {
        tmpNeuron = motorNeurons[mI]->neuron();

        if (std::find(connectedNeurons.begin(), connectedNeurons.end(), tmpNeuron) == connectedNeurons.end())
            connectedNeurons.push_back(tmpNeuron);
    }

    int sensorCount = static_cast<int>(sensorNeurons.size());
    for (int sI = 0; sI < sensorCount; ++sI)
    {
        tmpNeuron = sensorNeurons[sI]->neuron();

        if (std::find(connectedNeurons.begin(), connectedNeurons.end(), tmpNeuron) == connectedNeurons.end())
            connectedNeurons.push_back(tmpNeuron);
    }
    */

    // collect neurons that are indirectly associated with motors and sensors
    int connectionCount = static_cast<int>(mConnections.size());
    std::vector<const NeuralConnection*> unevaluatedConnections(connectionCount);
    for (int cI = 0; cI < connectionCount; ++cI)
        unevaluatedConnections[cI] = mConnections[cI];

    const NeuralConnection* tmpConnection;
    const Neuron* tmpConnectionNeuron1;
    const Neuron* tmpConnectionNeuron2;

    bool finished = false;

    while (finished == false)
    {
        finished = true;

        int unevaluatedConnectionCount = static_cast<int>(unevaluatedConnections.size());

        for (int cI = unevaluatedConnectionCount - 1; cI >= 0; --cI)
        {
            tmpConnection = unevaluatedConnections[cI];
            tmpConnectionNeuron1 = tmpConnection->neuron1();
            tmpConnectionNeuron2 = tmpConnection->neuron2();

            if (std::find(connectedNeurons.begin(), connectedNeurons.end(), tmpConnectionNeuron1) != connectedNeurons.end())
            {
                if (std::find(connectedNeurons.begin(), connectedNeurons.end(), tmpConnectionNeuron2) == connectedNeurons.end())
                {
                    connectedNeurons.push_back(tmpConnectionNeuron2);
                }

                unevaluatedConnections.erase(unevaluatedConnections.begin() + cI);
                finished = false;
            }
            else if (std::find(connectedNeurons.begin(), connectedNeurons.end(), tmpConnectionNeuron2) != connectedNeurons.end())
            {
                if (std::find(connectedNeurons.begin(), connectedNeurons.end(), tmpConnectionNeuron1) == connectedNeurons.end())
                {
                    connectedNeurons.push_back(tmpConnectionNeuron1);
                }

                unevaluatedConnections.erase(unevaluatedConnections.begin() + cI);
                finished = false;
            }
        }
    }

    std::vector<Neuron*> isolatedNeurons;

    for (int nI = 0; nI < neuronCount; ++nI)
    {
        if (std::find(connectedNeurons.begin(), connectedNeurons.end(), mNeurons[nI]) == connectedNeurons.end())
            isolatedNeurons.push_back(mNeurons[nI]);
    }

    int isolatedNeuronCount = static_cast<int>(isolatedNeurons.size());
    for (int nI = 0; nI < isolatedNeuronCount; ++nI)
        removeNeuron(isolatedNeurons[nI]);

    // gather connected neurons
    neuronCount = static_cast<int>(mNeurons.size());

    //std::cout << "NeuralSimulation::removeIsolatedNeurons() end\n";
}

Neuron*
NeuralSimulation::neuron( unsigned int pIndex )
{
    if( pIndex < mNeurons.size() ) return mNeurons[pIndex];
    return NULL;
}

Neuron*
NeuralSimulation::neuron( const std::string& pName )
{
    auto it = mNameNeuronMap.find(pName);
    if (it != mNameNeuronMap.end())
        return it->second;
    return nullptr;
}

std::vector<Neuron*>
NeuralSimulation::neurons( const std::string& pNamePattern )
{
    //std::cout << "NeuralSimulation::neurons( " << pNamePattern << " )\n";
    
    std::regex regExp(pNamePattern);
    
    std::vector<Neuron*> _neurons;
    
    int neuronCount = mNeurons.size();
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        //std::cout << "neuron " << nI << " name " << mNeurons[nI]->name() << " match " << (mNeurons[nI]->name().contains( regExp ) == true) << "\n";
        
        if (std::regex_search(mNeurons[nI]->name(), regExp))
            _neurons.push_back(mNeurons[nI]);
    }
    
    return _neurons;
}

NeuralConnection*
NeuralSimulation::connection(const std::string& pName)
{
    auto it = mNameConnectionMap.find(pName);
    if (it != mNameConnectionMap.end())
        return it->second;
    return nullptr;
}

NeuralConnection*
NeuralSimulation::connection(const std::string& pNeuron1Name, const std::string& pNeuron2Name)
{
    std::string pConnectionName = pNeuron1Name + "-" + pNeuron2Name;

    auto it = mNameConnectionMap.find(pConnectionName);
    if (it != mNameConnectionMap.end())
        return it->second;
    return nullptr;
}

std::vector<NeuralConnection*>
NeuralSimulation::connections(const std::string& pName1Pattern, const std::string& pName2Pattern)
{
    std::regex regExp1(pName1Pattern);
    std::regex regExp2(pName2Pattern);

    std::vector<NeuralConnection*> _connections;

    for (const auto& entry : mNameConnectionMap)
    {
        const std::string& key = entry.first;
        NeuralConnection* value = entry.second;

        if (std::regex_search(key, regExp1) &&
            std::regex_search(key, regExp2) &&
            std::find(_connections.begin(), _connections.end(), value) == _connections.end())
        {
            _connections.push_back(value);
        }
    }

    return _connections;
}

const std::vector<NeuralConnection*>&
NeuralSimulation::connections() const
{
    return mConnections;
}

void
NeuralSimulation::addNeuron(Neuron* pNeuron)
{
    //std::cout << "NeuralSimulation::addNeuron( NeuralNode* pNeuron ) begin\n";

    if (neuron(pNeuron->name()) != nullptr)
        return;

    //std::cout << "NeuralSimulation::addNeuron: " << pNeuron->name() << "\n";

    mNeurons.push_back(pNeuron);
    mNameNeuronMap.insert({ pNeuron->name(), pNeuron });

    //std::cout << "NeuralSimulation::addNeuron( NeuralNode* pNeuron ) end\n";
}

void
NeuralSimulation::removeNeuron(Neuron* pNeuron)
{
    //std::cout << "remove neuron " << pNeuron->name() << "\n";

    //!BodySimulation::get().removeNeuron(pNeuron);

    auto neuronIt = std::find(mNeurons.begin(), mNeurons.end(), pNeuron);
    if (neuronIt != mNeurons.end())
        mNeurons.erase(neuronIt);

    auto mapIt = mNameNeuronMap.find(pNeuron->name());
    if (mapIt != mNameNeuronMap.end())
        mNameNeuronMap.erase(mapIt);
}

void
NeuralSimulation::addConnection(NeuralConnection* pConnection)
{
    //std::cout << "NeuralSimulation::addConnection( NeuralConnection* pConnection ) begin\n";

    const std::string& connectionName = pConnection->name();

    if (!connectionName.empty() &&
        mNameConnectionMap.find(connectionName) == mNameConnectionMap.end())
    {
        mConnections.push_back(pConnection);
        mNameConnectionMap.insert({ connectionName, pConnection });
    }

    //std::cout << "NeuralSimulation::addConnection( NeuralConnection* pConnection ) end\n";
}

void
NeuralSimulation::removeConnection(NeuralConnection* pConnection)
{
    //std::cout << "NeuralSimulation::removeConnection( NeuralConnection* pConnection ) begin\n";

    auto connectionIt = std::find(mConnections.begin(), mConnections.end(), pConnection);
    if (connectionIt != mConnections.end())
        mConnections.erase(connectionIt);

    const std::string& connectionName = pConnection->name();

    if (!connectionName.empty())
    {
        auto mapIt = mNameConnectionMap.find(connectionName);
        if (mapIt != mNameConnectionMap.end())
            mNameConnectionMap.erase(mapIt);
    }

    //std::cout << "NeuralSimulation::removeConnection( NeuralConnection* pConnection ) end\n";
}