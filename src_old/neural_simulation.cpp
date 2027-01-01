/** \file neural_simulation.cpp
 */

#include "neural_simulation.h"
#include "body_simulation.h"
#include "iso_com_manager.h"
#include "memory_leak_checker.h"
#include "iso_com_manager.h"

using namespace iso;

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
, mName( base::String( "neuron%1" ).arg(mId) )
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
    //std::cout << "create neuron " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::Neuron( float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod )
: mId( sId )
, mName( base::String( "neuron%1" ).arg(mId) )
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
    //std::cout << "create neuron " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::Neuron( const base::String& pName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod )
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
    //std::cout << "create neuron " << mName.toStdString() << " " << this << "\n";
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
    //std::cout << "create neuron " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
	sId++;
    
    NeuralSimulation::get().addNeuron(this);
}

Neuron::~Neuron()
{
    //std::cout << "delete neuron " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().removeAddress( (int)this, mName );
    
    NeuralSimulation::get().removeNeuron(this);
    ComManager::get().deregisterNeuron(mName);
	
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

const base::String&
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

QVector< NeuralConnection* >&
Neuron::inputConnections()
{
    return mInputConnections;
}

QVector< NeuralConnection* >&
Neuron::outputConnections()
{
    return mOutputConnections;
}

const QVector< NeuralConnection* >&
Neuron::inputConnections() const
{
    return mInputConnections;
}

const QVector< NeuralConnection* >&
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
    int inputConnectionIndex = mInputConnections.indexOf( pConnection );
    if( inputConnectionIndex >= 0 ) mInputConnections.remove(inputConnectionIndex);
}

void
Neuron::removeOutputConnection( NeuralConnection* pConnection )
{
    int ouputConnectionIndex = mOutputConnections.indexOf( pConnection );
    if( ouputConnectionIndex >= 0 ) mOutputConnections.remove(ouputConnectionIndex);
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
	
	mOutputConnections.append( connection );
	
	pNeuron->mInputConnections.append( connection );
    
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
        
        //std::cout << "update connection " << connection->name().toStdString() << " scale " << connection->scale() << " delay " << connection->delay() << "\n";
        
        return NULL;
    }
	
	connection = new NeuralConnection( this, pNeuron, pScale, pDelay );
    
    //std::cout << "create connection " << connection->name().toStdString() << " scale " << connection->scale() << " delay " << connection->delay() << "\n";
	
	mOutputConnections.append( connection );
	
	pNeuron->mInputConnections.append( connection );
    
    return connection;
}

void
Neuron::disconnect( Neuron* pNeuron )
{
	NeuralConnection* connection = outputConnection( pNeuron );
	
	if( connection == NULL ) return;
    
    //std::cout << "remove connection " << connection->name().toStdString() << "\n";
	
	mOutputConnections.remove( mOutputConnections.indexOf( connection ) );
	
	pNeuron->mInputConnections.remove( pNeuron->mInputConnections.indexOf( connection ) );
	
	delete connection;
}

void
Neuron::setActivity( float pActivity )
{
    //if( mName.startsWith("Skeleton") == false ) std::cout << "neuron " << mName.toStdString() << " set activity " << pActivity << "\n";
    
    mBackupActivity = pActivity;
    
    //mActivity = 0.0;
}

void
Neuron::addActivity( float pActivity )
{
    //    std::cout << "neuron " << mName.toStdString() << " add activity " << pActivity << "\n";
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
    //std::cout << "node " << mName.toStdString() << " input count " << mInputConnections.size() << " output count " << mOutputConnections.size() << "\n";
    
    //if(mName == "creature0_segment0_lengthMotorNeuron0") std::cout << "1: update neuron " << mName.toStdString() << " bActivity " << mBackupActivity << " activity " << mActivity << " threshold " << mFireThreshold << " fireDecay " << mFireDecay << " decay " << mDecay << " refPeriod " << mRefractoryPeriod << " curRefPeriod " << mCurrentRefractoryPeriod << "\n";
    
    //if(mName == "creature0_neuron14") std::cout << "update neuron " << mName.toStdString() << " min " << mMinActivity << " max " << mMaxActivity <<  " 1: " << mBackupActivity;
    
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
    
    //std::cout << "1: update neuron " << mName.toStdString() << " bAct " << mBackupActivity << " act " << mActivity << "\n";
	
    //if( mBackupActivity != mActivity && mMaxActivity > mMinActivity ) std::cout << mName.toStdString() << ",\n";
        
        //creature0 creature0_segment0_lengthMotorNeuron4 creature1 creature1_segment0_lengthMotorNeuron4
    
	//std::cout << "NeuralNode::update() end\n";
}

void
Neuron::refresh()
{
    //if( mActivity != mBackupActivity ) std::cout << "Neuron " << mName.toStdString() << "\n";
    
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
    
    //std::cout << "1: update neuron " << mName.toStdString() << " bAct " << mBackupActivity << " act " << mActivity << "\n";
	
    //if( mBackupActivity != mActivity && mMaxActivity > mMinActivity ) std::cout << mName.toStdString() << ",\n";
    
    //creature0 creature0_segment0_lengthMotorNeuron4 creature1 creature1_segment0_lengthMotorNeuron4
    
	//std::cout << "NeuralNode::update() end\n";
}


Neuron::operator base::String() const
{
    base::String returnString("Neuron\n");
    
    returnString.append( base::String("id : %1\n").arg(mId) );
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

#pragma mark NeuralConnection Implementation

NeuralConnection::NeuralConnection()
: mNeuron1( NULL )
, mNeuron2( NULL )
, mActivityScale( 1.0 )
, mDelay( 0 )
{
    //std::cout << "create connection " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
}

NeuralConnection::NeuralConnection( Neuron* pNeuron1, Neuron* pNeuron2 )
: mNeuron1( pNeuron1 )
, mNeuron2( pNeuron2 )
, mActivityScale( 1.0 )
, mDelay( 0 )
{
    if( mNeuron1 != NULL && mNeuron2 != NULL ) mName = base::String("%1_%2").arg( mNeuron1->name() ).arg( mNeuron2->name() );
    
    //std::cout << "create connection " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    NeuralSimulation::get().addConnection(this);
}

NeuralConnection::NeuralConnection( Neuron* pNeuron1, Neuron* pNeuron2, float pScale, unsigned int pDelay )
: mNeuron1( pNeuron1 )
, mNeuron2( pNeuron2 )
, mActivityScale( pScale )
, mDelay( pDelay )
{
    if( mNeuron1 != NULL && mNeuron2 != NULL ) mName = base::String("%1_%2").arg( mNeuron1->name() ).arg( mNeuron2->name() );
    
    //std::cout << "create connection " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    NeuralSimulation::get().addConnection(this);
    
    //std::cout << "create connection " << mName.toStdString() << "\n";
}

NeuralConnection::~NeuralConnection()
{
    //std::cout << "delete connection " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().removeAddress( (int)this, mName );
    
    NeuralSimulation::get().removeConnection(this);
    
	mSignalQueue.clear();
}

const base::String&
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

const QVector< NeuralSignal >&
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
	
	//std::cout << "connection neuron1 " << mNeuron1->name().toStdString() << " neuron2 " << mNeuron2->name().toStdString() << " delay " << mDelay << " activityScale " << mActivityScale << "\n";
	
	int signalCount = mSignalQueue.size();
    
	for( int sI=signalCount-1; sI >= 0; --sI )
	{
		NeuralSignal& signal = mSignalQueue[sI];
		signal.mDelay -= 1;
		
		//std::cout << "sI " << sI << " delay " << signal.mDelay << " value " << signal.mValue << "\n";
		
		if( signal.mDelay <= 0 )
		{
			mNeuron2->addActivity( signal.mValue * mActivityScale );
            
            // std::cout << "neuron " << mNeuron2->name().toStdString() << " addActivity " << ( signal.mValue * mActivityScale ) << "\n";
            
			mSignalQueue.remove( sI );
		}
	}
	
	//std::cout << "NeuralConnection::update() end\n";
}

void
NeuralConnection::update( float pSignalValue )
{
    //std::cout << "NeuralConnection::update name" << name().toStdString() << " delay " << mDelay << " activityScale " << mActivityScale << " signal " << pSignalValue << "\n";
    
    if( mActivityScale != 0.0 )
    {
        mSignalQueue.append( NeuralSignal( mDelay + 1, pSignalValue ) );
    }
	
	update();
}

void
NeuralConnection::queue(float pSignalValue )
{
    if( mActivityScale != 0.0 )
    {
        mSignalQueue.append( NeuralSignal( mDelay + 1, pSignalValue ) );
    }
}

NeuralConnection::operator base::String() const
{
    base::String returnString("NeuralConnection\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron1 : %1\n").arg(mNeuron1->name()) );
    returnString.append( base::String("neuron2 : %1\n").arg(mNeuron2->name()) );
    returnString.append( base::String("activityScale : %1\n").arg(mActivityScale) );
    returnString.append( base::String("delay : %1\n").arg(mDelay) );
    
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


const QVector< Neuron* >&
NeuralSimulation::neurons() const
{
    return mNeurons;
}

void
NeuralSimulation::removeNeurons()
{
    int neuronCount = mNeurons.size();
    
    QVector<Neuron*> neuronsToRemove;
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        if( mNeurons[nI]->name().startsWith( "Skeleton") == false && mNeurons[nI]->name().contains( "IMU") == false ) neuronsToRemove.append( mNeurons[nI] );
        //if( mNeurons[nI]->name().contains( "creature") == true) neuronsToRemove.append( mNeurons[nI] );
    }
    
    int neuronsToRemoveCount = neuronsToRemove.size();
    
    for(int nI=0; nI<neuronsToRemoveCount; ++nI)
    {
        //std::cout << "try to delete nI " << nI << " " << neuronsToRemove[nI] << " name " << neuronsToRemove[nI]->name().toStdString() << "\n";
        
        delete neuronsToRemove[nI];
    }
}

void
NeuralSimulation::removeIsolatedNeurons()
{
    //    std::cout << "NeuralSimulation::removeIsolatedNeurons() begin\n";
    
    // gather connected neurons
    int neuronCount = mNeurons.size();
    QVector< const Neuron* > connectedNeurons;
    
    //    // debug
    //    std::cout << "all neurons:\n";
    //    for(int nI=0; nI<neuronCount; ++nI)
    //    {
    //        std::cout << nI << " " << mNeurons[nI]->id() << "\n";
    //    }
    //    // debug done
    
    // collect neurons that are directly associated with motors and sensors
    const QVector< MotorNeuron* >& motorNeurons = BodySimulation::get().motorNeurons();
    const QVector< SensorNeuron* >& sensorNeurons = BodySimulation::get().sensorNeurons();
    const Neuron* tmpNeuron;
    
    int motorCount = motorNeurons.size();
    for(int mI=0; mI<motorCount; ++mI)
    {
        tmpNeuron = motorNeurons[mI]->neuron();
        
        if( connectedNeurons.contains( tmpNeuron ) == false ) connectedNeurons.append( tmpNeuron );
    }
    
    int sensorCount = sensorNeurons.size();
    for(int sI=0; sI<sensorCount; ++sI)
    {
        tmpNeuron = sensorNeurons[sI]->neuron();
        
        if( connectedNeurons.contains( tmpNeuron ) == false ) connectedNeurons.append( tmpNeuron );
    }
    
    // collect neurons that are indirectly associated with motors and sensors
    int connectionCount = mConnections.size();
    QVector< const NeuralConnection* > unevaluatedConnections( connectionCount );
    for(int cI=0; cI<connectionCount; ++cI) unevaluatedConnections[cI] = mConnections[cI];
    
    const NeuralConnection* tmpConnection;
    const Neuron* tmpConnectionNeuron1;
    const Neuron* tmpConnectionNeuron2;
    
    bool finished;
    
    while( finished == false )
    {
        finished = true;
        
        int unevaluatedConnectionCount = unevaluatedConnections.size();
        
        for(int cI=unevaluatedConnectionCount -1; cI>=0; --cI)
        {
            tmpConnection = unevaluatedConnections[cI];
            tmpConnectionNeuron1 = tmpConnection->neuron1();
            tmpConnectionNeuron2 = tmpConnection->neuron2();
            
            if( connectedNeurons.contains( tmpConnectionNeuron1 ) )
            {
                if( connectedNeurons.contains(tmpConnectionNeuron2) == false )
                {
                    connectedNeurons.append( tmpConnectionNeuron2 );
                }
                
                unevaluatedConnections.remove( unevaluatedConnections.indexOf(tmpConnection) );
                
                finished = false;
            }
            else if( connectedNeurons.contains( tmpConnectionNeuron2 ) )
            {
                if( connectedNeurons.contains(tmpConnectionNeuron1) == false )
                {
                    connectedNeurons.append( tmpConnectionNeuron1 );
                }
                
                unevaluatedConnections.remove( unevaluatedConnections.indexOf(tmpConnection) );
                
                finished = false;
            }
        }
    }
    
    //    // debug
    //    std::cout << "connected neurons:\n";
    //    for(int nI=0; nI<connectedNeurons.size(); ++nI)
    //    {
    //        std::cout << nI << " " << connectedNeurons[nI]->id() << "\n";
    //    }
    //    // debug done
    
    QVector< Neuron* > isolatedNeurons;
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        if( connectedNeurons.contains( mNeurons[nI] ) == false ) isolatedNeurons.append( mNeurons[nI] );
    }
    
    //    // debug
    //    std::cout << "isolated neurons:\n";
    //    for(int nI=0; nI<isolatedNeurons.size(); ++nI)
    //    {
    //        std::cout << nI << " " << isolatedNeurons[nI]->id() << "\n";
    //    }
    //    // debug done
    
    int isolatedNeuronCount = isolatedNeurons.size();
    for(int nI=0; nI<isolatedNeuronCount; ++nI) removeNeuron( isolatedNeurons[nI] );
    
    
    // gather connected neurons
    neuronCount = mNeurons.size();
    
    //    // debug
    //    std::cout << "all neurons:\n";
    //    for(int nI=0; nI<neuronCount; ++nI)
    //    {
    //        std::cout << nI << " " << mNeurons[nI]->id() << "\n";
    //    }
    //    // debug done
    
    //    std::cout << "NeuralSimulation::removeIsolatedNeurons() end\n";
}

Neuron*
NeuralSimulation::neuron( unsigned int pIndex )
{
    if( pIndex < mNeurons.size() ) return mNeurons[pIndex];
    return NULL;
}

Neuron*
NeuralSimulation::neuron( const base::String& pName )
{
    if( mNameNeuronMap.contains(pName) ) return mNameNeuronMap.value(pName);
    return NULL;
}

QVector<Neuron*>
NeuralSimulation::neurons( const base::String& pNamePattern )
{
    //std::cout << "NeuralSimulation::neurons( " << pNamePattern.toStdString() << " )\n";
    
    QRegExp regExp(pNamePattern);
    
    QVector< Neuron* > _neurons;
    
    int neuronCount = mNeurons.size();
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        //std::cout << "neuron " << nI << " name " << mNeurons[nI]->name().toStdString() << " match " << (mNeurons[nI]->name().contains( regExp ) == true) << "\n";
        
        if( mNeurons[nI]->name().contains( regExp ) == true ) _neurons.append( mNeurons[nI] );
    }
    
    return _neurons;
}

NeuralConnection*
NeuralSimulation::connection( const base::String& pName )
{
    if( mNameConnectionMap.contains(pName) ) return mNameConnectionMap.value(pName);
    return NULL;
}

NeuralConnection*
NeuralSimulation::connection( const base::String& pNeuron1Name, const base::String& pNeuron2Name )
{
    base::String pConnectionName = base::String("%1-%2").arg(pNeuron1Name).arg(pNeuron2Name);
    
    if( mNameConnectionMap.contains(pConnectionName) ) return mNameConnectionMap.value(pConnectionName);
    return NULL;
}

QVector<NeuralConnection*>
NeuralSimulation::connections( const base::String& pName1Pattern, const base::String& pName2Pattern )
{
    QRegExp regExp1(pName1Pattern);
    QRegExp regExp2(pName2Pattern);
    
    QVector< NeuralConnection* > _connections;
    
    QHashIterator<base::String, NeuralConnection*> connectionIter(mNameConnectionMap);
    
    while (connectionIter.hasNext()) {
        connectionIter.next();
        
        if( connectionIter.key().contains( regExp1 )== true && connectionIter.key().contains( regExp2 ) == true && _connections.contains( connectionIter.value() ) == false ) _connections.append( connectionIter.value() );
    }
    
    return _connections;
}

const QVector< NeuralConnection* >&
NeuralSimulation::connections() const
{
    return mConnections;
}

void
NeuralSimulation::addNeuron( Neuron* pNeuron )
{
    //std::cout << "NeuralSimulation::addNeuron( NeuralNode* pNeuron ) begin\n";
    
    if( ( neuron( pNeuron->name() ) != NULL ) ) return;
    
    //std::cout << "NeuralSimulation::addNeuron: " << pNeuron->name().toStdString() << "\n";
    
    mNeurons.append( pNeuron );
    mNameNeuronMap.insert(pNeuron->name(), pNeuron);
    
    //std::cout << "NeuralSimulation::addNeuron( NeuralNode* pNeuron ) end\n";
}

void
NeuralSimulation::removeNeuron( Neuron* pNeuron )
{
    //std::cout << "remove neuron " << pNeuron->name().toStdString() << "\n";
    
    BodySimulation::get().removeNeuron( pNeuron );
    
    int neuronIndex = mNeurons.indexOf(pNeuron);
    
    if(neuronIndex >= 0) mNeurons.remove(neuronIndex);
    
    if( mNameNeuronMap.contains( pNeuron->name() ) ) mNameNeuronMap.remove( pNeuron->name() );
}

void
NeuralSimulation::addConnection( NeuralConnection* pConnection )
{
    //std::cout << "NeuralSimulation::addConnection( NeuralConnection* pConnection ) begin\n";
    
    const base::String& connectionName = pConnection->name();
    
    if( connectionName.isEmpty() == false && mNameConnectionMap.contains(connectionName) == false )
    {
        mConnections.append(pConnection);
        mNameConnectionMap.insert(connectionName, pConnection);
    }
    
    //std::cout << "NeuralSimulation::addConnection( NeuralConnection* pConnection ) end\n";
}

void
NeuralSimulation::removeConnection( NeuralConnection* pConnection )
{
    //std::cout << "NeuralSimulation::removeConnection( NeuralConnection* pConnection ) begin\n";
    
    int connectionIndex = mConnections.indexOf(pConnection);
    
    if(connectionIndex >= 0) mConnections.remove(connectionIndex);
    
    const base::String& connectionName = pConnection->name();
    
    if( connectionName.isEmpty() == false && mNameConnectionMap.contains(connectionName) == true ) mNameConnectionMap.remove(connectionName );
    
    //std::cout << "NeuralSimulation::removeConnection( NeuralConnection* pConnection ) end\n";
}
