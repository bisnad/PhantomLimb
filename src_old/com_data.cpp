/** \file com_data.cpp
*/

#include "com_data.h"
#include "body_simulation.h"
#include "neural_simulation.h"
#include "deregister_body_segment_event.h"
#include "deregister_neuron_event.h"
#include "boundary.h"

using namespace iso;

#pragma mark ComData implementation

ComData::ComData()
: mSendLock(false)
{}

ComData::~ComData()
{}

void
ComData::registerSegment( const base::String& pSegmentName )
{
    if( mSegmentData.contains( pSegmentName ) ) return;
    
    BodySimulation& bodySim = BodySimulation::get();
    BodySegment* bodySegment = bodySim.bodySegment(pSegmentName);
    if( bodySegment == NULL ) return;
    
    mSegmentData.insert( pSegmentName, new SegmentData(pSegmentName) );
}

void
ComData::deregisterSegment( const base::String& pSegmentName )
{
    if( mSegmentData.contains( pSegmentName ) )
    {
        SegmentData* segmentData = mSegmentData.value( pSegmentName );
        mSegmentData.remove( pSegmentName );
        delete segmentData;
    }
}

void
ComData::registerNeuron( const base::String& pNeuronName )
{
    if( mNeuronData.contains( pNeuronName ) ) return;
    
    NeuralSimulation& neuralSim = NeuralSimulation::get();
    Neuron* neuron = neuralSim.neuron(pNeuronName);
    if(neuron == NULL) return;
    
    mNeuronData.insert( pNeuronName, new NeuronData( pNeuronName ) );
}

void
ComData::deregisterNeuron( const base::String& pNeuronName )
{
    if( mNeuronData.contains( pNeuronName ) )
    {
        NeuronData* neuronData = mNeuronData.value( pNeuronName );
        mNeuronData.remove( pNeuronName );
        delete neuronData;
    }
}

bool
ComData::checkCollisionRegistration( const base::String& pSegmentName, const base::String& pBoundaryName )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mCollisionRegistration.contains( sbString ) ) return true;
    return false;
}

void
ComData::registerCollisions( const base::String& pSegmentName, const base::String& pBoundaryName )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mCollisionRegistration.contains(sbString) == false ) mCollisionRegistration.append(sbString);
}

void
ComData::deregisterCollisions( const base::String& pSegmentName, const base::String& pBoundaryName )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mCollisionRegistration.contains(sbString) ) mCollisionRegistration.remove( mCollisionRegistration.indexOf(sbString) );
}

void
ComData::registerCollision( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pCollisionPosition )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mCollisionRegistration.contains(sbString) )
    {
        int collisionCount = mCollisionData.size();
        CollisionData* collisionData;
        
        for(int cI=0; cI<collisionCount; ++cI)
        {
            collisionData = mCollisionData[cI];
            
            if( collisionData->mMassPointIndex == pMassPointIndex && collisionData->mSegmentName == pSegmentName && collisionData->mBoundaryName == pBoundaryName ) return;
        }
        
        mCollisionData.append( new CollisionData(pSegmentName, pMassPointIndex, pBoundaryName, pCollisionPosition) );
    }
}

bool
ComData::checkRepulsionRegistration( const base::String& pSegmentName, const base::String& pBoundaryName )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mRepulsionRegistration.contains( sbString ) ) return true;
    return false;
}

void
ComData::registerRepulsions( const base::String& pSegmentName, const base::String& pBoundaryName )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mRepulsionRegistration.contains(sbString) == false ) mRepulsionRegistration.append(sbString);
}

void
ComData::deregisterRepulsions( const base::String& pSegmentName, const base::String& pBoundaryName )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mRepulsionRegistration.contains(sbString) ) mRepulsionRegistration.remove( mRepulsionRegistration.indexOf(sbString) );
}

void
ComData::registerRepulsion( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pRepulsionPosition, const vis2::Vector3f& pRepulsionForce )
{
    base::String sbString = base::String("%1_%2").arg(pSegmentName).arg(pBoundaryName);
    
    if( mRepulsionRegistration.contains(sbString) )
    {
        int repulsionCount = mRepulsionData.size();
        RepulsionData* repulsionData;
        
        for(int rI=0; rI<repulsionCount; ++rI)
        {
            repulsionData = mRepulsionData[rI];
            
            if( repulsionData->mMassPointIndex == pMassPointIndex && repulsionData->mSegmentName == pSegmentName && repulsionData->mBoundaryName == pBoundaryName ) return;
        }
        
        mRepulsionData.append( new RepulsionData(pSegmentName, pMassPointIndex, pBoundaryName, pRepulsionPosition, pRepulsionForce) );
    }
}

void
ComData::addBoundaryAssignment( const base::String& pBodySegmentName, const base::String& pBoundaryName )
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        if( segData->mBodySegmentName == pBodySegmentName && segData->mBoundaryName.isEmpty() == true )
        {
            segData->mBoundaryName = pBoundaryName;
            segData->mBoundaryChanged = true;
        }
    }
}

void
ComData::addBoundaryAssignments( const base::String& pBoundaryName )
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        if( segData->mBoundaryName.isEmpty() == true )
        {
            segData->mBoundaryName = pBoundaryName;
            segData->mBoundaryChanged = true;
        }
    }
}

void
ComData::updateBoundaryShape( const base::String& pBoundaryName )
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        if( segData->mBoundaryName == pBoundaryName ) segData->mBoundaryChanged = true;
    }
}

void
ComData::removeBoundaryAssignment( const base::String& pBodySegmentName, const base::String& pBoundaryName )
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        if( segData->mBodySegmentName == pBodySegmentName && segData->mBoundaryName ==  pBoundaryName )
        {
            segData->mBoundaryName = "";
            segData->mBoundaryChanged = true;
        }
    }
}

void
ComData::removeBoundaryAssignment( const base::String& pBodySegmentName )
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        if( segData->mBodySegmentName == pBodySegmentName && segData->mBoundaryName.isEmpty() == false )
        {
            segData->mBoundaryName = "";
            segData->mBoundaryChanged = true;
        }
    }
}

void
ComData::removeBoundaryAssignments( const base::String& pBoundaryName )
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        if( segData->mBoundaryName == pBoundaryName )
        {
            segData->mBoundaryName = "";
            segData->mBoundaryChanged = true;
        }
    }
}

void
ComData::removeBoundaryAssignments()
{
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        SegmentData* segData = segIter.value();
        
        segData->mBoundaryName = "";
        segData->mBoundaryChanged = true;
    }
}

void
ComData::sendOSCMessage( com::Sender* pSender )
{
    if( mSendLock == true ) return;
    mSendLock = true;
    
    //std::cout << "ComData::sendOSCMessage( com::Sender* pSender ) begin\n";
    
    QHashIterator<base::String, SegmentData*> segIter(mSegmentData);
    while (segIter.hasNext())
    {
        segIter.next();
        
        segIter.value()->sendOSCMessage( pSender );
    }
    
    QHashIterator<base::String, NeuronData*> neuronIter(mNeuronData);
    while (neuronIter.hasNext())
    {
        neuronIter.next();
        
        neuronIter.value()->sendOSCMessage( pSender );
    }
    
    //std::cout << "collisionCount " << mCollisionData.size() << " repulsionCount " << mRepulsionData.size() << "\n";
    
    int collisionCount = mCollisionData.size();
    for(int cI=0; cI<collisionCount; ++cI)
    {
        mCollisionData[cI]->sendOSCMessage(pSender);
        delete mCollisionData[cI];
    }
    mCollisionData.clear();
    
    int repulsionCount = mRepulsionData.size();
    
    for(int rI=0; rI<repulsionCount; ++rI)
    {
        //std::cout << "rI " << rI << " segment " << mRepulsionData[rI]->mSegmentName.toStdString() << " mass " << mRepulsionData[rI]->mMassPointIndex << " boundary " << mRepulsionData[rI]->mBoundaryName.toStdString() << "\n";
        
        mRepulsionData[rI]->sendOSCMessage(pSender);
        delete mRepulsionData[rI];
    }
    mRepulsionData.clear();
    
    //std::cout << "ComData::sendOSCMessage( com::Sender* pSender ) end\n";
    
    mSendLock = false;
}

#pragma mark SegmentData implementation

//SegmentData::SegmentData(BodySegment* pBodySegment)
//: mBodySegment( pBodySegment )
//{}

SegmentData::SegmentData(const base::String& pSegmentName )
: mBodySegmentName( pSegmentName )
, mNormalize(true)
, mBoundaryName("")
, mBoundaryChanged(true)
, mBoundaryMinPos(0.0, 0.0)
, mBoundaryMaxPos(1.0, 1.0)
{}


SegmentData::~SegmentData()
{}

void
SegmentData::sendOSCMessage(com::Sender* pSender)
{
    //std::cout << "SegmentData::sendOSCMessage" << mBodySegmentName.toStdString() << " begin\n";
    
    if( mNormalize == true && mBoundaryChanged == true ) checkBoundaryLimits();
    
    try
    {
        BodySimulation& bodySim = BodySimulation::get();
        BodySegment* bodySegment = bodySim.bodySegment( mBodySegmentName );
        if( bodySegment == NULL )
        {
            bodySim.event().addEvent( new DeregisterBodySegmentEvent( mBodySegmentName ) );
            return;
        }
        
        com::Message message;
        base::String messageAddr = base::String("/%1").arg( mBodySegmentName );
        message.addValues( messageAddr.size(), messageAddr.toStdString().c_str() );

        const QVector< DirSpring3D* > springs = bodySegment->springs();
        int springCount = springs.size();
        
        //std::cout << "segment normalise " << mNormalize << "\n";
        
        if( mNormalize == true && mBoundaryName.isEmpty() == false )
        {
            //std::cout << "normalise segment " << mBodySegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << " minPos " << mBoundaryMinPos << " maxPos " << mBoundaryMaxPos << "\n";
            
            vis2::Vector3f normPos;
            vis2::Vector2f mNormScale;
            for(int d=0; d<2; ++d)
            {
                mNormScale.m[d] = 1.0 / ( mBoundaryMaxPos.m[d] - mBoundaryMinPos.m[d] );
            }
            
            for(int sI=0; sI<springCount; ++sI)
            {
                normPos = springs[sI]->massPoint1()->position();
                
                //std::cout << "seq " << mBodySegmentName.toStdString() << "sI " << sI << " pos " << normPos;
                
                for(int d=0; d<2; ++d)
                {
                    normPos.m[d] = (normPos.m[d] - mBoundaryMinPos.m[d]) * mNormScale.m[d];
                    if( normPos.m[d] < 0.0 ) normPos.m[d] = 0.0;
                    else if( normPos.m[d] > 1.0 ) normPos.m[d] = 1.0;
                }
                
                //std::cout << " normPos " << normPos << "\n";
                
                message.addValues( 3, normPos.m );
            }
                 
            normPos = springs[springCount-1]->massPoint2()->position();
            
            for(int d=0; d<2; ++d)
            {
                normPos.m[d] = (normPos.m[d] - mBoundaryMinPos.m[d]) * mNormScale.m[d];
                if( normPos.m[d] < 0.0 ) normPos.m[d] = 0.0;
                else if( normPos.m[d] > 1.0 ) normPos.m[d] = 1.0;
            }
            
            message.addValues( 3, normPos.m );
        }
        else
        {
            for(int sI=0; sI<springCount; ++sI)
            {
                message.addValues( 3, springs[sI]->massPoint1()->position().m );
            }
            
            message.addValues( 3, springs[springCount-1]->massPoint2()->position().m );
        }
        //std::cout << "springCount " << springCount << "\n";
        
        pSender->queue(message);
    }
    catch(com::ComException& e)
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "SegmentData::sendOSCMessage(com::Sender* pSender) end\n";
}

void
SegmentData::checkBoundaryLimits()
{
    mBoundaryChanged = false;
    
    if( mBoundaryName.isEmpty() == true ) return;
    
    BodySimulation& bodySim = BodySimulation::get();
    
    const Boundary* bnd = bodySim.boundary(mBoundaryName);
    
    if( bnd == NULL )
    {
        mBoundaryName = "";
        return;
    }
    
    const vis2::PolyLine& collisionContour = bnd->collisionContour();

    const QVector< vis2::Vector3f >& collisionVertices = collisionContour.vertices();
    int vertexCount = collisionVertices.size();
    
    mBoundaryMinPos = vis2::Vector3f( FLT_MAX, FLT_MAX, FLT_MAX );
    mBoundaryMaxPos = vis2::Vector3f( FLT_MIN, FLT_MIN, FLT_MIN );
    
    for(int vI=0; vI<vertexCount; ++vI)
    {
        const vis2::Vector3f collisionVertex = collisionVertices[vI];
        
        for(int d=0; d<3; ++d)
        {
            if( mBoundaryMinPos.m[d] > collisionVertex.m[d] ) mBoundaryMinPos.m[d] = collisionVertex.m[d];
            if( mBoundaryMaxPos.m[d] < collisionVertex.m[d] ) mBoundaryMaxPos.m[d] = collisionVertex.m[d];
        }
    }
    
    for(int d=0; d<3; ++d)
    {
        if( mBoundaryMinPos.m[d] == mBoundaryMaxPos.m[d]) mBoundaryMaxPos.m[d] = mBoundaryMinPos.m[d] + 0.01;
    }
    
    //std::cout << "boundary min pos " << mBoundaryMinPos << " max pos " << mBoundaryMinPos << "\n";
}


#pragma mark NeuronData definition

NeuronData::NeuronData(const base::String& pNeuronName)
: mNeuronName( pNeuronName )
{}

//NeuronData::NeuronData(Neuron* pNeuron)
//: mNeuron( pNeuron )
//{}

NeuronData::~NeuronData()
{}

void
NeuronData::sendOSCMessage(com::Sender* pSender)
{
    //std::cout << "NeuronData::sendOSCMessage(com::Sender* pSender) begin\n";
    
    try
    {
        NeuralSimulation& neuralSim = NeuralSimulation::get();
        Neuron* neuron = neuralSim.neuron(mNeuronName);
        if( neuron == NULL )
        {
            BodySimulation& bodySim = BodySimulation::get();
            bodySim.event().addEvent( new DeregisterNeuronEvent( mNeuronName ) );
            return;
        }
        
        //std::cout << "neuron " << neuron->name().toStdString() << "\n";
        
        com::Message message;
        base::String messageAddr = base::String("/%1").arg( mNeuronName );
        message.addValues( messageAddr.size(), messageAddr.toStdString().c_str() );
        
        float activity = neuron->activity();
        
        message.addValues( 1, &activity );
        
        pSender->queue(message);
    }
    catch(com::ComException& e)
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "SegmentData::sendOSCMessage(com::Sender* pSender) end\n";
}

#pragma mark CollisionData implementation

CollisionData::CollisionData( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pCollisionPosition )
: mSegmentName( pSegmentName )
, mMassPointIndex( pMassPointIndex )
, mBoundaryName( pBoundaryName )
, mCollisionPosition( pCollisionPosition )
{}

CollisionData::~CollisionData()
{}
    
void
CollisionData::sendOSCMessage(com::Sender* pSender)
{
    //std::cout << "CollisionData::sendOSCMessage(com::Sender* pSender) begin\n";
    
    try
    {
        com::Message message;
        base::String messageAddr = base::String("/Collision");
        message.addValues( messageAddr.size(), messageAddr.toStdString().c_str() );
        
        message.addValues( mSegmentName.size(), mSegmentName.toStdString().c_str() );
        message.addValues( 1, &mMassPointIndex );
        message.addValues( mBoundaryName.size(), mBoundaryName.toStdString().c_str() );
        message.addValues( mCollisionPosition.dim(), mCollisionPosition.m );
        
        pSender->queue(message);
    }
    catch(com::ComException& e)
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "CollisionData::sendOSCMessage(com::Sender* pSender) end\n";
}

#pragma mark RepulsionData implementation

RepulsionData::RepulsionData( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pRepulsionPosition, const vis2::Vector3f& pRepulsionForce )
: mSegmentName( pSegmentName )
, mMassPointIndex( pMassPointIndex )
, mBoundaryName( pBoundaryName )
, mRepulsionPosition( pRepulsionPosition )
, mRepulsionForce( pRepulsionForce )
{}
    
RepulsionData::~RepulsionData()
{}
    
void
RepulsionData::sendOSCMessage(com::Sender* pSender)
{
    //std::cout << "RepulsionData::sendOSCMessage(com::Sender* pSender) begin\n";
    
    try
    {
        com::Message message;
        base::String messageAddr = base::String("/Repulsion");
        message.addValues( messageAddr.size(), messageAddr.toStdString().c_str() );
        
        message.addValues( mSegmentName.size(), mSegmentName.toStdString().c_str() );
        message.addValues( 1, &mMassPointIndex );
        message.addValues( mBoundaryName.size(), mBoundaryName.toStdString().c_str() );
        message.addValues( mRepulsionPosition.dim(), mRepulsionPosition.m );
        message.addValues( mRepulsionForce.dim(), mRepulsionForce.m );
        
        pSender->queue(message);
    }
    catch(com::ComException& e)
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "RepulsionData::sendOSCMessage(com::Sender* pSender) end\n";
}
