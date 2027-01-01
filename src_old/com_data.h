/** \file com_data.h
*/

#ifndef _com_data_h_
#define _com_data_h_

#include <iostream>
#include <iso_com/iso_com_message.h>
#include <iso_com/iso_com_sender.h>
#include "body_segment.h"
#include "neural_simulation.h"

namespace iso
{

class SegmentData;
class NeuronData;
class CollisionData;
class RepulsionData;
    
#pragma mark ComData definition
    
class ComData
{
public:
    ComData();
    ~ComData();
        
    void registerSegment( const base::String& pSegmentName );
    void deregisterSegment( const base::String& pSegmentName );
    void registerNeuron( const base::String& pNeuronName );
    void deregisterNeuron( const base::String& pNeuronName );
    
    bool checkCollisionRegistration( const base::String& pSegmentName, const base::String& pBoundaryName );
    void registerCollisions( const base::String& pSegmentName, const base::String& pBoundaryName );
    void deregisterCollisions( const base::String& pSegmentName, const base::String& pBoundaryName );
    void registerCollision( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pCollisionPosition );
    
    bool checkRepulsionRegistration( const base::String& pSegmentName, const base::String& pBoundaryName );
    void registerRepulsions( const base::String& pSegmentName, const base::String& pBoundaryName );
    void deregisterRepulsions( const base::String& pSegmentName, const base::String& pBoundaryName );
    void registerRepulsion( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pRepulsionPosition, const vis2::Vector3f& pRepulsionForce );
    
    void addBoundaryAssignment( const base::String& pBodySegmentName, const base::String& pBoundaryName );
    void addBoundaryAssignments( const base::String& pBoundaryName );
    void updateBoundaryShape( const base::String& pBoundaryName );
    void removeBoundaryAssignment( const base::String& pBodySegmentName, const base::String& pBoundaryName );
    void removeBoundaryAssignment( const base::String& pBodySegmentName );
    void removeBoundaryAssignments( const base::String& pBoundaryName );
    void removeBoundaryAssignments();
    
    void sendOSCMessage(com::Sender* pSender);
    
protected:
    com::Sender* mSender;
    QHash< base::String, SegmentData* > mSegmentData;
    QHash< base::String, NeuronData* > mNeuronData;
    
    QVector< base::String > mCollisionRegistration;
    QVector< base::String > mRepulsionRegistration;
    QVector< CollisionData* > mCollisionData;
    QVector< RepulsionData* > mRepulsionData;
    
    bool mSendLock;
};
    
#pragma mark SegmentData definition
    
class SegmentData
{
public:
    //SegmentData(BodySegment* pBodySegment );
    SegmentData( const base::String& pSegmentName );
    ~SegmentData();
    
    void sendOSCMessage(com::Sender* pSender);
    
    base::String mBodySegmentName;
    
    bool mNormalize;
    base::String mBoundaryName;
    bool mBoundaryChanged;
    vis2::Vector2f mBoundaryMinPos;
    vis2::Vector2f mBoundaryMaxPos;
    
protected:
    void checkBoundaryLimits();
};
    
#pragma mark NeuronData definition
    
class NeuronData
{
public:
    //NeuronData(Neuron* pNeuron );
    NeuronData( const base::String& pNeuronName );
    ~NeuronData();
    
    void sendOSCMessage(com::Sender* pSender);
    
    base::String mNeuronName;
    //Neuron* mNeuron;
};
    
#pragma mark CollisionData definition
    
class CollisionData
{
public:
    CollisionData( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pCollisionPosition );
    ~CollisionData();
    
    void sendOSCMessage(com::Sender* pSender);
    
    base::String mSegmentName;
    int mMassPointIndex;
    base::String mBoundaryName;
    const vis2::Vector3f mCollisionPosition;    
};
    
#pragma mark RepulsionData definition
    
class RepulsionData
{
public:
    RepulsionData( const base::String& pSegmentName, int pMassPointIndex, const base::String& pBoundaryName, const vis2::Vector3f& pRepulsionPosition, const vis2::Vector3f& pRepulsionForce );
    ~RepulsionData();
    
    void sendOSCMessage(com::Sender* pSender);
    
    base::String mSegmentName;
    int mMassPointIndex;
    base::String mBoundaryName;
    const vis2::Vector3f mRepulsionPosition;
    const vis2::Vector3f mRepulsionForce;
};
    
};

#endif
