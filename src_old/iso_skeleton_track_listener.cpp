/** \file iso_skeleton_track_listener.cpp
*/

#include "iso_skeleton_track_listener.h"
#include "skeleton_recorder.h"
#include "body_simulation.h"
#include "serialize_tools.h"
#include <QStringList.h>

using namespace iso;

#pragma mark SkeletonTrackData Implementation

SkeletonTrackData::SkeletonTrackData()
: mId(-1)
, mValid(false)
, mTorso(0.0, 0.0, 0.0)
, mHead(0.0, 0.0, 0.0)
, mLeftShoulder(0.0, 0.0, 0.0)
, mRightShoulder(0.0, 0.0, 0.0)
, mLeftElbow(0.0, 0.0, 0.0)
, mRightElbow(0.0, 0.0, 0.0)
, mNeck(0.0, 0.0, 0.0)
, mLeftHand(0.0, 0.0, 0.0)
, mRightHand(0.0, 0.0, 0.0)
, mLeftHip(0.0, 0.0, 0.0)
, mRightHip(0.0, 0.0, 0.0)
, mLeftKnee(0.0, 0.0, 0.0)
, mRightKnee(0.0, 0.0, 0.0)
, mLeftFoot(0.0, 0.0, 0.0)
, mRightFoot(0.0, 0.0, 0.0)
{}

SkeletonTrackData::SkeletonTrackData( const SkeletonTrackData& pSkeletonTrackData )
: mId( pSkeletonTrackData.mId )
, mValid( pSkeletonTrackData.mValid )
, mTorso( pSkeletonTrackData.mTorso )
, mHead( pSkeletonTrackData.mHead )
, mLeftShoulder( pSkeletonTrackData.mLeftShoulder )
, mRightShoulder( pSkeletonTrackData.mRightShoulder )
, mLeftElbow( pSkeletonTrackData.mLeftElbow )
, mRightElbow( pSkeletonTrackData.mRightElbow )
, mNeck( pSkeletonTrackData.mNeck )
, mLeftHand( pSkeletonTrackData.mLeftHand )
, mRightHand( pSkeletonTrackData.mRightHand )
, mLeftHip( pSkeletonTrackData.mLeftHip )
, mRightHip( pSkeletonTrackData.mRightHip )
, mLeftKnee( pSkeletonTrackData.mLeftKnee )
, mRightKnee( pSkeletonTrackData.mRightKnee )
, mLeftFoot( pSkeletonTrackData.mLeftFoot )
, mRightFoot( pSkeletonTrackData.mRightFoot )
{}

SkeletonTrackData::~SkeletonTrackData()
{}

const SkeletonTrackData&
SkeletonTrackData::operator= ( const SkeletonTrackData& pSkeletonTrackData )
{
    mId = pSkeletonTrackData.mId;
    mValid = pSkeletonTrackData.mValid;
    mTorso = pSkeletonTrackData.mTorso;
    mHead = pSkeletonTrackData.mHead;
    mLeftShoulder = pSkeletonTrackData.mLeftShoulder;
    mRightShoulder = pSkeletonTrackData.mRightShoulder;
    mLeftElbow = pSkeletonTrackData.mLeftElbow;
    mRightElbow = pSkeletonTrackData.mRightElbow;
    mNeck = pSkeletonTrackData.mNeck;
    mLeftHand = pSkeletonTrackData.mLeftHand;
    mRightHand = pSkeletonTrackData.mRightHand;
    mLeftHip = pSkeletonTrackData.mLeftHip;
    mRightHip = pSkeletonTrackData.mRightHip;
    mLeftKnee = pSkeletonTrackData.mLeftKnee;
    mRightKnee = pSkeletonTrackData.mRightKnee;
    mLeftFoot = pSkeletonTrackData.mLeftFoot;
    mRightFoot = pSkeletonTrackData.mRightFoot;
    
    return *this;
}

#pragma mark SkeletonTrackerProperties Implementation

SkeletonTrackerProperties::SkeletonTrackerProperties()
: mId( 0 )
, mActive( false )
, mSkeletonIdOffset( 0 )
, mSkeletonPositionScale( 1.0, 1.0, 1.0 )
, mSkeletonPositionOffset( 0.0, 0.0, 0.0 )
, mSkeletonXYFlipped(false)
{}

SkeletonTrackerProperties::SkeletonTrackerProperties( const SkeletonTrackerProperties& pProperties )
: mId( pProperties.mId )
, mActive( pProperties.mActive )
, mSkeletonIdOffset( pProperties.mSkeletonIdOffset )
, mSkeletonPositionScale( pProperties.mSkeletonPositionScale )
, mSkeletonXYFlipped(pProperties.mSkeletonXYFlipped)
{}

SkeletonTrackerProperties::~SkeletonTrackerProperties()
{}
    
const SkeletonTrackerProperties&
SkeletonTrackerProperties::operator=( const SkeletonTrackerProperties& pProperties )
{
    mId = pProperties.mId;
    mActive = pProperties.mActive;
    mSkeletonIdOffset = pProperties.mSkeletonIdOffset;
    mSkeletonPositionScale = pProperties.mSkeletonPositionScale;
    mSkeletonPositionOffset = pProperties.mSkeletonPositionOffset;
    mSkeletonXYFlipped = pProperties.mSkeletonXYFlipped;
    
    return *this;
}


#pragma mark SkeletonTrackListener Implementation

SkeletonTrackListener::SkeletonTrackListener()
: mMaxSkeletonCount(1)
{
    configureSkeletonTracker( 0, 0, vis2::Vector3f(1.0, -1.0, 1.0), vis2::Vector3f(0.0, 1.0, 0.0), false );
}

SkeletonTrackListener::~SkeletonTrackListener()
{}

void
SkeletonTrackListener::setMaxSkeletonCount( unsigned int pMaxSkeletonCount )
{
    mMaxSkeletonCount = pMaxSkeletonCount;
}

void
SkeletonTrackListener::configureSkeletonTracker( int pTrackerId, int pSkeletonIdOffset, const vis2::Vector3f& pSkeletonPositionScale, const vis2::Vector3f& pSkeletonPositionOffset, bool pSkeletonXYFlipped )
{
    if( mSkeletonTrackerMap.contains( pTrackerId ) )
    {
        SkeletonTrackerProperties& trackerProperties = mSkeletonTrackerMap[pTrackerId];
        trackerProperties.mId = pTrackerId;
        trackerProperties.mActive = true;
        trackerProperties.mSkeletonIdOffset = pSkeletonIdOffset;
        trackerProperties.mSkeletonPositionScale = pSkeletonPositionScale;
        trackerProperties.mSkeletonPositionOffset = pSkeletonPositionOffset;
        trackerProperties.mSkeletonXYFlipped = pSkeletonXYFlipped;
    }
    else
    {
        SkeletonTrackerProperties trackerProperties;
        trackerProperties.mId = pTrackerId;
        trackerProperties.mActive = true;
        trackerProperties.mSkeletonIdOffset = pSkeletonIdOffset;
        trackerProperties.mSkeletonPositionScale = pSkeletonPositionScale;
        trackerProperties.mSkeletonPositionOffset = pSkeletonPositionOffset;
        trackerProperties.mSkeletonXYFlipped = pSkeletonXYFlipped;
        
        mSkeletonTrackerMap.insert( pTrackerId, trackerProperties );
    }
}

void
SkeletonTrackListener::setActive( unsigned int pTrackerId, bool pActive )
{
    if( mSkeletonTrackerMap.contains( pTrackerId ) == false ) return;
    
    mSkeletonTrackerMap[pTrackerId].mActive = pActive;
}

void
SkeletonTrackListener::setSkeletonPositionScale( unsigned int pTrackerId, const vis2::Vector3f& pPosScale )
{
    if( mSkeletonTrackerMap.contains( pTrackerId ) == false ) return;
    
    mSkeletonTrackerMap[pTrackerId].mSkeletonPositionScale = pPosScale;
}

void
SkeletonTrackListener::setSkeletonPositionOffset( unsigned int pTrackerId, const vis2::Vector3f& pPosOffset )
{
    if( mSkeletonTrackerMap.contains( pTrackerId ) == false ) return;
    
    mSkeletonTrackerMap[pTrackerId].mSkeletonPositionOffset = pPosOffset;
}

void
SkeletonTrackListener::setSkeletonXYFlipped( unsigned int pTrackerId, bool pSkeletonXYFlipped )
{
    if( mSkeletonTrackerMap.contains( pTrackerId ) == false ) return;
    
    mSkeletonTrackerMap[pTrackerId].mSkeletonXYFlipped = pSkeletonXYFlipped;
}

void
SkeletonTrackListener::notify(const com::Message& pMessage)
{
    //std::cout << "TrackListener::notify(const com::Message& pMessage)\n";
    
    try
    {
        const QVector< com::MessageValueGroup* >& valueGroups = pMessage.valueGroups();
        unsigned int valueGroupCount = valueGroups.size();
        base::String address;
        
        //std::cout << "valueGroupCount " << valueGroupCount << "\n";
        
        if( valueGroupCount < 2 ) return;
        
        base::String addressString = base::String( valueGroups[0]->values<char>() );
        
        //std::cout << "addressString " << addressString.toStdString() << "\n";
        
        //std::cout << "valid " << static_cast<bool>(valueGroups[1]->values<int>()[0]) << "\n";
        
        QStringList addressList = addressString.split("/");
        
        //std::cout << "addressList " << addressList.length() << "\n";
        
        int trackerId = addressList[1].remove("tracker").toInt();
        int skeletonId = addressList[2].remove("skeleton").toInt();
        
//        std::cout << "trackerId " << trackerId << "\n";
//        std::cout << "skeletonId " << skeletonId << "\n";
        
        if( mSkeletonTrackerMap.contains( trackerId ) == false ) return;
        
        SkeletonTrackerProperties& trackerProperties = mSkeletonTrackerMap[trackerId];
        
        mSkeletonTrackData.mId = trackerProperties.mSkeletonIdOffset + skeletonId;
        
        //std::cout << "final id " << mSkeletonTrackData.mId << "\n";
        
        //mSkeletonTrackData.mId = base::String( valueGroups[0]->values<char>() ).remove("/skeleton").toInt();
        
        if( mSkeletonTrackerMap[trackerId].mActive == false ) mSkeletonTrackData.mValid = false;
        else mSkeletonTrackData.mValid = static_cast<bool>(valueGroups[1]->values<int>()[0]);
        
        //std::cout << "skeleton id " << mSkeletonTrackData.mId << " valid " << mSkeletonTrackData.mValid << "\n";
        //if( mSkeletonTrackData.mId == 0 && valueGroupCount == 3 ) std::cout << "valueCount " << valueGroups[2]->valueCount() << "\n";
        
        //mSkeletonTrackData.mValid = true;
        
        vis2::Vector3f& skelPosOffset = trackerProperties.mSkeletonPositionOffset;
        vis2::Vector3f& skelPosScale = trackerProperties.mSkeletonPositionScale;
        bool skelXYFlipped = trackerProperties.mSkeletonXYFlipped;
        
//        std::cout << "valid " << mSkeletonTrackData.mValid << " vc1 " << valueGroupCount << "\n";
//        if( valueGroupCount == 3 ) std::cout << "vc2 " << valueGroups[2]->valueCount() << "\n";
        
        if( mSkeletonTrackData.mValid == true && valueGroupCount == 3 && valueGroups[2]->valueCount() == 45 )
        {
            
            const float* skeletonPosData = valueGroups[2]->values<float>();
            
            mSkeletonTrackData.mTorso = vis2::Vector3f( &( skeletonPosData[0] ) );
            mSkeletonTrackData.mHead = vis2::Vector3f( &( skeletonPosData[3] ) );
            mSkeletonTrackData.mLeftShoulder = vis2::Vector3f( &( skeletonPosData[6] ) );
            mSkeletonTrackData.mRightShoulder = vis2::Vector3f( &( skeletonPosData[9] ) );
            mSkeletonTrackData.mLeftElbow = vis2::Vector3f( &( skeletonPosData[12] ) );
            mSkeletonTrackData.mRightElbow = vis2::Vector3f( &( skeletonPosData[15] ) );
            mSkeletonTrackData.mNeck = vis2::Vector3f( &( skeletonPosData[18] ) );
            mSkeletonTrackData.mLeftHand = vis2::Vector3f( &( skeletonPosData[21] ) );
            mSkeletonTrackData.mRightHand = vis2::Vector3f( &( skeletonPosData[24] ) );
            mSkeletonTrackData.mLeftHip = vis2::Vector3f( &( skeletonPosData[27] ) );
            mSkeletonTrackData.mRightHip = vis2::Vector3f( &( skeletonPosData[30] ) );
            mSkeletonTrackData.mLeftKnee = vis2::Vector3f( &( skeletonPosData[33] ) );
            mSkeletonTrackData.mRightKnee = vis2::Vector3f( &( skeletonPosData[36] ) );
            mSkeletonTrackData.mLeftFoot = vis2::Vector3f( &( skeletonPosData[39] ) );
            mSkeletonTrackData.mRightFoot = vis2::Vector3f( &( skeletonPosData[42] ) );
            
//            mSkeletonTrackData.mTorso = vis2::Vector3f( skeletonPosData[1], skeletonPosData[0], skeletonPosData[2] );
//            mSkeletonTrackData.mHead = vis2::Vector3f( skeletonPosData[4], skeletonPosData[3], skeletonPosData[5] );
//            mSkeletonTrackData.mLeftShoulder = vis2::Vector3f( skeletonPosData[7], skeletonPosData[6], skeletonPosData[8] );
//            mSkeletonTrackData.mRightShoulder = vis2::Vector3f( skeletonPosData[10], skeletonPosData[9], skeletonPosData[11] );
//            mSkeletonTrackData.mLeftElbow = vis2::Vector3f( skeletonPosData[13], skeletonPosData[12], skeletonPosData[14] );
//            mSkeletonTrackData.mRightElbow = vis2::Vector3f( skeletonPosData[16], skeletonPosData[15], skeletonPosData[17] );
//            mSkeletonTrackData.mNeck = vis2::Vector3f( skeletonPosData[19], skeletonPosData[18], skeletonPosData[20] );
//            mSkeletonTrackData.mLeftHand = vis2::Vector3f( skeletonPosData[22], skeletonPosData[21], skeletonPosData[23] );
//            mSkeletonTrackData.mRightHand = vis2::Vector3f( skeletonPosData[25], skeletonPosData[24], skeletonPosData[26] );
//            mSkeletonTrackData.mLeftHip = vis2::Vector3f( skeletonPosData[28], skeletonPosData[27], skeletonPosData[29] );
//            mSkeletonTrackData.mRightHip = vis2::Vector3f( skeletonPosData[31], skeletonPosData[30], skeletonPosData[32] );
//            mSkeletonTrackData.mLeftKnee = vis2::Vector3f( skeletonPosData[34], skeletonPosData[33], skeletonPosData[35] );
//            mSkeletonTrackData.mRightKnee = vis2::Vector3f( skeletonPosData[37], skeletonPosData[36], skeletonPosData[38] );
//            mSkeletonTrackData.mLeftFoot = vis2::Vector3f( skeletonPosData[40], skeletonPosData[39], skeletonPosData[41] );
//            mSkeletonTrackData.mRightFoot = vis2::Vector3f( skeletonPosData[43], skeletonPosData[42], skeletonPosData[44] );
            
//            std::cout << "torso " << mSkeletonTrackData.mTorso << "\n";
//            std::cout << "neck " << mSkeletonTrackData.mNeck << "\n";
//            std::cout << "head " << mSkeletonTrackData.mHead << "\n";
//            std::cout << "lshoulder " << mSkeletonTrackData.mLeftShoulder << "\n";
//            std::cout << "lelbow " << mSkeletonTrackData.mLeftElbow << "\n";
//            std::cout << "lhand " << mSkeletonTrackData.mLeftHand << "\n";
//            std::cout << "rshoulder " << mSkeletonTrackData.mRightShoulder << "\n";
//            std::cout << "relbow " << mSkeletonTrackData.mRightElbow << "\n";
//            std::cout << "rhand " << mSkeletonTrackData.mRightHand << "\n";
//            std::cout << "lhip " << mSkeletonTrackData.mLeftHip << "\n";
//            std::cout << "lknee " << mSkeletonTrackData.mLeftKnee << "\n";
//            std::cout << "lfoot " << mSkeletonTrackData.mLeftFoot << "\n";
//            std::cout << "rhip " << mSkeletonTrackData.mRightHip << "\n";
//            std::cout << "rknee " << mSkeletonTrackData.mRightKnee << "\n";
//            std::cout << "rfoot " << mSkeletonTrackData.mRightFoot << "\n";
            

            if( skelXYFlipped == false )
            {
                for(int d=0; d<3; ++d)
                {
                    mSkeletonTrackData.mTorso.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mTorso.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mHead.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mHead.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mLeftShoulder.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mLeftShoulder.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mRightShoulder.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mRightShoulder.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mLeftElbow.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mLeftElbow.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mRightElbow.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mRightElbow.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mNeck.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mNeck.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mLeftHand.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mLeftHand.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mRightHand.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mRightHand.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mLeftHip.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mLeftHip.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mRightHip.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mRightHip.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mLeftKnee.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mLeftKnee.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mRightKnee.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mRightKnee.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mLeftFoot.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mLeftFoot.m[d] * skelPosScale.m[d];
                    mSkeletonTrackData.mRightFoot.m[d] = skelPosOffset.m[d] + mSkeletonTrackData.mRightFoot.m[d] * skelPosScale.m[d];
                }
            }
            else
            {
                vis2::Vector3f tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mTorso.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mTorso.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mTorso.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mTorso = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mHead.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mHead.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mHead.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mHead = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mLeftShoulder.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mLeftShoulder.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mLeftShoulder.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mLeftShoulder = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mRightShoulder.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mRightShoulder.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mRightShoulder.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mRightShoulder = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mLeftElbow.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mLeftElbow.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mLeftElbow.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mLeftElbow = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mRightElbow.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mRightElbow.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mRightElbow.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mRightElbow = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mNeck.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mNeck.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mNeck.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mNeck = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mLeftHand.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mLeftHand.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mLeftHand.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mLeftHand = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mRightHand.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mRightHand.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mRightHand.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mRightHand = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mLeftHip.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mLeftHip.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mLeftHip.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mLeftHip = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mRightHip.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mRightHip.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mRightHip.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mRightHip = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mLeftKnee.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mLeftKnee.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mLeftKnee.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mLeftKnee = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mRightKnee.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mRightKnee.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mRightKnee.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mRightKnee = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mLeftFoot.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mLeftFoot.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mLeftFoot.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mLeftFoot = tmpPos;
                
                tmpPos.m[0] = skelPosOffset.m[1] + mSkeletonTrackData.mRightFoot.m[1] * skelPosScale.m[1];
                tmpPos.m[1] = skelPosOffset.m[0] + mSkeletonTrackData.mRightFoot.m[0] * skelPosScale.m[0];
                tmpPos.m[2] = skelPosOffset.m[2] + mSkeletonTrackData.mRightFoot.m[2] * skelPosScale.m[2];
                mSkeletonTrackData.mRightFoot = tmpPos;
            }
            
//            std::cout << ">>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>\n";
//            std::cout << "torso " << mSkeletonTrackData.mTorso << "\n";
//            std::cout << "neck " << mSkeletonTrackData.mNeck << "\n";
//            std::cout << "head " << mSkeletonTrackData.mHead << "\n";
//            std::cout << "lshoulder " << mSkeletonTrackData.mLeftShoulder << "\n";
//            std::cout << "lelbow " << mSkeletonTrackData.mLeftElbow << "\n";
//            std::cout << "lhand " << mSkeletonTrackData.mLeftHand << "\n";
//            std::cout << "rshoulder " << mSkeletonTrackData.mRightShoulder << "\n";
//            std::cout << "relbow " << mSkeletonTrackData.mRightElbow << "\n";
//            std::cout << "rhand " << mSkeletonTrackData.mRightHand << "\n";
//            std::cout << "lhip " << mSkeletonTrackData.mLeftHip << "\n";
//            std::cout << "lknee " << mSkeletonTrackData.mLeftKnee << "\n";
//            std::cout << "lfoot " << mSkeletonTrackData.mLeftFoot << "\n";
//            std::cout << "rhip " << mSkeletonTrackData.mRightHip << "\n";
//            std::cout << "rknee " << mSkeletonTrackData.mRightKnee << "\n";
//            std::cout << "rfoot " << mSkeletonTrackData.mRightFoot << "\n";
        }
        
        SkeletonRecorder& skeletonRecorder = SkeletonRecorder::get();
        
        if( skeletonRecorder.isActive() == true )
        {
            if( skeletonRecorder.isRecording() == true )
            {
                skeletonRecorder.record( mSkeletonTrackData );
                
                if( skeletonRecorder.isRecording() == false )
                {
                    try
                    {
                        SerializeTools::get().saveSkeletons("skeletons.jar");
                    }
                    catch (serialize::SerializeException& e)
                    {
                        std::cout << e << "\n";
                    }
                }
            }
        }
        else BodySimulation::get().updateSkeleton( mSkeletonTrackData );
    }
    catch( com::ComException& e )
    {
        std::cout << e << "\n";
    }
}