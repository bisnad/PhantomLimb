/** \file iso_skeleton_track_listener.h
*/

#ifndef _iso_skeleton_track_listener_h_
#define _iso_skeleton_track_listener_h_

#include <iostream>
#include <iso_com/iso_com_includes.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <QVector>

namespace iso
{
    
#pragma mark SkeletonTrackData Definition
    
class SkeletonTrackData
{
public:
    SkeletonTrackData();
    SkeletonTrackData( const SkeletonTrackData& pSkeletonTrackData );
    ~SkeletonTrackData();
    
    const SkeletonTrackData& operator= ( const SkeletonTrackData& pSkeletonTrackData );
    
    int mId;
    bool mValid;
    vis2::Vector3f mTorso;
    vis2::Vector3f mHead;
    vis2::Vector3f mLeftShoulder;
    vis2::Vector3f mRightShoulder;
    vis2::Vector3f mLeftElbow;
    vis2::Vector3f mRightElbow;
    vis2::Vector3f mNeck;
    vis2::Vector3f mLeftHand;
    vis2::Vector3f mRightHand;
    vis2::Vector3f mLeftHip;
    vis2::Vector3f mRightHip;
    vis2::Vector3f mLeftKnee;
    vis2::Vector3f mRightKnee;
    vis2::Vector3f mLeftFoot;
    vis2::Vector3f mRightFoot;
};
    
#pragma mark SkeletonTrackerProperties definition
    
class SkeletonTrackerProperties
{
public:
    SkeletonTrackerProperties();
    SkeletonTrackerProperties( const SkeletonTrackerProperties& pProperties );
    ~SkeletonTrackerProperties();
    
    const SkeletonTrackerProperties& operator=( const SkeletonTrackerProperties& pProperties );
    
    int mId;
    bool mActive;
    int mSkeletonIdOffset;
    vis2::Vector3f mSkeletonPositionScale;
    vis2::Vector3f mSkeletonPositionOffset;
    bool mSkeletonXYFlipped;
};
    
#pragma mark SkeletonTrackListener Definition

class SkeletonTrackListener : public com::MessageListener
{
public:
    SkeletonTrackListener();
    ~SkeletonTrackListener();
    
    void setMaxSkeletonCount( unsigned int pMaxSkeletonCount );
    
    void configureSkeletonTracker( int pTrackerId, int pSkeletonIdOffset, const vis2::Vector3f& pSkeletonPositionScale, const vis2::Vector3f& pSkeletonPositionOffset, bool pSkeletonXYFlipped );
    
    void setActive( unsigned int pTrackerId, bool pActive );
    void setSkeletonPositionScale( unsigned int pTrackerId, const vis2::Vector3f& pPosScale );
    void setSkeletonPositionOffset( unsigned int pTrackerId, const vis2::Vector3f& pPosOffset );
    void setSkeletonXYFlipped( unsigned int pTrackerId, bool pXYFlipped );
    
    void addDirectSegmentControl( int pSkeletonId, const base::String& pJointName, const base::String& pSegmentName, int pMassPointIndex, bool pControlActive );
    void changeDirectSegmentControl( const base::String& pSegmentName, int pMassPointIndex, bool pControlActive  );
    void removeDirectSegmentControl( const base::String& pSegmentName, int pMassPointIndex );
    
    void notify(const com::Message& pMessage);
    
protected:
    int mMaxSkeletonCount;

    SkeletonTrackData mSkeletonTrackData;
    
    QHash< int, SkeletonTrackerProperties > mSkeletonTrackerMap;
};
    
};


#endif
