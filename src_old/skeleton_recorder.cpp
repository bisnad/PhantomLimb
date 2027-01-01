/** \file  skeleton_recorder.cpp
*/

#include "skeleton_recorder.h"
#include "body_simulation.h"

using namespace iso;

SkeletonRecorder::SkeletonRecorder()
: mTrackIndexCount( 1 )
, mTrackIndex( 0 )
, mSkeletonId( 0 )
, mIsRecording( false )
, mIsActive( false )
, mSkeletonTrackSequence( mTrackIndexCount )
{
    mSkeletonTrackSequence.setSize(mTrackIndexCount);
}

SkeletonRecorder::~SkeletonRecorder()
{}

unsigned int
SkeletonRecorder::trackIndexCount() const
{
    return mTrackIndexCount;
}

unsigned int
SkeletonRecorder::skeletonId() const
{
    return mSkeletonId;
}

void
SkeletonRecorder::startRecording( unsigned int pTrackIndexCount, unsigned int pSkeletonId )
{
    mTrackIndexCount = pTrackIndexCount;
    mSkeletonTrackSequence.setSize(mTrackIndexCount);
    
    mSkeletonId = pSkeletonId;
    mTrackIndex = 0;
    mIsRecording = true;
    mIsActive = true;
}

bool
SkeletonRecorder::isRecording()
{
    return mIsRecording;
}

bool
SkeletonRecorder::isActive()
{
    return mIsActive;
}

void
SkeletonRecorder::record( const SkeletonTrackData& pSkeletonTrackData )
{
    if( pSkeletonTrackData.mId != mSkeletonId ) return;
    
    if( mIsRecording == true )
    {
        //std::cout << "SkeletonRecorder::record index " << mTrackIndex << "\n";
        
        mSkeletonTrackSequence[ mTrackIndex ] = pSkeletonTrackData;
        mTrackIndex++;
        
        if( mTrackIndex >= mTrackIndexCount )
        {
            mIsRecording = false;
            mTrackIndex = 0;
        }
        
        BodySimulation::get().updateSkeleton( pSkeletonTrackData );
    }
}

void
SkeletonRecorder::resetTrackIndexPos()
{
//    std::cout << "SkeletonRecorder::resetTrackIndexPos()\n";
    
    mTrackIndex = 0;
}

void
SkeletonRecorder::incrementTrackIndexPos()
{
    //std::cout << "SkeletonRecorder::incrementTrackIndexPos() index " << mTrackIndex << " indexCount " << mTrackIndexCount << "\n";
    
    mTrackIndex++;
    
    if( mTrackIndex >= mTrackIndexCount ) mTrackIndex = 0;
}

const SkeletonTrackData&
SkeletonRecorder::skeletonTrackData() const
{
    //std::cout << "SkeletonRecorder::retrieve index " << mTrackIndex << "\n";
    
    BodySimulation::get().updateSkeleton( mSkeletonTrackSequence[ mTrackIndex ] );
    
    return mSkeletonTrackSequence[ mTrackIndex ];
}