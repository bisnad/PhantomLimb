/** \file skeleton_recorder.h
*/

#ifndef _skeleton_recorder_h_
#define _skeleton_recorder_h_

#include <iostream>
#include <iso_visual2/iso_vis_array.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_data/iso_data_singleton.h>
#include "iso_skeleton_track_listener.h"

#pragma mark SkeletonRecorder

namespace iso
{

class SkeletonRecorder : public data::Singleton< SkeletonRecorder >
{
public:
    friend class SerializeTools;
    
    SkeletonRecorder();
    ~SkeletonRecorder();

    unsigned int trackIndexCount() const;
    unsigned int skeletonId() const;
    
    void startRecording( unsigned int pTrackIndexCount, unsigned int pSkeletonId );
    bool isRecording();
    bool isActive();
    void record( const SkeletonTrackData& pSkeletonTrackData );
    
    void resetTrackIndexPos();
    void incrementTrackIndexPos();
    const SkeletonTrackData& skeletonTrackData() const;
    
protected:
    int mTrackIndexCount;
    int mTrackIndex;
    int mSkeletonId;
    vis2::Array< SkeletonTrackData > mSkeletonTrackSequence;
    
    bool mIsRecording;
    bool mIsActive;
};
    
};

#endif
