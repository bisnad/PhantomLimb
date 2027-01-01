/** \file change_body_segment_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 10/26/14.
//
**/

#ifndef _change_body_segment_event_h_
#define _change_body_segment_event_h_

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_array.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iostream>

namespace iso
{

class ChangeBodySegmentEvent : public event::Event
{
public:
    ChangeBodySegmentEvent(const base::String& pSegmentName, const vis2::Array<float>& pMasses, const vis2::Array<float>& pLengths, const vis2::Array<vis2::Vector3f>& pDirections, const vis2::Array<float>& pWidths, const vis2::Array<float>& pLengthStiffnesses, const vis2::Array<float>& pDirStiffnesses, const vis2::Array<float>& pDampings, float pDuration = -1.0 );
    ChangeBodySegmentEvent(double pTime, const base::String& pSegmentName, const vis2::Array<float>& pMasses, const vis2::Array<float>& pLengths, const vis2::Array<vis2::Vector3f>& pDirections, const vis2::Array<float>& pWidths, const vis2::Array<float>& pLengthStiffnesses, const vis2::Array<float>& pDirStiffnesses, const vis2::Array<float>& pDampings, float pDuration = -1.0 );
    ChangeBodySegmentEvent( const ChangeBodySegmentEvent& pEvent);
    ChangeBodySegmentEvent( double pTime, const ChangeBodySegmentEvent& pEvent);
    ~ChangeBodySegmentEvent();
    
    event::Event* copy() const;
    event::Event* copy( double pTime ) const;
    void execute() throw (event::EventException);
    
protected:
    base::String mSegmentName;
    int mStartSpringCount;
    int mTargetSpringCount;
    int mDelSpringCount;
    
    vis2::Array<float> mDeleteStartLengths;
    vis2::Array<float> mDeleteStartWidths;
    vis2::Array<float> mDeleteStartStiffnesses;
    float mDeleteTargetLength;
    float mDeleteTargetWidth;
    float mDeleteTargetStiffness;
    
    vis2::Array< float > mStartMasses;
    vis2::Array< float > mStartLengths;
    vis2::Array< vis2::Vector3f > mStartDirections;
    vis2::Array< float > mStartWidths;
    vis2::Array< float > mStartLengthStiffnesses;
    vis2::Array< float > mStartDirStiffnesses;
    vis2::Array< float > mStartDampings;
    
    vis2::Array< float > mTargetMasses;
    vis2::Array< float > mTargetLengths;
    vis2::Array< vis2::Vector3f > mTargetDirections;
    vis2::Array< float > mTargetWidths;
    vis2::Array< float > mTargetLengthStiffnesses;
    vis2::Array< float > mTargetDirStiffnesses;
    vis2::Array< float > mTargetDampings;

    double mDuration;
    double mStartTime;
};
    
};

#endif
