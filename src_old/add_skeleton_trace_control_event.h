/** \file add_skeleton_trace_control_event.h
*/

#ifndef _add_skeleton_trace_control_event_h_
#define _add_skeleton_trace_control_event_h_

#include <iostream>

#include <iso_event/iso_event.h>

namespace iso
{
    class AddSkeletonTraceControlEvent : public event::Event
    {
    public:
        AddSkeletonTraceControlEvent( int pSkeletonId, const base::String& pSkeletonJointName, const base::String& pBodySegmentName, float pGrowthMinDistance, float pGrowthMaxDistance, float pGrowthWidth, double pGrowthDuration, double pGrowthInterval, int pGrowthMaxCount );
        AddSkeletonTraceControlEvent( const AddSkeletonTraceControlEvent& pEvent );
        AddSkeletonTraceControlEvent( double pTime, const AddSkeletonTraceControlEvent& pEvent );
        virtual ~AddSkeletonTraceControlEvent();
        
        event::Event* copy() const;
        event::Event* copy( double pTime ) const;
        void execute() throw (event::EventException);
        
    protected:
        int mSkeletonId;
        base::String mSkeletonJointName;
        base::String mBodySegmentName;
        float mGrowthMinDistance;
        float mGrowthMaxDistance;
        float mGrowthWidth;
        double mGrowthDuration;
        double mGrowthInterval;
        int mGrowthMaxCount;
    };
};

#endif
