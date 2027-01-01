/** \file remove_skeleton_trace_control_event.h
*/

#ifndef _remove_skeleton_trace_control_event_h_
#define _remove_skeleton_trace_control_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class RemoveSkeletonTraceControlEvent : public event::Event
    {
    public:
        RemoveSkeletonTraceControlEvent( const base::String& pBodySegmentName );
        RemoveSkeletonTraceControlEvent( const RemoveSkeletonTraceControlEvent& pEvent );
        RemoveSkeletonTraceControlEvent( double pTime, const RemoveSkeletonTraceControlEvent& pEvent );
        virtual ~RemoveSkeletonTraceControlEvent();
        
        event::Event* copy() const;
        event::Event* copy( double pTime ) const;
        void execute() throw (event::EventException);
        
    protected:
        base::String mBodySegmentName;
    };
};

#endif
