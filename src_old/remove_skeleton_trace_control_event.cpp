/** \file remove_skeleton_trace_control_event.cpp
*/

#include "remove_skeleton_trace_control_event.h"
#include "trace_growth.h"

using namespace iso;

RemoveSkeletonTraceControlEvent::RemoveSkeletonTraceControlEvent( const base::String& pBodySegmentName  )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBodySegmentName(pBodySegmentName)
{
    mFinished = false;
    mStarted = false;
}

RemoveSkeletonTraceControlEvent::RemoveSkeletonTraceControlEvent( const RemoveSkeletonTraceControlEvent& pEvent )
: event::Event(pEvent)
, mBodySegmentName(pEvent.mBodySegmentName)
{
    mFinished = false;
    mStarted = false;
}

RemoveSkeletonTraceControlEvent::RemoveSkeletonTraceControlEvent( double pTime, const RemoveSkeletonTraceControlEvent& pEvent )
: event::Event( pTime, pEvent )
, mBodySegmentName(pEvent.mBodySegmentName)
{
    mFinished = false;
    mStarted = false;
}

RemoveSkeletonTraceControlEvent::~RemoveSkeletonTraceControlEvent()
{}

event::Event*
RemoveSkeletonTraceControlEvent::copy() const
{
	return new RemoveSkeletonTraceControlEvent( *this );
}

event::Event*
RemoveSkeletonTraceControlEvent::copy( double pTime ) const
{
	return new RemoveSkeletonTraceControlEvent( pTime, *this );
}

void
RemoveSkeletonTraceControlEvent::execute() throw (event::EventException)
{
    //std::cout << "RemoveSkeletonTraceControlEvent::execute()\n";
    
    mStarted = true;
            
    TraceGrowthControlManager::get().removeTraceControl(mBodySegmentName);
    
    mFinished = true;
}
