/** \file remove_boundary_assignment_event.cpp 
//
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "remove_boundary_assignment_event.h"
#include "body_simulation.h"

using namespace iso;

RemoveBoundaryAssignmentEvent::RemoveBoundaryAssignmentEvent( const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryAssignmentEvent::RemoveBoundaryAssignmentEvent( double pTime, const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryAssignmentEvent::RemoveBoundaryAssignmentEvent( const RemoveBoundaryAssignmentEvent& pEvent )
: event::Event(pEvent)
, mSegmentName(pEvent.mSegmentName)
, mBoundaryName(pEvent.mBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryAssignmentEvent::RemoveBoundaryAssignmentEvent( double pTime, const RemoveBoundaryAssignmentEvent& pEvent )
: event::Event(pTime, pEvent)
, mSegmentName(pEvent.mSegmentName)
, mBoundaryName(pEvent.mBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryAssignmentEvent::~RemoveBoundaryAssignmentEvent()
{}

event::Event*
RemoveBoundaryAssignmentEvent::copy() const
{
	return new RemoveBoundaryAssignmentEvent( *this );
}

event::Event*
RemoveBoundaryAssignmentEvent::copy( double pTime ) const
{
	return new RemoveBoundaryAssignmentEvent( pTime, *this );
}

void
RemoveBoundaryAssignmentEvent::execute() throw (event::EventException)
{
    //std::cout << "RemoveBoundaryAssignmentEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    BodySimulation& bodySim = BodySimulation::get();
    
    if( mSegmentName.isEmpty() == true )
    {
        if( mBoundaryName.isEmpty() == true ) bodySim.removeBoundaryAssignments();
        else bodySim.removeBoundaryAssignment( mBoundaryName );
    }
    else
    {
        if( mBoundaryName.isEmpty() == true ) bodySim.removeBoundaryAssignments(mSegmentName);
        else bodySim.removeBoundaryAssignment( mSegmentName, mBoundaryName );
    }
    
	mStarted = false;
	mFinished = true;
    
    //std::cout << "RemoveBoundaryAssignmentEvent::execute() end\n";
}
