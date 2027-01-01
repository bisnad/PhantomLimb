/** \file add_boundary_assignment_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "add_boundary_assignment_event.h"
#include "body_simulation.h"

using namespace iso;

AddBoundaryAssignmentEvent::AddBoundaryAssignmentEvent( const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryAssignmentEvent::AddBoundaryAssignmentEvent( double pTime, const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryAssignmentEvent::AddBoundaryAssignmentEvent( const AddBoundaryAssignmentEvent& pEvent )
: event::Event(pEvent)
, mSegmentName(pEvent.mSegmentName)
, mBoundaryName(pEvent.mBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryAssignmentEvent::AddBoundaryAssignmentEvent( double pTime, const AddBoundaryAssignmentEvent& pEvent )
: event::Event(pTime, pEvent)
, mSegmentName(pEvent.mSegmentName)
, mBoundaryName(pEvent.mBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryAssignmentEvent::~AddBoundaryAssignmentEvent()
{}

event::Event*
AddBoundaryAssignmentEvent::copy() const
{
	return new AddBoundaryAssignmentEvent( *this );
}

event::Event*
AddBoundaryAssignmentEvent::copy( double pTime ) const
{
	return new AddBoundaryAssignmentEvent( pTime, *this );
}

void
AddBoundaryAssignmentEvent::execute() throw (event::EventException)
{
    //std::cout << "AddBoundaryAssignmentEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
        
    BodySimulation& bodySim = BodySimulation::get();
    
    if( mSegmentName.isEmpty() == true ) bodySim.addBoundaryAssignment( mBoundaryName );
    else bodySim.addBoundaryAssignment( mSegmentName, mBoundaryName );
    
	mStarted = false;
	mFinished = true;
    
    //std::cout << "AddBoundaryAssignmentEvent::execute() end\n";
}
