/** \file remove_boundary_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "remove_boundary_event.h"
#include "body_simulation.h"

using namespace iso;

RemoveBoundaryEvent::RemoveBoundaryEvent( const base::String& pName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryEvent::RemoveBoundaryEvent( double pTime, const base::String& pName )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryEvent::RemoveBoundaryEvent( const RemoveBoundaryEvent& pEvent )
: event::Event(pEvent)
, mBoundaryName(pEvent.mBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryEvent::RemoveBoundaryEvent( double pTime, const RemoveBoundaryEvent& pEvent )
: event::Event(pTime, pEvent)
, mBoundaryName(pEvent.mBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RemoveBoundaryEvent::~RemoveBoundaryEvent()
{}

event::Event*
RemoveBoundaryEvent::copy() const
{
	return new RemoveBoundaryEvent( *this );
}

event::Event*
RemoveBoundaryEvent::copy( double pTime ) const
{
	return new RemoveBoundaryEvent( pTime, *this );
}

void
RemoveBoundaryEvent::execute() throw (event::EventException)
{
    //std::cout << "RemoveBoundaryEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    BodySimulation& bodySim = BodySimulation::get();
    
    bodySim.removeBoundary(mBoundaryName);
    
	mStarted = false;
	mFinished = true;
    
    //std::cout << "RemoveBoundaryEvent::execute() end\n";
}