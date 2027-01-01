/** \file add_boundary_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "add_boundary_event.h"
#include "body_simulation.h"

using namespace iso;

AddBoundaryEvent::AddBoundaryEvent( const base::String& pName, const vis2::Arrayf& pVertices, bool pOutsideBoundary )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mBoundaryVertices(pVertices)
, mOutsideBoundary(pOutsideBoundary)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryEvent::AddBoundaryEvent( double pTime, const base::String& pName, const vis2::Arrayf& pVertices, bool pOutsideBoundary )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mBoundaryVertices(pVertices)
, mOutsideBoundary(pOutsideBoundary)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryEvent::AddBoundaryEvent( const AddBoundaryEvent& pEvent )
: event::Event(pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mBoundaryVertices(pEvent.mBoundaryVertices)
, mOutsideBoundary(pEvent.mOutsideBoundary)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryEvent::AddBoundaryEvent( double pTime, const AddBoundaryEvent& pEvent )
: event::Event(pTime, pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mBoundaryVertices(pEvent.mBoundaryVertices)
, mOutsideBoundary(pEvent.mOutsideBoundary)
{
    mFinished = false;
    mStarted = false;
}

AddBoundaryEvent::~AddBoundaryEvent()
{}

event::Event*
AddBoundaryEvent::copy() const
{
	return new AddBoundaryEvent( *this );
}

event::Event*
AddBoundaryEvent::copy( double pTime ) const
{
	return new AddBoundaryEvent( pTime, *this );
}

void
AddBoundaryEvent::execute() throw (event::EventException)
{
    //std::cout << "AddBoundaryEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    BodySimulation& bodySim = BodySimulation::get();
    
    bodySim.addBoundary( Boundary( mBoundaryName, mBoundaryVertices, mOutsideBoundary ) );
    
	mStarted = false;
	mFinished = true;
    //std::cout << "AddBoundaryEvent::execute() end\n";
}