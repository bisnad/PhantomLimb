/** \file set_boundary_repulsion_distance_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "set_boundary_repulsion_distance_event.h"
#include "body_simulation.h"
#include "boundary.h"

using namespace iso;

SetBoundaryRepulsionDistanceEvent::SetBoundaryRepulsionDistanceEvent( const base::String& pName, float pRepulsionDistance, double pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetRepulsionDistance(pRepulsionDistance)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionDistanceEvent::SetBoundaryRepulsionDistanceEvent( double pTime, const base::String& pName, float pRepulsionDistance, double pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetRepulsionDistance(pRepulsionDistance)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionDistanceEvent::SetBoundaryRepulsionDistanceEvent( const SetBoundaryRepulsionDistanceEvent& pEvent )
: event::Event(pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartRepulsionDistance(pEvent.mStartRepulsionDistance)
, mTargetRepulsionDistance(pEvent.mTargetRepulsionDistance)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionDistanceEvent::SetBoundaryRepulsionDistanceEvent( double pTime, const SetBoundaryRepulsionDistanceEvent& pEvent )
: event::Event(pTime, pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartRepulsionDistance(pEvent.mStartRepulsionDistance)
, mTargetRepulsionDistance(pEvent.mTargetRepulsionDistance)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionDistanceEvent::~SetBoundaryRepulsionDistanceEvent()
{}

event::Event*
SetBoundaryRepulsionDistanceEvent::copy() const
{
	return new SetBoundaryRepulsionDistanceEvent( *this );
}

event::Event*
SetBoundaryRepulsionDistanceEvent::copy( double pTime ) const
{
	return new SetBoundaryRepulsionDistanceEvent( pTime, *this );
}

void
SetBoundaryRepulsionDistanceEvent::execute() throw (event::EventException)
{
    //std::cout << "SetBoundaryRepulsionDistanceEvent::execute() begin\n";
    
    Boundary* boundary = BodySimulation::get().boundary(mBoundaryName);
    
    if( boundary == NULL )
    {
        mFinished = true;
        return;
    }
        
    if( mStarted == false )
    {
        mStarted = true;
        
        if( mDuration <= 0.0 )
        {
            boundary->setRepulsionDistance(mTargetRepulsionDistance);
            
            mFinished = true;
            return;
        }
        
        mStartTime = base::Tools::get().milisecs();
        
        mStartRepulsionDistance = boundary->repulsionDistance();
        
        mFinished = false;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    if( scale >= 1.0 )
	{
		scale = 1.0;
		mFinished = true;
	}
    
    float repulsionDistance = mStartRepulsionDistance + ( mTargetRepulsionDistance - mStartRepulsionDistance ) * scale;
    
    boundary->setRepulsionDistance(repulsionDistance);
}