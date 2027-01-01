/** \file set_boundary_repulsion_amount_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "set_boundary_repulsion_amount_event.h"
#include "body_simulation.h"
#include "boundary.h"

using namespace iso;

SetBoundaryRepulsionAmountEvent::SetBoundaryRepulsionAmountEvent( const base::String& pName, float pRepulsionAmount, double pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetRepulsionAmount(pRepulsionAmount)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionAmountEvent::SetBoundaryRepulsionAmountEvent( double pTime, const base::String& pName, float pRepulsionAmount, double pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetRepulsionAmount(pRepulsionAmount)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionAmountEvent::SetBoundaryRepulsionAmountEvent( const SetBoundaryRepulsionAmountEvent& pEvent )
: event::Event(pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartRepulsionAmount(pEvent.mStartRepulsionAmount)
, mTargetRepulsionAmount(pEvent.mTargetRepulsionAmount)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionAmountEvent::SetBoundaryRepulsionAmountEvent( double pTime, const SetBoundaryRepulsionAmountEvent& pEvent )
: event::Event(pTime, pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartRepulsionAmount(pEvent.mStartRepulsionAmount)
, mTargetRepulsionAmount(pEvent.mTargetRepulsionAmount)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryRepulsionAmountEvent::~SetBoundaryRepulsionAmountEvent()
{}

event::Event*
SetBoundaryRepulsionAmountEvent::copy() const
{
	return new SetBoundaryRepulsionAmountEvent( *this );
}

event::Event*
SetBoundaryRepulsionAmountEvent::copy( double pTime ) const
{
	return new SetBoundaryRepulsionAmountEvent( pTime, *this );
}

void
SetBoundaryRepulsionAmountEvent::execute() throw (event::EventException)
{
    //std::cout << "SetBoundaryRepulsionAmountEvent::execute() begin\n";
    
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
            boundary->setRepulsionAmount(mTargetRepulsionAmount);
            
            mFinished = true;
            return;
        }
        
        mStartTime = base::Tools::get().milisecs();
        
        mStartRepulsionAmount = boundary->repulsionDistance();
        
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
    
    float repulsionAmount = mStartRepulsionAmount + ( mTargetRepulsionAmount - mStartRepulsionAmount ) * scale;
    
    boundary->setRepulsionAmount(repulsionAmount);
}
