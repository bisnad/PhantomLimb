/** \file remove_point_attraction_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/22/14.
//
*/

#include "remove_point_attraction_event.h"
#include "body_simulation.h"

using namespace iso;

RemovePointAttractionEvent::RemovePointAttractionEvent( const base::String& pAttractionName, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mAttractionName( pAttractionName )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

RemovePointAttractionEvent::RemovePointAttractionEvent( double pTime, const base::String& pAttractionName, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mAttractionName( pAttractionName )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

RemovePointAttractionEvent::RemovePointAttractionEvent( const RemovePointAttractionEvent& pEvent )
: event::Event( pEvent )
, mAttractionName( pEvent.mAttractionName )
, mStartAttractionForce( pEvent.mStartAttractionForce )
, mDuration( pEvent.mDuration )
{
    mFinished = false;
    mStarted = false;
}

RemovePointAttractionEvent::RemovePointAttractionEvent( double pTime, const RemovePointAttractionEvent& pEvent )
: event::Event( pTime, pEvent )
, mAttractionName( pEvent.mAttractionName )
, mStartAttractionForce( pEvent.mStartAttractionForce )
, mDuration( pEvent.mDuration )
{
    mFinished = false;
    mStarted = false;
}

RemovePointAttractionEvent::~RemovePointAttractionEvent()
{}

event::Event*
RemovePointAttractionEvent::copy() const
{
	return new RemovePointAttractionEvent( *this );
}

event::Event*
RemovePointAttractionEvent::copy( double pTime ) const
{
	return new RemovePointAttractionEvent( pTime, *this );
}

void
RemovePointAttractionEvent::execute() throw (event::EventException)
{
    //std::cout << "RemovePointAttractionEvent::execute()\n";
    
    //std::cout << "started " << mStarted << " finished " << mFinished << "\n";
    
    PointAttraction* pointAttraction = BodySimulation::get().pointAttraction(mAttractionName);
    
    if( pointAttraction == NULL )
    {
        mFinished = true;
        return;
    }
    
    if( mStarted == false )
    {
        if( mDuration < 0.0 )
        {
            delete pointAttraction;
            
            mStarted = true;
            mFinished = true;
            return;
        }
        else
        {
            mStartAttractionForce = pointAttraction->attractionForce();
            
            mStartTime = base::Tools::get().milisecs();
            
            mStarted = true;
            mFinished = false;
            return;
        }
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    if( scale >= 1.0 )
	{
		scale = 1.0;
        
        delete pointAttraction;
        
		mFinished = true;
	}
    else
    {
        float attractionForce = mStartAttractionForce * (1.0 - scale);
        
        pointAttraction->setAttractionForce(attractionForce);
    }
}