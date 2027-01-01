/** \file change_point_attraction_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/22/14.
//
*/

#include "change_point_attraction_event.h"
#include "body_simulation.h"

using namespace iso;

ChangePointAttractionEvent::ChangePointAttractionEvent( const base::String& pAttractionName, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mAttractionName( pAttractionName )
, mTargetAttractionPosition( pAttractionPosition )
, mTargetAttractionForce( pAttractionForce )
, mStartAttractionForce( 0.0 )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

ChangePointAttractionEvent::ChangePointAttractionEvent( double pTime, const base::String& pAttractionName, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mAttractionName( pAttractionName )
, mTargetAttractionPosition( pAttractionPosition )
, mTargetAttractionForce( pAttractionForce )
, mStartAttractionForce( 0.0 )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

ChangePointAttractionEvent::ChangePointAttractionEvent( const ChangePointAttractionEvent& pEvent )
: event::Event( pEvent )
, mAttractionName( pEvent.mAttractionName )
, mTargetAttractionPosition( pEvent.mTargetAttractionPosition )
, mStartAttractionPosition( pEvent.mStartAttractionPosition )
, mTargetAttractionForce( pEvent.mTargetAttractionForce )
, mStartAttractionForce( pEvent.mStartAttractionForce )
, mDuration( pEvent.mDuration )
{
    mFinished = false;
    mStarted = false;
}

ChangePointAttractionEvent::ChangePointAttractionEvent( double pTime, const ChangePointAttractionEvent& pEvent )
: event::Event( pTime, pEvent )
, mAttractionName( pEvent.mAttractionName )
, mTargetAttractionPosition( pEvent.mTargetAttractionPosition )
, mStartAttractionPosition( pEvent.mStartAttractionPosition )
, mTargetAttractionForce( pEvent.mTargetAttractionForce )
, mStartAttractionForce( pEvent.mStartAttractionForce )
, mDuration( pEvent.mDuration )
{
    mFinished = false;
    mStarted = false;
}

ChangePointAttractionEvent::~ChangePointAttractionEvent()
{}

event::Event*
ChangePointAttractionEvent::copy() const
{
	return new ChangePointAttractionEvent( *this );
}

event::Event*
ChangePointAttractionEvent::copy( double pTime ) const
{
	return new ChangePointAttractionEvent( pTime, *this );
}

void
ChangePointAttractionEvent::execute() throw (event::EventException)
{
    //std::cout << "ChangePointAttractionEvent::execute()\n";
    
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
            pointAttraction->setAttractionForce(mTargetAttractionForce);
            pointAttraction->setAttractionPosition(mTargetAttractionPosition);
            
            mStarted = true;
            mFinished = true;
            return;
        }
        else
        {
            mStartAttractionPosition = pointAttraction->attractionPosition();
            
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
		mFinished = true;
	}
    
    float attractionForce = mStartAttractionForce + ( mTargetAttractionForce - mStartAttractionForce ) * scale;
    vis2::Vector3f attractionPosition = mStartAttractionPosition + ( mTargetAttractionPosition - mStartAttractionForce ) * scale;
    
    pointAttraction->setAttractionForce(attractionForce);
    pointAttraction->setAttractionPosition(attractionPosition);
}