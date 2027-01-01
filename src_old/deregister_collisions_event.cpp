/** \file deregister_collisions_event.cpp
 */


#include "deregister_collisions_event.h"
#include "iso_com_manager.h"
#include "body_simulation.h"

using namespace iso;

DeregisterCollisionsEvent::DeregisterCollisionsEvent( const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName("")
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterCollisionsEvent::DeregisterCollisionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName(pSenderName)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterCollisionsEvent::DeregisterCollisionsEvent( const DeregisterCollisionsEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

DeregisterCollisionsEvent::DeregisterCollisionsEvent( double pTime, const DeregisterCollisionsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

DeregisterCollisionsEvent::~DeregisterCollisionsEvent()
{}

event::Event*
DeregisterCollisionsEvent::copy() const
{
	return new DeregisterCollisionsEvent( *this );
}

event::Event*
DeregisterCollisionsEvent::copy( double pTime ) const
{
	return new DeregisterCollisionsEvent( pTime, *this );
}

void
DeregisterCollisionsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    if(mSenderName.isEmpty() == true )
    {
        //std::cout << "deregister collisions: segment " << mSegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << "\n";
    
        ComManager::get().deregisterCollisions(mSegmentName, mBoundaryName);
    }
    else
    {
        //std::cout << "deregister collisions: sender " << mSenderName.toStdString() << " segment " << mSegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << "\n";
    
        ComManager::get().deregisterCollisions(mSenderName, mSegmentName, mBoundaryName);
    }
	
	mStarted = false;
	mFinished = true;
}