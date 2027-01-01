/** \file deregister_repulsions_event.cpp
 */


#include "deregister_repulsions_event.h"
#include "iso_com_manager.h"
#include "body_simulation.h"

using namespace iso;

DeregisterRepulsionsEvent::DeregisterRepulsionsEvent( const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName("")
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterRepulsionsEvent::DeregisterRepulsionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName(pSenderName)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterRepulsionsEvent::DeregisterRepulsionsEvent( const DeregisterRepulsionsEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

DeregisterRepulsionsEvent::DeregisterRepulsionsEvent( double pTime, const DeregisterRepulsionsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

DeregisterRepulsionsEvent::~DeregisterRepulsionsEvent()
{}

event::Event*
DeregisterRepulsionsEvent::copy() const
{
	return new DeregisterRepulsionsEvent( *this );
}

event::Event*
DeregisterRepulsionsEvent::copy( double pTime ) const
{
	return new DeregisterRepulsionsEvent( pTime, *this );
}

void
DeregisterRepulsionsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    if(mSenderName.isEmpty() == true )
    {
        //std::cout << "deregister repulsions: segment " << mSegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << "\n";
        
        ComManager::get().deregisterRepulsions(mSegmentName, mBoundaryName);
    }
    else
    {
        //std::cout << "deregister repulsions: sender " << mSenderName.toStdString() << " segment " << mSegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << "\n";
        
        ComManager::get().deregisterRepulsions(mSenderName, mSegmentName, mBoundaryName);
    }
	
	mStarted = false;
	mFinished = true;
}