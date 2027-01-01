/** \file deregister_body_segment_event.cpp
 */

#include "deregister_body_segment_event.h"
#include "iso_com_manager.h"
#include "body_simulation.h"

using namespace iso;

DeregisterBodySegmentEvent::DeregisterBodySegmentEvent( const base::String& pSenderName, unsigned int pSegmentIndex )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName( pSenderName )
, mSegmentIndex( pSegmentIndex )
, mSegmentName("")
{
    mFinished = false;
    mStarted = false;
}

DeregisterBodySegmentEvent::DeregisterBodySegmentEvent( const base::String& pSegmentName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentIndex( -1 )
, mSegmentName(pSegmentName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterBodySegmentEvent::DeregisterBodySegmentEvent( const base::String& pSenderName, const base::String& pSegmentName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName( pSenderName )
, mSegmentIndex( -1 )
, mSegmentName(pSegmentName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterBodySegmentEvent::DeregisterBodySegmentEvent( const DeregisterBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentIndex( pEvent.mSegmentIndex )
, mSegmentName( pEvent.mSegmentName )
{}

DeregisterBodySegmentEvent::DeregisterBodySegmentEvent( double pTime, const DeregisterBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentIndex( pEvent.mSegmentIndex )
, mSegmentName( pEvent.mSegmentName )
{}

DeregisterBodySegmentEvent::~DeregisterBodySegmentEvent()
{}

event::Event*
DeregisterBodySegmentEvent::copy() const
{
	return new DeregisterBodySegmentEvent( *this );
}

event::Event*
DeregisterBodySegmentEvent::copy( double pTime ) const
{
	return new DeregisterBodySegmentEvent( pTime, *this );
}

void
DeregisterBodySegmentEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    BodySegment* bodySegment = NULL;
    
    if( mSegmentIndex >= 0 ) bodySegment = BodySimulation::get().bodySegment(mSegmentIndex);
    else if( mSegmentName.isEmpty() == false ) bodySegment = BodySimulation::get().bodySegment(mSegmentName);
    
    if(bodySegment == NULL)
    {
        mStarted = false;
        mFinished = true;
        
        std::cout << base::String("Register Body Segment Event: Segment index %1 does not exist").arg( mSegmentIndex ).toStdString() << "\n";
        
        return;
        
        //throw(event::EventException( "ERR_EVENT", base::String("Register Body Segment Event: Segment index %1 does not exist").arg( mSegmentIndex ), __FILE__, __FUNCTION__, __LINE__ ));
    }
    
    if( mSenderName.isEmpty() ) ComManager::get().deregisterSegment( mSegmentName );
    else ComManager::get().deregisterSegment( mSenderName, mSegmentName );
	
	mStarted = false;
	mFinished = true;
}