/** \file register_body_segment_event.cpp
*/

#include "register_body_segment_event.h"
#include "iso_com_manager.h"
#include "body_simulation.h"

using namespace iso;

RegisterBodySegmentEvent::RegisterBodySegmentEvent( const base::String& pSenderName, unsigned int pSegmentIndex )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName( pSenderName )
, mSegmentIndex( pSegmentIndex )
, mSegmentName("")
{
    mFinished = false;
    mStarted = false;
}

RegisterBodySegmentEvent::RegisterBodySegmentEvent( const base::String& pSenderName, const base::String& pSegmentName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName( pSenderName )
, mSegmentIndex( -1 )
, mSegmentName(pSegmentName)
{
    mFinished = false;
    mStarted = false;
}


RegisterBodySegmentEvent::RegisterBodySegmentEvent( const RegisterBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentIndex( pEvent.mSegmentIndex )
, mSegmentName( pEvent.mSegmentName )
{}

RegisterBodySegmentEvent::RegisterBodySegmentEvent( double pTime, const RegisterBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentIndex( pEvent.mSegmentIndex )
, mSegmentName( pEvent.mSegmentName )
{}

RegisterBodySegmentEvent::~RegisterBodySegmentEvent()
{}

event::Event*
RegisterBodySegmentEvent::copy() const
{
	return new RegisterBodySegmentEvent( *this );
}

event::Event*
RegisterBodySegmentEvent::copy( double pTime ) const
{
	return new RegisterBodySegmentEvent( pTime, *this );
}

void
RegisterBodySegmentEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    BodySegment* bodySegment = NULL;
    
    //std::cout << "try to register body segment " << mSegmentName.toStdString() << "\n";
    
    if( mSegmentIndex >= 0 ) bodySegment = BodySimulation::get().bodySegment(mSegmentIndex);
    else if( mSegmentName.isEmpty() == false ) bodySegment = BodySimulation::get().bodySegment(mSegmentName);
    
    //std::cout << "segment " << bodySegment << "\n";
    
    if(bodySegment == NULL)
    {
        mStarted = false;
        mFinished = true;
        
        std::cout <<  base::String("Register Body Segment Event: Segment index %1 does not exist").arg( mSegmentIndex ).toStdString() << "\n";
        
        return;
        
        //throw(event::EventException( "ERR_EVENT", base::String("Register Body Segment Event: Segment index %1 does not exist").arg( mSegmentIndex ), __FILE__, __FUNCTION__, __LINE__ ));
    }
    else ComManager::get().registerSegment( mSenderName, mSegmentName );
	
	mStarted = false;
	mFinished = true;
}