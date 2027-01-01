#include "register_repulsions_event.h"
#include "iso_com_manager.h"
#include "body_simulation.h"

using namespace iso;

RegisterRepulsionsEvent::RegisterRepulsionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName(pSenderName)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RegisterRepulsionsEvent::RegisterRepulsionsEvent( const RegisterRepulsionsEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

RegisterRepulsionsEvent::RegisterRepulsionsEvent( double pTime, const RegisterRepulsionsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

RegisterRepulsionsEvent::~RegisterRepulsionsEvent()
{}

event::Event*
RegisterRepulsionsEvent::copy() const
{
	return new RegisterRepulsionsEvent( *this );
}

event::Event*
RegisterRepulsionsEvent::copy( double pTime ) const
{
	return new RegisterRepulsionsEvent( pTime, *this );
}

void
RegisterRepulsionsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    //std::cout << "register repulsions: sender " << mSenderName.toStdString() << " segment " << mSegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << "\n";
    
    ComManager::get().registerRepulsions(mSenderName, mSegmentName, mBoundaryName);
	
	mStarted = false;
	mFinished = true;
}