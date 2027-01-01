/** \file register_collisions_event.cpp
 */


#include "register_collisions_event.h"
#include "iso_com_manager.h"
#include "body_simulation.h"

using namespace iso;

RegisterCollisionsEvent::RegisterCollisionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName(pSenderName)
, mSegmentName(pSegmentName)
, mBoundaryName(pBoundaryName)
{
    mFinished = false;
    mStarted = false;
}

RegisterCollisionsEvent::RegisterCollisionsEvent( const RegisterCollisionsEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

RegisterCollisionsEvent::RegisterCollisionsEvent( double pTime, const RegisterCollisionsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mSegmentName( pEvent.mSegmentName )
, mBoundaryName( pEvent.mBoundaryName )
{
    mFinished = false;
    mStarted = false;
}

RegisterCollisionsEvent::~RegisterCollisionsEvent()
{}

event::Event*
RegisterCollisionsEvent::copy() const
{
	return new RegisterCollisionsEvent( *this );
}

event::Event*
RegisterCollisionsEvent::copy( double pTime ) const
{
	return new RegisterCollisionsEvent( pTime, *this );
}

void
RegisterCollisionsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    //std::cout << "register collisions: sender " << mSenderName.toStdString() << " segment " << mSegmentName.toStdString() << " boundary " << mBoundaryName.toStdString() << "\n";
    
    ComManager::get().registerCollisions(mSenderName, mSegmentName, mBoundaryName);
	
	mStarted = false;
	mFinished = true;
}