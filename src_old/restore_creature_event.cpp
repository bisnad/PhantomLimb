/** \file restore_creature_event.cpp
*/

#include "restore_creature_event.h"
#include "serialize_tools.h"

using namespace iso;

RestoreCreatureEvent::RestoreCreatureEvent( const base::String& pCreatureName, const vis2::Vector3f& pPosition, const vis2::Vector3f& pDirection, float pScale, const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mCreatureName( pCreatureName )
, mPosition( pPosition )
, mDirection( pDirection )
, mScale( pScale )
, mFileName( pFileName )
{
    if( mFileName.endsWith(".json") == false ) mFileName.append(".json");
    
    mFinished = false;
    mStarted = false;
}

RestoreCreatureEvent::RestoreCreatureEvent( const RestoreCreatureEvent& pEvent )
: event::Event( pEvent )
, mCreatureName( pEvent.mCreatureName )
, mPosition( pEvent.mPosition )
, mDirection( pEvent.mDirection )
, mScale( pEvent.mScale )
, mFileName( pEvent.mFileName )
{}

RestoreCreatureEvent::RestoreCreatureEvent( double pTime, const RestoreCreatureEvent& pEvent )
: event::Event( pTime, pEvent )
, mCreatureName( pEvent.mCreatureName )
, mPosition( pEvent.mPosition )
, mDirection( pEvent.mDirection )
, mScale( pEvent.mScale )
, mFileName( pEvent.mFileName )
{}

RestoreCreatureEvent::~RestoreCreatureEvent()
{}

event::Event*
RestoreCreatureEvent::copy() const
{
	return new RestoreCreatureEvent( *this );
}

event::Event*
RestoreCreatureEvent::copy( double pTime ) const
{
	return new RestoreCreatureEvent( pTime, *this );
}

void
RestoreCreatureEvent::execute() throw (event::EventException)
{
    //std::cout << "RestoreCreatureEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SerializeTools& serializeTools = SerializeTools::get();
        
        SerializeData creatureData = serializeTools.restore(mFileName);
        serializeTools.deserializeCreature(mCreatureName, mPosition, mDirection, mScale, creatureData);
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "RestoreCreatureEvent::execute() end\n";
}
