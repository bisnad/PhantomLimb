/** \file save_creature_event.cpp
*/

#include "save_creature_event.h"
#include "serialize_tools.h"

using namespace iso;

SaveCreatureEvent::SaveCreatureEvent( const base::String& pSegmentName, const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mFileName( pFileName )
{
    if( mFileName.endsWith(".json") == false ) mFileName.append(".json");
    
    mFinished = false;
    mStarted = false;
}

SaveCreatureEvent::SaveCreatureEvent( const SaveCreatureEvent& pEvent )
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mFileName( pEvent.mFileName )
{}

SaveCreatureEvent::SaveCreatureEvent( double pTime, const SaveCreatureEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mFileName( pEvent.mFileName )
{}

SaveCreatureEvent::~SaveCreatureEvent()
{}

event::Event*
SaveCreatureEvent::copy() const
{
	return new SaveCreatureEvent( *this );
}

event::Event*
SaveCreatureEvent::copy( double pTime ) const
{
	return new SaveCreatureEvent( pTime, *this );
}

void
SaveCreatureEvent::execute() throw (event::EventException)
{
    //std::cout << "SaveCreatureEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SerializeTools& serializeTools = SerializeTools::get();
        
        SerializeData creatureData = serializeTools.serializeCreature(mSegmentName);
        serializeTools.save(creatureData, mFileName);
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "SaveCreatureEvent::execute() end\n";
}
