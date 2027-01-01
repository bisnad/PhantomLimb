/** \file restore_simulation_event.cpp
*/

#include "restore_simulation_event.h"
#include "serialize_tools.h"

using namespace iso;

RestoreSimulationEvent::RestoreSimulationEvent( const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mFileName( pFileName )
{
    if( mFileName.endsWith(".json") == false ) mFileName.append(".json");
    
    mFinished = false;
    mStarted = false;
}

RestoreSimulationEvent::RestoreSimulationEvent( const RestoreSimulationEvent& pEvent )
: event::Event( pEvent )
, mFileName( pEvent.mFileName )
{}

RestoreSimulationEvent::RestoreSimulationEvent( double pTime, const RestoreSimulationEvent& pEvent )
: event::Event( pTime, pEvent )
, mFileName( pEvent.mFileName )
{}

RestoreSimulationEvent::~RestoreSimulationEvent()
{}

event::Event*
RestoreSimulationEvent::copy() const
{
	return new RestoreSimulationEvent( *this );
}

event::Event*
RestoreSimulationEvent::copy( double pTime ) const
{
	return new RestoreSimulationEvent( pTime, *this );
}

void
RestoreSimulationEvent::execute() throw (event::EventException)
{
    //std::cout << "RestoreSimulationEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SerializeTools& serializeTools = SerializeTools::get();
        
        SerializeData simData = serializeTools.restore(mFileName);
        serializeTools.deserializeSimulation(simData);
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "RestoreSimulationEvent::execute() end\n";
}
