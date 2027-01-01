/** \file save_simulation_event.cpp
*/

#include "save_simulation_event.h"
#include "serialize_tools.h"

using namespace iso;

SaveSimulationEvent::SaveSimulationEvent( const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mFileName( pFileName )
{
    if( mFileName.endsWith(".json") == false ) mFileName.append(".json");
    
    mFinished = false;
    mStarted = false;
}

SaveSimulationEvent::SaveSimulationEvent( const SaveSimulationEvent& pEvent )
: event::Event( pEvent )
, mFileName( pEvent.mFileName )
{}

SaveSimulationEvent::SaveSimulationEvent( double pTime, const SaveSimulationEvent& pEvent )
: event::Event( pTime, pEvent )
, mFileName( pEvent.mFileName )
{}

SaveSimulationEvent::~SaveSimulationEvent()
{}

event::Event*
SaveSimulationEvent::copy() const
{
	return new SaveSimulationEvent( *this );
}

event::Event*
SaveSimulationEvent::copy( double pTime ) const
{
	return new SaveSimulationEvent( pTime, *this );
}

void
SaveSimulationEvent::execute() throw (event::EventException)
{
    //std::cout << "SaveSimulationEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SerializeTools& serializeTools = SerializeTools::get();
        
        SerializeData simData = serializeTools.serializeSimulation();
        serializeTools.save(simData, mFileName);
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "SaveSimulationEvent::execute() end\n";
}
