/** \file store_creature_data_event.cpp
 */

#include "store_creature_data_event.h"
#include "serialize_tools.h"
#include "simulation_settings.h"

using namespace iso;

StoreCreatureDataEvent::StoreCreatureDataEvent( const base::String& pCreatureName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mCreatureName( pCreatureName )
{
    mFinished = false;
    mStarted = false;
}

StoreCreatureDataEvent::StoreCreatureDataEvent( const StoreCreatureDataEvent& pEvent )
: event::Event( pEvent )
, mCreatureName( pEvent.mCreatureName )
{}

StoreCreatureDataEvent::StoreCreatureDataEvent( double pTime, const StoreCreatureDataEvent& pEvent )
: event::Event( pTime, pEvent )
, mCreatureName( pEvent.mCreatureName )
{}

StoreCreatureDataEvent::~StoreCreatureDataEvent()
{}

event::Event*
StoreCreatureDataEvent::copy() const
{
	return new StoreCreatureDataEvent( *this );
}

event::Event*
StoreCreatureDataEvent::copy( double pTime ) const
{
	return new StoreCreatureDataEvent( pTime, *this );
}

void
StoreCreatureDataEvent::execute() throw (event::EventException)
{
    //std::cout << "StoreCreatureDataEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SimulationSettingsManager::get().storeCreatureData( SimulationData( mCreatureName ) );
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "StoreCreatureDataEvent::execute() end\n";
}
