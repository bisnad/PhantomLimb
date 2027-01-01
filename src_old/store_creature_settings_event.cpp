/** \file store_creature_settings_event.cpp
*/

#include "store_creature_settings_event.h"
#include "serialize_tools.h"
#include "simulation_settings.h"

using namespace iso;

StoreCreatureSettingsEvent::StoreCreatureSettingsEvent( const base::String& pSettingsName, const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSettingsName( pSettingsName )
, mFileName( pFileName )
{
    mFinished = false;
    mStarted = false;
}

StoreCreatureSettingsEvent::StoreCreatureSettingsEvent( const StoreCreatureSettingsEvent& pEvent )
: event::Event( pEvent )
, mSettingsName( pEvent.mSettingsName )
, mFileName( pEvent.mFileName )
{}

StoreCreatureSettingsEvent::StoreCreatureSettingsEvent( double pTime, const StoreCreatureSettingsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSettingsName( pEvent.mSettingsName )
, mFileName( pEvent.mFileName )
{}

StoreCreatureSettingsEvent::~StoreCreatureSettingsEvent()
{}

event::Event*
StoreCreatureSettingsEvent::copy() const
{
	return new StoreCreatureSettingsEvent( *this );
}

event::Event*
StoreCreatureSettingsEvent::copy( double pTime ) const
{
	return new StoreCreatureSettingsEvent( pTime, *this );
}

void
StoreCreatureSettingsEvent::execute() throw (event::EventException)
{
    //std::cout << "StoreCreatureSettingsEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        if( mFileName.endsWith(".json") == true )
        {
            std::cout << "store setings " << mSettingsName.toStdString() << " from file " << mFileName.toStdString() << "\n";
            
            SerializeTools& serializeTools = SerializeTools::get();
            SerializeData serializeData = serializeTools.restore(mFileName);
            
            SimulationSettingsManager::get().storeCreatureSettings( mSettingsName, serializeData);
        }
        else
        {
            base::String creatureName = mFileName;
            SimulationData creatureData(creatureName);
            
            std::cout << "store setings " << mSettingsName.toStdString() << " from creature " << creatureName.toStdString() << "\n";
            
            SimulationSettingsManager::get().storeCreatureSettings( mSettingsName, creatureData );
        }
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "AddSimulationSettingsEvent::execute() end\n";
}
