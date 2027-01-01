/** \file apply_creature_settings_event.cpp
*/

#include "apply_creature_settings_event.h"
#include "simulation_settings.h"

using namespace iso;

ApplyCreatureSettingsEvent::ApplyCreatureSettingsEvent( const base::String& pSettingsName, const base::String& pCreatureName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSettings1Name( pSettingsName )
, mSettings2Name( "" )
, mCreatureName( pCreatureName )
, mMixValue( -1.0 )
{
    mFinished = false;
    mStarted = false;
}

ApplyCreatureSettingsEvent::ApplyCreatureSettingsEvent( const base::String& pSettingsName, const base::String& pCreatureName, float pMixValue )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSettings1Name( pSettingsName )
, mSettings2Name( "" )
, mCreatureName( pCreatureName )
, mMixValue( pMixValue )
{
    mFinished = false;
    mStarted = false;
}

ApplyCreatureSettingsEvent::ApplyCreatureSettingsEvent( const base::String& pSettings1Name, const base::String& pSettings2Name, const base::String& pCreatureName, float pMixValue )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSettings1Name( pSettings1Name )
, mSettings2Name( pSettings2Name )
, mCreatureName( pCreatureName )
, mMixValue( pMixValue )
{
    mFinished = false;
    mStarted = false;
}

ApplyCreatureSettingsEvent::ApplyCreatureSettingsEvent( const ApplyCreatureSettingsEvent& pEvent )
: event::Event( pEvent )
, mSettings1Name( pEvent.mSettings1Name )
, mSettings2Name( pEvent.mSettings2Name )
, mCreatureName( pEvent.mCreatureName )
, mMixValue( pEvent.mMixValue )
{}

ApplyCreatureSettingsEvent::ApplyCreatureSettingsEvent( double pTime, const ApplyCreatureSettingsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSettings1Name( pEvent.mSettings1Name )
, mSettings2Name( pEvent.mSettings2Name )
, mCreatureName( pEvent.mCreatureName )
, mMixValue( pEvent.mMixValue )
{}

ApplyCreatureSettingsEvent::~ApplyCreatureSettingsEvent()
{}

event::Event*
ApplyCreatureSettingsEvent::copy() const
{
	return new ApplyCreatureSettingsEvent( *this );
}

event::Event*
ApplyCreatureSettingsEvent::copy( double pTime ) const
{
	return new ApplyCreatureSettingsEvent( pTime, *this );
}

void
ApplyCreatureSettingsEvent::execute() throw (event::EventException)
{
//    std::cout << "ApplyCreatureSettingsEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
//    std::cout << "mSettings1Name " << mSettings1Name.toStdString() << "\n";
//    std::cout << "mSettings2Name " << mSettings2Name.toStdString() << "\n";
//    std::cout << "mCreatureName " << mCreatureName.toStdString() << "\n";
//    std::cout << "mMixValue " << mMixValue << "\n";
    
    if( mSettings2Name.isEmpty() == true && mMixValue < 0.0 ) SimulationSettingsManager::get().applyCreatureSettings( mSettings1Name, mCreatureName );
    else if( mMixValue >= 0.0 )
    {
        if( mSettings2Name.isEmpty() == true ) SimulationSettingsManager::get().applyCreatureSettings( mSettings1Name, mCreatureName, mMixValue );
        else SimulationSettingsManager::get().applyCreatureSettings( mSettings1Name, mSettings2Name, mCreatureName, mMixValue );
    }
	
	mStarted = false;
	mFinished = true;
    
//    std::cout << "ApplyCreatureSettingsEvent::execute() end\n";
}
