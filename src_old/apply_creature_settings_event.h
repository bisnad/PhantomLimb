/** \file apply_creature_settings_event.h
*/

#ifndef _apply_creature_settings_event_h_
#define _apply_creature_settings_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class ApplyCreatureSettingsEvent : public event::Event
	{
	public:
        ApplyCreatureSettingsEvent( const base::String& pSettingsName, const base::String& pCreatureName );
        ApplyCreatureSettingsEvent( const base::String& pSettingsName, const base::String& pCreatureName, float pMixValue );
        ApplyCreatureSettingsEvent( const base::String& pSettings1Name, const base::String& pSettings2Name, const base::String& pCreatureName, float pMixValue );
        ApplyCreatureSettingsEvent( const ApplyCreatureSettingsEvent& pEvent );
		ApplyCreatureSettingsEvent( double pTime, const ApplyCreatureSettingsEvent& pEvent );
		virtual ~ApplyCreatureSettingsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSettings1Name;
        base::String mSettings2Name;
        base::String mCreatureName;
        float mMixValue;
	};
};

#endif
