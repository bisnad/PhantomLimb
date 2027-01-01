/** \file store_creature_settings_event.h
*/

#ifndef _store_creature_settings_event_h_
#define _store_creature_settings_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class StoreCreatureSettingsEvent : public event::Event
	{
	public:
        StoreCreatureSettingsEvent( const base::String& pSettingsName, const base::String& pFileName );
        StoreCreatureSettingsEvent( const StoreCreatureSettingsEvent& pEvent );
		StoreCreatureSettingsEvent( double pTime, const StoreCreatureSettingsEvent& pEvent );
		virtual ~StoreCreatureSettingsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSettingsName;
        base::String mFileName;
	};
};

#endif
