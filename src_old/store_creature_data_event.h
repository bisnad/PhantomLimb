/** \file store_creature_data_event.h
 */

#ifndef _store_creature_data_event_h_
#define _store_creature_data_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class StoreCreatureDataEvent : public event::Event
	{
	public:
        StoreCreatureDataEvent( const base::String& pCreatureName );
        StoreCreatureDataEvent( const StoreCreatureDataEvent& pEvent );
		StoreCreatureDataEvent( double pTime, const StoreCreatureDataEvent& pEvent );
		virtual ~StoreCreatureDataEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mCreatureName;
	};
};

#endif
