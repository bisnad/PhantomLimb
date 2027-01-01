/** \file restore_simulation_event.h
*/

#ifndef _restore_simulation_event_h_
#define _restore_simulation_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class RestoreSimulationEvent : public event::Event
	{
	public:
        RestoreSimulationEvent( const base::String& mFileName );
        RestoreSimulationEvent( const RestoreSimulationEvent& pEvent );
		RestoreSimulationEvent( double pTime, const RestoreSimulationEvent& pEvent );
		virtual ~RestoreSimulationEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mFileName;
	};
};


#endif
