/** \file save_simulation_event.h
*/

#ifndef _save_simulation_event_h_
#define _save_simulation_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class SaveSimulationEvent : public event::Event
	{
	public:
        SaveSimulationEvent( const base::String& mFileName );
        SaveSimulationEvent( const SaveSimulationEvent& pEvent );
		SaveSimulationEvent( double pTime, const SaveSimulationEvent& pEvent );
		virtual ~SaveSimulationEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mFileName;
	};
};

#endif
