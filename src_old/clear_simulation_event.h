/** \file clear_simulation_event.h
 */

#ifndef _clear_simulation_event_h_
#define _clear_simulation_event_h_

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class ClearSimulationEvent : public event::Event
	{
	public:
		ClearSimulationEvent();
        ClearSimulationEvent( double pTime );
        ClearSimulationEvent( const ClearSimulationEvent& pEvent );
		ClearSimulationEvent( double pTime, const ClearSimulationEvent& pEvent );
		virtual ~ClearSimulationEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
	};
};

#endif