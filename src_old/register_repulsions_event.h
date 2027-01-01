/** \file register_repulsions_event.h
 */

#ifndef _register_repulsions_event_h
#define _register_repulsions_event_h

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{
	
	class RegisterRepulsionsEvent : public event::Event
	{
	public:
        RegisterRepulsionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName );
        RegisterRepulsionsEvent( const RegisterRepulsionsEvent& pEvent );
		RegisterRepulsionsEvent( double pTime, const RegisterRepulsionsEvent& pEvent );
		virtual ~RegisterRepulsionsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSenderName;
        base::String mSegmentName;
        base::String mBoundaryName;
	};
};


#endif
