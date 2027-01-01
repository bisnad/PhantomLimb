/** \file register_collisions_event.h
 */

#ifndef _register_collisions_event_h
#define _register_collisions_event_h

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{
	
	class RegisterCollisionsEvent : public event::Event
	{
	public:
        RegisterCollisionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName );
        RegisterCollisionsEvent( const RegisterCollisionsEvent& pEvent );
		RegisterCollisionsEvent( double pTime, const RegisterCollisionsEvent& pEvent );
		virtual ~RegisterCollisionsEvent();
		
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
