/** \file deregister_collisions_event.h
 */

#ifndef _deregister_collisions_event_h
#define _deregister_collisions_event_h

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{
	
	class DeregisterCollisionsEvent : public event::Event
	{
	public:
        DeregisterCollisionsEvent( const base::String& pSegmentName, const base::String& pBoundaryName );
        DeregisterCollisionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName );
        DeregisterCollisionsEvent( const DeregisterCollisionsEvent& pEvent );
		DeregisterCollisionsEvent( double pTime, const DeregisterCollisionsEvent& pEvent );
		virtual ~DeregisterCollisionsEvent();
		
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
