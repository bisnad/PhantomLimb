/** \file deregister_repulsions_event.h
 */

#ifndef _deregister_repulsions_event_h
#define _deregister_repulsions_event_h

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{
	
	class DeregisterRepulsionsEvent : public event::Event
	{
	public:
        DeregisterRepulsionsEvent( const base::String& pSegmentName, const base::String& pBoundaryName );
        DeregisterRepulsionsEvent( const base::String& pSenderName, const base::String& pSegmentName, const base::String& pBoundaryName );
        DeregisterRepulsionsEvent( const DeregisterRepulsionsEvent& pEvent );
		DeregisterRepulsionsEvent( double pTime, const DeregisterRepulsionsEvent& pEvent );
		virtual ~DeregisterRepulsionsEvent();
		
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
