/** \file deregister_body_segment_event.h
 */

#ifndef _deregister_body_segment_event_h_
#define _deregister_body_segment_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class DeregisterBodySegmentEvent : public event::Event
	{
	public:
		DeregisterBodySegmentEvent( const base::String& pSenderName, unsigned int pSegmentIndex );
        DeregisterBodySegmentEvent( const base::String& pSegmentName );
        DeregisterBodySegmentEvent( const base::String& pSenderName, const base::String& pSegmentName );
        DeregisterBodySegmentEvent( const DeregisterBodySegmentEvent& pEvent );
		DeregisterBodySegmentEvent( double pTime, const DeregisterBodySegmentEvent& pEvent );
		virtual ~DeregisterBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSenderName;
        int mSegmentIndex;
        base::String mSegmentName;
	};
};

#endif
