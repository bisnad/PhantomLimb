/** \file register_body_segment_event.h
*/

#ifndef _register_body_segment_event_h_
#define _register_body_segment_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class RegisterBodySegmentEvent : public event::Event
	{
	public:
		RegisterBodySegmentEvent( const base::String& pSenderName, unsigned int pSegmentIndex );
        RegisterBodySegmentEvent( const base::String& pSenderName, const base::String& pSegmentName );
        RegisterBodySegmentEvent( const RegisterBodySegmentEvent& pEvent );
		RegisterBodySegmentEvent( double pTime, const RegisterBodySegmentEvent& pEvent );
		virtual ~RegisterBodySegmentEvent();
		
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
