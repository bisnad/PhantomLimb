/** \file detach_body_segments_event.h
*/

#ifndef _detach_body_segments_event_h_
#define _detach_body_segments_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class DetachBodySegmentsEvent : public event::Event
	{
	public:
        DetachBodySegmentsEvent( const base::String& pSegmentName1 );
        DetachBodySegmentsEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 );
        DetachBodySegmentsEvent( const DetachBodySegmentsEvent& pEvent );
		DetachBodySegmentsEvent( double pTime, const DetachBodySegmentsEvent& pEvent );
		virtual ~DetachBodySegmentsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName1;
        base::String mSegmentName2;
	};
};


#endif
