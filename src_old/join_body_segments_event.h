/**  join_body_segments_event.h
 */

#ifndef _join_body_segments_event_h_
#define _join_body_segments_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class JoinBodySegmentsEvent : public event::Event
	{
	public:
		JoinBodySegmentsEvent( unsigned int pSegmentIndex1, unsigned int pSegmentIndex2 );
        JoinBodySegmentsEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 );
        JoinBodySegmentsEvent( const JoinBodySegmentsEvent& pEvent );
		JoinBodySegmentsEvent( double pTime, const JoinBodySegmentsEvent& pEvent );
		virtual ~JoinBodySegmentsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        int mSegmentIndex1;
        int mSegmentIndex2;
        base::String mSegmentName1;
        base::String mSegmentName2;
	};
};

#endif