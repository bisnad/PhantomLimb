/**  attach_body_segments_event.h
 */

#ifndef _attach_body_segments_event_h_
#define _attach_body_segments_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class AttachBodySegmentsEvent : public event::Event
	{
	public:
		AttachBodySegmentsEvent( unsigned int pSegmentIndex1, unsigned int pSegmentIndex2, int pPointIndex = -1 );
        AttachBodySegmentsEvent( const base::String& pSegmentName1, const base::String& pSegmentName2, int pPointIndex = -1 );
        AttachBodySegmentsEvent( const AttachBodySegmentsEvent& pEvent );
		AttachBodySegmentsEvent( double pTime, const AttachBodySegmentsEvent& pEvent );
		virtual ~AttachBodySegmentsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        int mSegmentIndex1;
        int mSegmentIndex2;
        base::String mSegmentName1;
        base::String mSegmentName2;
        int mPointIndex;
	};
};

#endif