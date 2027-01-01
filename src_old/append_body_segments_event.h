/**  append_body_segments_event.h
 */

#ifndef _append_body_segments_event_h_
#define _append_body_segments_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class AppendBodySegmentsEvent : public event::Event
	{
	public:
		AppendBodySegmentsEvent( unsigned int pSegmentIndex1, unsigned int pSegmentIndex2 );
        AppendBodySegmentsEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 );
        AppendBodySegmentsEvent( const AppendBodySegmentsEvent& pEvent );
		AppendBodySegmentsEvent( double pTime, const AppendBodySegmentsEvent& pEvent );
		virtual ~AppendBodySegmentsEvent();
		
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