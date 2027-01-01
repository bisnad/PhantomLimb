/** \file remove_body_segment_event.h
*/

#ifndef _remove_body_segment_event_h_
#define _remove_body_segment_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class RemoveBodySegmentEvent : public event::Event
	{
	public:
        RemoveBodySegmentEvent( const base::String& pSegmentName, float mDuration = -1.0 );
        RemoveBodySegmentEvent( const RemoveBodySegmentEvent& pEvent );
		RemoveBodySegmentEvent( double pTime, const RemoveBodySegmentEvent& pEvent );
		virtual ~RemoveBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName;
        int mSpringCount;
        
        vis2::Array<float> mStartLengths;
        vis2::Array<float> mStartWidths;
        vis2::Array<float> mStartStiffnesses;
        
        float mTargetLength;
        float mTargetWidth;
        float mTargetStiffness;
        
        double mDuration;
        double mStartTime;
	};
};

#endif

