/** \file shrink_body_segment_event.h
*/

#ifndef _shrink_body_segment_event_h_
#define _shrink_body_segment_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	class ShrinkBodySegmentEvent : public event::Event
	{
	public:
        ShrinkBodySegmentEvent( const base::String& pSegmentName, float pDuration );
		ShrinkBodySegmentEvent( double pTime, const base::String& pSegmentName, float pDuration );
        ShrinkBodySegmentEvent( const base::String& pSegmentName, float pWidth, float pDuration );
		ShrinkBodySegmentEvent( double pTime, const base::String& pSegmentName, float pWidth, float pDuration );        
        
        ShrinkBodySegmentEvent( const ShrinkBodySegmentEvent& pEvent );
		ShrinkBodySegmentEvent( double pTime, const ShrinkBodySegmentEvent& pEvent );
		virtual ~ShrinkBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName;
        unsigned int mSpringIndex;
		vis2::Vector3f mDirection;
        
        float mStartLength;
        float mTargetLength;
        float mStartWidth;
        float mTargetWidth;
        float mStartStiffness;
        float mTargetStiffness;
        double mDuration;
        double mStartTime;
	};
};


#endif
