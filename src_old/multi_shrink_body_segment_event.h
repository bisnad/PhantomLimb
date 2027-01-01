/** \file multi_shrink_body_segment_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 10/10/14.
//
*/

#ifndef _multi_shrink_body_segment_event_h_
#define _multi_shrink_body_segment_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	class MultiShrinkBodySegmentEvent : public event::Event
	{
	public:
        MultiShrinkBodySegmentEvent( const base::String& pSegmentName, int pSpringCount, float pDuration );
		MultiShrinkBodySegmentEvent( double pTime, const base::String& pSegmentName, int pSpringCount, float pDuration );
        MultiShrinkBodySegmentEvent( const base::String& pSegmentName, int pSpringCount, float pWidth, float pDuration );
		MultiShrinkBodySegmentEvent( double pTime, const base::String& pSegmentName, int pSpringCount, float pWidth, float pDuration );
        
        MultiShrinkBodySegmentEvent( const MultiShrinkBodySegmentEvent& pEvent );
		MultiShrinkBodySegmentEvent( double pTime, const MultiShrinkBodySegmentEvent& pEvent );
		virtual ~MultiShrinkBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName;
        int mSpringCount;
		vis2::Vector3f mDirection;
        
        vis2::Arrayf mStartLengths;
        float mTargetLength;
        vis2::Arrayf mStartWidths;
        float mTargetWidth;
        vis2::Arrayf mStartStiffnesses;
        float mTargetStiffness;
        double mDuration;
        double mStartTime;
	};
};



#endif
