/** \file fracture_body_segment_event.h
 */

#ifndef _fracture_body_segment_event_h_
#define _fracture_body_segment_event_h_

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{
	
	class FractureBodySegmentEvent : public event::Event
	{
	public:
        FractureBodySegmentEvent( const base::String& pSegmentName1, unsigned int pPosIndex, const base::String& pSegmentName2 );
		FractureBodySegmentEvent( double pTime, const base::String& pSegmentName1, unsigned int pPosIndex, const base::String& pSegmentName2 );
        
		FractureBodySegmentEvent( const FractureBodySegmentEvent& pEvent );
		FractureBodySegmentEvent( double pTime, const FractureBodySegmentEvent& pEvent );
		virtual ~FractureBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;		
		void execute() throw (event::EventException);
		
	protected:
        const base::String mSegmentName1;
		unsigned int mPosIndex;
        const base::String mSegmentName2;
	};
	
};

#endif