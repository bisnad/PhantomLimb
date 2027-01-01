/**  add_body_segment_event.h
*/

#ifndef _add_body_segment_event_h_
#define _add_body_segment_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class AddBodySegmentEvent : public event::Event
	{
	public:
		AddBodySegmentEvent( const vis2::Vector3f& pRootPosition, const vis2::Vector3f& pDirection, bool pRootFixed, float pWidth = -1.0, float pDuration = -1.0 );
        AddBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pRootPosition, const vis2::Vector3f& pDirection, bool pRootFixed, float pWidth = -1.0, float pDuration = -1.0  );
        AddBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, const base::String& pPrevSegmentName, int pAttachPointIndex = -1, float pDuration = -1.0  );
        AddBodySegmentEvent( const base::String& pSegmentName, const base::String& pPrevSegmentName, int pAttachPointIndex, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth,float pDuration = -1.0  );
        
        AddBodySegmentEvent( const AddBodySegmentEvent& pEvent );
		AddBodySegmentEvent( double pTime, const AddBodySegmentEvent& pEvent );
		virtual ~AddBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
        void setSegmentName( const base::String& pSegmentName );
        void setPrevSegmentName( const base::String& pPrevSegmentName );
        
	protected:
        base::String mSegmentName;
        base::String mPrevSegmentName;
        int mAttachPointIndex;
        vis2::Vector3f mRootPosition;
        vis2::Vector3f mDirection;
        bool mRootFixed;
        float mWidth;
        float mPrevWidth;
        
        double mDuration;
        double mStartTime;
        float mStartWidth;
        float mTargetWidth;
        float mStartPrevWidth;
        float mTargetPrevWidth;
        float mStartLength;
        float mTargetLength;
        int mFinalAttachmentPointIndex;
	};
};

#endif
