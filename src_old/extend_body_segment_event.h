/** \file extend_body_segment_event.h
 */

#ifndef _extend_body_segment_event_h_
#define _extend_body_segment_event_h_

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class ExtendBodySegmentEvent : public event::Event
	{
	public:
        ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pDuration );
		ExtendBodySegmentEvent( double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pDuration );
        ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pDuration );
		ExtendBodySegmentEvent( double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pDuration );
        
        ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration );
		ExtendBodySegmentEvent( double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration );
        ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration );
		ExtendBodySegmentEvent( double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration );
        
        ExtendBodySegmentEvent( const ExtendBodySegmentEvent& pEvent );
		ExtendBodySegmentEvent( double pTime, const ExtendBodySegmentEvent& pEvent );
		virtual ~ExtendBodySegmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;		
		void execute() throw (event::EventException);
        
        void setSegmentName( const base::String& pSegmentName );
		
	protected:
        base::String mSegmentName;
        unsigned int mSpringIndex;
		vis2::Vector3f mDirection;
        
        bool mExtendedParameters;
        float mPointMass;
        float mSpringLengthStiffness;
        float mSpringAngleStiffness;
        float mSpringDamping;
        
        float mStartLength;
        float mTargetLength;
        float mStartWidth;
        float mTargetWidth;
        float mStartPrevWidth;
        float mTargetPrevWidth;
        double mDuration;
        double mStartTime;
	};
};

#endif