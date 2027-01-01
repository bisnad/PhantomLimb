/** \file set_boundary_depth_event.h
*/

#ifndef _set_boundary_depth_event_h_
#define _set_boundary_depth_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{
    class SetBoundaryDepthEvent : public event::Event
	{
	public:
        SetBoundaryDepthEvent( const base::String& pName, const vis2::Vector2f& pDepth, double pDuration = -1.0 );
        SetBoundaryDepthEvent( double pTime, const base::String& pName, const vis2::Vector2f& pDepth, double pDuration = -1.0 );
        SetBoundaryDepthEvent( const SetBoundaryDepthEvent& pEvent );
		SetBoundaryDepthEvent( double pTime, const SetBoundaryDepthEvent& pEvent );
		virtual ~SetBoundaryDepthEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mBoundaryName;
        vis2::Vector2f mStartDepth;
        vis2::Vector2f mTargetDepth;
        double mDuration;
        double mStartTime;
	};
};

#endif
