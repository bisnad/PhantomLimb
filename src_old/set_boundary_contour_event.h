/** \file set_boundary_contour_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _set_boundary_contour_event_h_
#define _set_boundary_contour_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_array.h>

namespace iso
{
    class SetBoundaryContourEvent : public event::Event
	{
	public:
        SetBoundaryContourEvent( const base::String& pName, const vis2::Arrayf& pVertices, double pDuration = -1.0 );
        SetBoundaryContourEvent( double pTime, const base::String& pName, const vis2::Arrayf& pVertices, double pDuration = -1.0 );
        SetBoundaryContourEvent( const SetBoundaryContourEvent& pEvent );
		SetBoundaryContourEvent( double pTime, const SetBoundaryContourEvent& pEvent );
		virtual ~SetBoundaryContourEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mBoundaryName;
        vis2::Arrayf mStartBoundaryVertices;
        vis2::Arrayf mTargetBoundaryVertices;
        double mDuration;
        double mStartTime;
	};
};

#endif
