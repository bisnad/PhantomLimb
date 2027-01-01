/** \file remove_boundary_assignment_event.h
//
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _remove_boundary_assignment_event_h_
#define _remove_boundary_assignment_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class RemoveBoundaryAssignmentEvent : public event::Event
	{
	public:
        RemoveBoundaryAssignmentEvent( const base::String& pSegmentName, const base::String& pBoundaryName );
        RemoveBoundaryAssignmentEvent( double pTime, const base::String& pSegmentName, const base::String& pBoundaryName );
        RemoveBoundaryAssignmentEvent( const RemoveBoundaryAssignmentEvent& pEvent );
		RemoveBoundaryAssignmentEvent( double pTime, const RemoveBoundaryAssignmentEvent& pEvent );
		virtual ~RemoveBoundaryAssignmentEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName;
        base::String mBoundaryName;
	};
};

#endif