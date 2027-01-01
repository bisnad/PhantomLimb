/** \file add_boundary_assignment_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _add_boundary_assignment_event_h_
#define _add_boundary_assignment_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class AddBoundaryAssignmentEvent : public event::Event
	{
	public:
        AddBoundaryAssignmentEvent( const base::String& pSegmentName, const base::String& pBoundaryName );
        AddBoundaryAssignmentEvent( double pTime, const base::String& pSegmentName, const base::String& pBoundaryName );
        AddBoundaryAssignmentEvent( const AddBoundaryAssignmentEvent& pEvent );
		AddBoundaryAssignmentEvent( double pTime, const AddBoundaryAssignmentEvent& pEvent );
		virtual ~AddBoundaryAssignmentEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName;
        base::String mBoundaryName;
	};
};

#endif
