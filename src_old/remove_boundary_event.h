/** \file remove_boundary_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _remove_boundary_event_h_
#define _remove_boundary_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class RemoveBoundaryEvent : public event::Event
	{
	public:
        RemoveBoundaryEvent( const base::String& pName );
        RemoveBoundaryEvent( double pTime, const base::String& pName );
        RemoveBoundaryEvent( const RemoveBoundaryEvent& pEvent );
		RemoveBoundaryEvent( double pTime, const RemoveBoundaryEvent& pEvent );
		virtual ~RemoveBoundaryEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        const base::String mBoundaryName;
	};
};

#endif
