/** \file add_boundary_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _add_boundary_event_h_
#define _add_boundary_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include "Boundary.h"

namespace iso
{
    class AddBoundaryEvent : public event::Event
	{
	public:
        AddBoundaryEvent( const base::String& pName, const vis2::Arrayf& pVertices, bool pOutsideBoundary );
        AddBoundaryEvent( double pTime, const base::String& pName, const vis2::Arrayf& pVertices, bool pOutsideBoundary );
        AddBoundaryEvent( const AddBoundaryEvent& pEvent );
		AddBoundaryEvent( double pTime, const AddBoundaryEvent& pEvent );
		virtual ~AddBoundaryEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        const base::String mBoundaryName;
        const vis2::Arrayf mBoundaryVertices;
        bool mOutsideBoundary;
	};
};

#endif
