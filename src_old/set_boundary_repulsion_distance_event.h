/** \file set_boundary_repulsion_distance_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _set_boundary_repulsion_distance_event_h_
#define _set_boundary_repulsion_distance_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class SetBoundaryRepulsionDistanceEvent : public event::Event
	{
	public:
        SetBoundaryRepulsionDistanceEvent( const base::String& pName, float pRepulsionDistance, double pDuration = -1.0 );
        SetBoundaryRepulsionDistanceEvent( double pTime, const base::String& pName, float pRepulsionDistance, double pDuration = -1.0 );
        SetBoundaryRepulsionDistanceEvent( const SetBoundaryRepulsionDistanceEvent& pEvent );
		SetBoundaryRepulsionDistanceEvent( double pTime, const SetBoundaryRepulsionDistanceEvent& pEvent );
		virtual ~SetBoundaryRepulsionDistanceEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mBoundaryName;
        float mStartRepulsionDistance;
        float mTargetRepulsionDistance;
        double mDuration;
        double mStartTime;
	};
};

#endif
