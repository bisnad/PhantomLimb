/** \file set_boundary_repulsion_amount_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#ifndef _set_boundary_repulsion_amount_event_h_
#define _set_boundary_repulsion_amount_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class SetBoundaryRepulsionAmountEvent : public event::Event
	{
	public:
        SetBoundaryRepulsionAmountEvent( const base::String& pName, float pRepulsionAmount, double pDuration = -1.0 );
        SetBoundaryRepulsionAmountEvent( double pTime, const base::String& pName, float pRepulsionAmount, double pDuration = -1.0 );
        SetBoundaryRepulsionAmountEvent( const SetBoundaryRepulsionAmountEvent& pEvent );
		SetBoundaryRepulsionAmountEvent( double pTime, const SetBoundaryRepulsionAmountEvent& pEvent );
		virtual ~SetBoundaryRepulsionAmountEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mBoundaryName;
        float mStartRepulsionAmount;
        float mTargetRepulsionAmount;
        double mDuration;
        double mStartTime;
	};
};

#endif