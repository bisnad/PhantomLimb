/** \file remove_motor_event.h
 */

#ifndef _remove_motor_event_h_
#define _remove_motor_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
    class RemoveMotorEvent : public event::Event
	{
	public:
        RemoveMotorEvent( const base::String& pMotorName, float pDuration = -1.0 );
        RemoveMotorEvent( const RemoveMotorEvent& pEvent );
		RemoveMotorEvent( double pTime, const RemoveMotorEvent& pEvent );
		virtual ~RemoveMotorEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mMotorName;
        
        float mStartMotorEffectScale;
        float mTargetMotorEffectScale;
        double mDuration;
        double mStartTime;
	};
};

#endif
