/** \file remove_sensor_event.h
 */

#ifndef _remove_sensor_event_h_
#define _remove_sensor_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
    class RemoveSensorEvent : public event::Event
	{
	public:
        RemoveSensorEvent( const base::String& mSensorName, float pDuration = -1.0 );
        RemoveSensorEvent( const RemoveSensorEvent& pEvent );
		RemoveSensorEvent( double pTime, const RemoveSensorEvent& pEvent );
		virtual ~RemoveSensorEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSensorName;
        
        float mStartSensorEffectScale;
        float mTargetSensorEffectScale;
        double mDuration;
        double mStartTime;
	};
};

#endif
