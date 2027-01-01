/** \file create_length_sensor_event.h
 */

#ifndef _create_length_sensor_event_h_
#define _create_length_sensor_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
    class CreateLengthSensorEvent : public event::Event
	{
	public:
        CreateLengthSensorEvent( const base::String& pSensorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, float pMinLength, float pMaxLength, float pDuration );
        CreateLengthSensorEvent( const CreateLengthSensorEvent& pEvent );
		CreateLengthSensorEvent( double pTime, const CreateLengthSensorEvent& pEvent );
		virtual ~CreateLengthSensorEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSensorName;
        base::String mNeuronName;
        base::String mSegmentName;
        unsigned int mSpringIndex;
        float mMinLength;
        float mMaxLength;
        
        float mStartSensorEffectScale;
        float mTargetSensorEffectScale;
        double mDuration;
        double mStartTime;
	};
};

#endif