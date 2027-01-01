/** \file create_length_motor_event.h
 */

#ifndef _create_length_motor_event_h_
#define _create_length_motor_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
    class CreateLengthMotorEvent : public event::Event
	{
	public:
        CreateLengthMotorEvent( const base::String& pMotorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, float pMinLength, float pMaxLength, float pDuration = -1.0 );
        CreateLengthMotorEvent( const CreateLengthMotorEvent& pEvent );
		CreateLengthMotorEvent( double pTime, const CreateLengthMotorEvent& pEvent );
		virtual ~CreateLengthMotorEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mMotorName;
        base::String mNeuronName;
        base::String mSegmentName;
        unsigned int mSpringIndex;
        float mMinLength;
        float mMaxLength;
        
        float mStartMotorEffectScale;
        float mTargetMotorEffectScale;
        double mDuration;
        double mStartTime;
	};
};

#endif
