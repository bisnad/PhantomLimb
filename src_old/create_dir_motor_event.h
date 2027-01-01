/** \file create_dir_motor_event.h
*/

#ifndef _create_dir_motor_event_h_
#define _create_dir_motor_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
    class CreateDirMotorEvent : public event::Event
	{
	public:
        CreateDirMotorEvent( const base::String& pMotorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, const vis2::Vector3f& pMinDir, const vis2::Vector3f& pMaxDir, float pDuration = -1.0 );
        CreateDirMotorEvent( const CreateDirMotorEvent& pEvent );
		CreateDirMotorEvent( double pTime, const CreateDirMotorEvent& pEvent );
		virtual ~CreateDirMotorEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mMotorName;
        base::String mNeuronName;
        base::String mSegmentName;
        unsigned int mSpringIndex;
        vis2::Vector3f mMinDir;
        vis2::Vector3f mMaxDir;
        
        float mStartMotorEffectScale;
        float mTargetMotorEffectScale;
        double mDuration;
        double mStartTime;
	};
};

#endif
