/** \file create_dir_sensor_event.h
 */

#ifndef _create_dir_sensor_event_h_
#define _create_dir_sensor_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
    class CreateDirSensorEvent : public event::Event
	{
	public:
        friend class BodyGrowthConnection;
        
        CreateDirSensorEvent( const base::String& pSensorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, const vis2::Vector3f& pMinDir, const vis2::Vector3f& pMaxDir, float pDuration = -1.0 );
        CreateDirSensorEvent( const CreateDirSensorEvent& pEvent );
		CreateDirSensorEvent( double pTime, const CreateDirSensorEvent& pEvent );
		virtual ~CreateDirSensorEvent();
        
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSensorName;
        base::String mNeuronName;
        base::String mSegmentName;
        unsigned int mSpringIndex;
        vis2::Vector3f mMinDir;
        vis2::Vector3f mMaxDir;
        
        float mStartSensorEffectScale;
        float mTargetSensorEffectScale;
        double mDuration;
        double mStartTime;
	};
};

#endif