/** \file remove_sensor_event.cpp
 */

#include "remove_sensor_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"

using namespace iso;

RemoveSensorEvent::RemoveSensorEvent( const base::String& pSensorName, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSensorName( pSensorName )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

RemoveSensorEvent::RemoveSensorEvent( const RemoveSensorEvent& pEvent )
: event::Event( pEvent )
, mSensorName( pEvent.mSensorName )
, mStartSensorEffectScale( pEvent.mStartSensorEffectScale )
, mTargetSensorEffectScale( pEvent.mTargetSensorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

RemoveSensorEvent::RemoveSensorEvent( double pTime, const RemoveSensorEvent& pEvent )
: event::Event( pTime, pEvent )
, mSensorName( pEvent.mSensorName )
, mStartSensorEffectScale( pEvent.mStartSensorEffectScale )
, mTargetSensorEffectScale( pEvent.mTargetSensorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

RemoveSensorEvent::~RemoveSensorEvent()
{}

event::Event*
RemoveSensorEvent::copy() const
{
	return new RemoveSensorEvent( *this );
}

event::Event*
RemoveSensorEvent::copy( double pTime ) const
{
	return new RemoveSensorEvent( pTime, *this );
}

//void
//RemoveSensorEvent::execute() throw (event::EventException)
//{
//    //std::cout << "RemoveSensorEvent::execute() begin\n";
//    
//    mStarted = true;
//	mFinished = false;
//    
//    SensorNeuron* sensorNeuron = BodySimulation::get().sensorNeuron(mSensorName);
//    
//    if( sensorNeuron != NULL ) delete sensorNeuron;
//	
//	mStarted = false;
//	mFinished = true;
//    
//    //std::cout << "RemoveSensorEvent::execute() end\n";
//}

void
RemoveSensorEvent::execute() throw (event::EventException)
{
    //std::cout << "RemoveSensorEvent::execute() begin\n";
    
    SensorNeuron* sensorNeuron = BodySimulation::get().sensorNeuron(mSensorName);
    
    if( sensorNeuron == NULL )
    {
        mFinished = true;
        return;
    }
    
    if( mStarted == false )
    {
        mStartSensorEffectScale = sensorNeuron->effectScale();
        mTargetSensorEffectScale = 0.0;
        mStarted = true;
        mFinished = false;
        
        if( mDuration < 0.0 )
        {
            delete sensorNeuron;
            mFinished = true;
            return;
        }
        
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    std::cout << "remove sensor " << mSensorName.toStdString() << " scale " << scale << "\n";
    
    if( scale >= 1.0 )
	{
        delete sensorNeuron;
        mFinished = true;
        return;
	}
    else
    {
        float sensorEffectScale = mStartSensorEffectScale + ( mTargetSensorEffectScale - mStartSensorEffectScale ) * scale;
        sensorNeuron->setEffectScale(sensorEffectScale);
    }
    
    //std::cout << "RemoveSensorEvent::execute() end\n";
}
