/** \file remove_motor_event.cpp
 */

#include "remove_motor_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"

using namespace iso;

RemoveMotorEvent::RemoveMotorEvent( const base::String& pMotorName, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mMotorName( pMotorName )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

RemoveMotorEvent::RemoveMotorEvent( const RemoveMotorEvent& pEvent )
: event::Event( pEvent )
, mMotorName( pEvent.mMotorName )
, mStartMotorEffectScale( pEvent.mStartMotorEffectScale )
, mTargetMotorEffectScale( pEvent.mTargetMotorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

RemoveMotorEvent::RemoveMotorEvent( double pTime, const RemoveMotorEvent& pEvent )
: event::Event( pTime, pEvent )
, mMotorName( pEvent.mMotorName )
, mStartMotorEffectScale( pEvent.mStartMotorEffectScale )
, mTargetMotorEffectScale( pEvent.mTargetMotorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

RemoveMotorEvent::~RemoveMotorEvent()
{}

event::Event*
RemoveMotorEvent::copy() const
{
	return new RemoveMotorEvent( *this );
}

event::Event*
RemoveMotorEvent::copy( double pTime ) const
{
	return new RemoveMotorEvent( pTime, *this );
}

//void
//RemoveMotorEvent::execute() throw (event::EventException)
//{
//    //std::cout << "RemoveMotorEvent::execute() begin\n";
//    
//    mStarted = true;
//	mFinished = false;
//    
//    MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron(mMotorName);
//    if( motorNeuron != NULL ) delete motorNeuron;
//	
//	mStarted = false;
//	mFinished = true;
//    
//    //std::cout << "RemoveMotorEvent::execute() end\n";
//}

void
RemoveMotorEvent::execute() throw (event::EventException)
{
    //std::cout << "RemoveMotorEvent::execute() begin\n";
    
    MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron(mMotorName);
    
    if( motorNeuron == NULL )
    {
        mFinished = true;
        return;
    }
    
    if( mStarted == false )
    {
        mStartMotorEffectScale = motorNeuron->effectScale();
        mTargetMotorEffectScale = 0.0;
        mStarted = true;
        mFinished = false;
        
        if( mDuration < 0.0 )
        {
            delete motorNeuron;
            mFinished = true;
            return;
        }
        
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    //std::cout << "remove motor " << mMotorName.toStdString() << " scale " << scale << "\n";
    
    if( scale >= 1.0 )
	{
        delete motorNeuron;
        mFinished = true;
        return;
	}
    else
    {
        float motorEffectScale = mStartMotorEffectScale + ( mTargetMotorEffectScale - mStartMotorEffectScale ) * scale;
        motorNeuron->setEffectScale(motorEffectScale);
    }
    
    //std::cout << "RemoveMotorEvent::execute() end\n";
}


