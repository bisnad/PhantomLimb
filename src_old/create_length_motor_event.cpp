/** \file create_dir_motor_event.cpp
 */

#include "create_length_motor_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"

using namespace iso;

CreateLengthMotorEvent::CreateLengthMotorEvent( const base::String& pMotorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, float pMinLength, float pMaxLength, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mMotorName( pMotorName )
, mNeuronName( pNeuronName )
, mSegmentName( pSegmentName )
, mSpringIndex( pSpringIndex )
, mMinLength( pMinLength )
, mMaxLength( pMaxLength )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

CreateLengthMotorEvent::CreateLengthMotorEvent( const CreateLengthMotorEvent& pEvent )
: event::Event( pEvent )
, mMotorName( pEvent.mMotorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinLength( pEvent.mMinLength )
, mMaxLength( pEvent.mMaxLength )
, mStartMotorEffectScale( pEvent.mStartMotorEffectScale )
, mTargetMotorEffectScale( pEvent.mTargetMotorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateLengthMotorEvent::CreateLengthMotorEvent( double pTime, const CreateLengthMotorEvent& pEvent )
: event::Event( pTime, pEvent )
, mMotorName( pEvent.mMotorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinLength( pEvent.mMinLength )
, mMaxLength( pEvent.mMaxLength )
, mStartMotorEffectScale( pEvent.mStartMotorEffectScale )
, mTargetMotorEffectScale( pEvent.mTargetMotorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateLengthMotorEvent::~CreateLengthMotorEvent()
{}

event::Event*
CreateLengthMotorEvent::copy() const
{
	return new CreateLengthMotorEvent( *this );
}

event::Event*
CreateLengthMotorEvent::copy( double pTime ) const
{
	return new CreateLengthMotorEvent( pTime, *this );
}

//void
//CreateLengthMotorEvent::execute() throw (event::EventException)
//{
//    //std::cout << "CreateLengthMotorEvent::execute() begin\n";
//    
//    mStarted = true;
//	mFinished = false;
//    
//    Neuron* neuron = NeuralSimulation::get().neuron( mNeuronName );
//    
//    if( neuron == NULL )
//    {
//    	mStarted = false;
//        mFinished = true;
//        
//        return;
//    }
//    
//	BodySegment* segment = BodySimulation::get().bodySegment( mSegmentName );
//    
//    if( segment == NULL )
//    {
//    	mStarted = false;
//        mFinished = true;
//        
//        return;
//    }
//    
//    DirSpring3D* spring = segment->spring( mSpringIndex );
//    
//    
//    if( spring == NULL )
//    {
//    	mStarted = false;
//        mFinished = true;
//        
//        return;
//    }
//    
//    LengthMotor* lengthMotor = new LengthMotor( mMotorName, mNeuronName, mSegmentName, mSpringIndex );
//    
//    lengthMotor->setMinLength(mMinLength);
//    lengthMotor->setMaxLength(mMaxLength);
//	
//	mStarted = false;
//	mFinished = true;
//    
//    //std::cout << "CreateLengthMotorEvent::execute() end\n";
//}

void
CreateLengthMotorEvent::execute() throw (event::EventException)
{
    //std::cout << "CreateLengthMotorEvent::execute() begin\n";
    
    if( mStarted == false )
    {
        mStartMotorEffectScale = 0.0;
        mTargetMotorEffectScale = 1.0;
        mStarted = true;
        mFinished = false;
        
        Neuron* neuron = NeuralSimulation::get().neuron( mNeuronName );
        
        if( neuron == NULL )
        {
            mStarted = false;
            mFinished = true;
            
            return;
        }
        
        BodySegment* segment = BodySimulation::get().bodySegment( mSegmentName );
        
        if( segment == NULL )
        {
            mStarted = false;
            mFinished = true;
            
            return;
        }
        
        DirSpring3D* spring = segment->spring( mSpringIndex );
        
        
        if( spring == NULL )
        {
            mStarted = false;
            mFinished = true;
            
            return;
        }
        
        LengthMotor* lengthMotor = new LengthMotor( mMotorName, mNeuronName, mSegmentName, mSpringIndex );
        lengthMotor->setMinLength(mMinLength);
        lengthMotor->setMaxLength(mMaxLength);
        
        if( mDuration < 0.0 )
        {
            lengthMotor->setEffectScale(mTargetMotorEffectScale);
            mFinished = true;
            return;
        }
        else
        {
            lengthMotor->setEffectScale(mStartMotorEffectScale);
        }
        
        return;
    }

    MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron(mMotorName);
    
    if( motorNeuron == NULL )
    {
        mFinished = true;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    //std::cout << "create length motor " << mMotorName.toStdString() << " scale " << scale << "\n";
    
    if( scale >= 1.0 )
	{
        motorNeuron->setEffectScale(mTargetMotorEffectScale);
        mFinished = true;
        return;
	}
    else
    {
        float motorEffectScale = mStartMotorEffectScale + ( mTargetMotorEffectScale - mStartMotorEffectScale ) * scale;
        motorNeuron->setEffectScale(motorEffectScale);
    }
    
    //std::cout << "CreateLengthMotorEvent::execute() end\n";
}