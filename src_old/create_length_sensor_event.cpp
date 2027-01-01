/** \file create_length_sensor_event.cpp
 */

#include "create_length_sensor_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"

using namespace iso;

CreateLengthSensorEvent::CreateLengthSensorEvent( const base::String& pSensorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, float pMinLength, float pMaxLength, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSensorName( pSensorName )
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

CreateLengthSensorEvent::CreateLengthSensorEvent( const CreateLengthSensorEvent& pEvent )
: event::Event( pEvent )
, mSensorName( pEvent.mSensorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinLength( pEvent.mMinLength )
, mMaxLength( pEvent.mMaxLength )
, mStartSensorEffectScale( pEvent.mStartSensorEffectScale )
, mTargetSensorEffectScale( pEvent.mTargetSensorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateLengthSensorEvent::CreateLengthSensorEvent( double pTime, const CreateLengthSensorEvent& pEvent )
: event::Event( pTime, pEvent )
, mSensorName( pEvent.mSensorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinLength( pEvent.mMinLength )
, mMaxLength( pEvent.mMaxLength )
, mStartSensorEffectScale( pEvent.mStartSensorEffectScale )
, mTargetSensorEffectScale( pEvent.mTargetSensorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateLengthSensorEvent::~CreateLengthSensorEvent()
{}

event::Event*
CreateLengthSensorEvent::copy() const
{
	return new CreateLengthSensorEvent( *this );
}

event::Event*
CreateLengthSensorEvent::copy( double pTime ) const
{
	return new CreateLengthSensorEvent( pTime, *this );
}

//void
//CreateLengthSensorEvent::execute() throw (event::EventException)
//{
//    //std::cout << "CreateDirSensorEvent::execute() begin\n";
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
//    LengthSensor* lengthSensor = new LengthSensor( mSensorName, mNeuronName, mSegmentName, mSpringIndex );
//    
//    lengthSensor->setMinLength(mMinLength);
//    lengthSensor->setMaxLength(mMaxLength);
//	
//	mStarted = false;
//	mFinished = true;
//    
//    //std::cout << "CreateDirSensorEvent::execute() end\n";
//}

void
CreateLengthSensorEvent::execute() throw (event::EventException)
{
    //std::cout << "CreateDirSensorEvent::execute() begin\n";
    
    if( mStarted == false )
    {
        mStartSensorEffectScale = 0.0;
        mTargetSensorEffectScale = 1.0;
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
        
        LengthSensor* lengthSensor = new LengthSensor( mSensorName, mNeuronName, mSegmentName, mSpringIndex );
        
        lengthSensor->setMinLength(mMinLength);
        lengthSensor->setMaxLength(mMaxLength);
        
        if( mDuration < 0.0 )
        {
            lengthSensor->setEffectScale(mTargetSensorEffectScale);
            mFinished = true;
            return;
        }
        else
        {
            lengthSensor->setEffectScale(mStartSensorEffectScale);
        }
        
        return;
    }
    
    SensorNeuron* sensorNeuron = BodySimulation::get().sensorNeuron(mSensorName);
    
    if( sensorNeuron == NULL )
    {
        mFinished = true;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    //std::cout << "create length sensor " << mSensorName.toStdString() << " scale " << scale << "\n";
    
    if( scale >= 1.0 )
	{
        sensorNeuron->setEffectScale(mTargetSensorEffectScale);
        mFinished = true;
        return;
	}
    else
    {
        float sensorEffectScale = mStartSensorEffectScale + ( mTargetSensorEffectScale - mStartSensorEffectScale ) * scale;
        sensorNeuron->setEffectScale(sensorEffectScale);
    }

    
    //std::cout << "CreateDirSensorEvent::execute() end\n";
}
