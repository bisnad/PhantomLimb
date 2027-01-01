/** \file create_dir_sensor_event.cpp
 */

#include "create_dir_sensor_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"

using namespace iso;

CreateDirSensorEvent::CreateDirSensorEvent( const base::String& pSensorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, const vis2::Vector3f& pMinDir, const vis2::Vector3f& pMaxDir, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSensorName( pSensorName )
, mNeuronName( pNeuronName )
, mSegmentName( pSegmentName )
, mSpringIndex( pSpringIndex )
, mMinDir( pMinDir )
, mMaxDir( pMaxDir )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

CreateDirSensorEvent::CreateDirSensorEvent( const CreateDirSensorEvent& pEvent )
: event::Event( pEvent )
, mSensorName( pEvent.mSensorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinDir( pEvent.mMinDir )
, mMaxDir( pEvent.mMaxDir )
, mStartSensorEffectScale( pEvent.mStartSensorEffectScale )
, mTargetSensorEffectScale( pEvent.mTargetSensorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateDirSensorEvent::CreateDirSensorEvent( double pTime, const CreateDirSensorEvent& pEvent )
: event::Event( pTime, pEvent )
, mSensorName( pEvent.mSensorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinDir( pEvent.mMinDir )
, mMaxDir( pEvent.mMaxDir )
, mStartSensorEffectScale( pEvent.mStartSensorEffectScale )
, mTargetSensorEffectScale( pEvent.mTargetSensorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateDirSensorEvent::~CreateDirSensorEvent()
{}

event::Event*
CreateDirSensorEvent::copy() const
{
	return new CreateDirSensorEvent( *this );
}

event::Event*
CreateDirSensorEvent::copy( double pTime ) const
{
	return new CreateDirSensorEvent( pTime, *this );
}

//void
//CreateDirSensorEvent::execute() throw (event::EventException)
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
//    DirSensor* dirSensor = new DirSensor( mSensorName, mNeuronName, mSegmentName, mSpringIndex );
//    
//    dirSensor->setMinDirection(mMinDir);
//    dirSensor->setMaxDirection(mMaxDir);
//	
//	mStarted = false;
//	mFinished = true;
//    
//    //std::cout << "CreateDirSensorEvent::execute() end\n";
//}

void
CreateDirSensorEvent::execute() throw (event::EventException)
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
        
        DirSensor* dirSensor = new DirSensor( mSensorName, mNeuronName, mSegmentName, mSpringIndex );
        
        dirSensor->setMinDirection(mMinDir);
        dirSensor->setMaxDirection(mMaxDir);
        
        if( mDuration < 0.0 )
        {
            dirSensor->setEffectScale(mTargetSensorEffectScale);
            mFinished = true;
            return;
        }
        else
        {
            dirSensor->setEffectScale(mStartSensorEffectScale);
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
    
    //std::cout << "create dir sensor " << mSensorName.toStdString() << " scale " << scale << "\n";
    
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