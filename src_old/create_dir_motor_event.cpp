/** \file create_dir_motor_event.cpp
*/

#include "create_dir_motor_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"

using namespace iso;

CreateDirMotorEvent::CreateDirMotorEvent( const base::String& pMotorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, const vis2::Vector3f& pMinDir, const vis2::Vector3f& pMaxDir, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mMotorName( pMotorName )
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

CreateDirMotorEvent::CreateDirMotorEvent( const CreateDirMotorEvent& pEvent )
: event::Event( pEvent )
, mMotorName( pEvent.mMotorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinDir( pEvent.mMinDir )
, mMaxDir( pEvent.mMaxDir )
, mStartMotorEffectScale( pEvent.mStartMotorEffectScale )
, mTargetMotorEffectScale( pEvent.mTargetMotorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateDirMotorEvent::CreateDirMotorEvent( double pTime, const CreateDirMotorEvent& pEvent )
: event::Event( pTime, pEvent )
, mMotorName( pEvent.mMotorName )
, mNeuronName( pEvent.mNeuronName )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mMinDir( pEvent.mMinDir )
, mMaxDir( pEvent.mMaxDir )
, mStartMotorEffectScale( pEvent.mStartMotorEffectScale )
, mTargetMotorEffectScale( pEvent.mTargetMotorEffectScale )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

CreateDirMotorEvent::~CreateDirMotorEvent()
{}

event::Event*
CreateDirMotorEvent::copy() const
{
	return new CreateDirMotorEvent( *this );
}

event::Event*
CreateDirMotorEvent::copy( double pTime ) const
{
	return new CreateDirMotorEvent( pTime, *this );
}

//void
//CreateDirMotorEvent::execute() throw (event::EventException)
//{
//    //std::cout << "CreateDirMotorEvent::execute() begin\n";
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
//    DirMotor* dirMotor = new DirMotor( mMotorName, mNeuronName, mSegmentName, mSpringIndex );
//    
//    dirMotor->setMinDirection(mMinDir);
//    dirMotor->setMaxDirection(mMaxDir);
//	
//	mStarted = false;
//	mFinished = true;
//    
//    //std::cout << "CreateDirMotorEvent::execute() end\n";
//}

void
CreateDirMotorEvent::execute() throw (event::EventException)
{
    //std::cout << "CreateDirMotorEvent::execute() begin\n";
    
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
        
        DirMotor* dirMotor = new DirMotor( mMotorName, mNeuronName, mSegmentName, mSpringIndex );
        dirMotor->setMinDirection(mMinDir);
        dirMotor->setMaxDirection(mMaxDir);
        
        if( mDuration < 0.0 )
        {
            dirMotor->setEffectScale(mTargetMotorEffectScale);
            mFinished = true;
            return;
        }
        else
        {
            dirMotor->setEffectScale(mStartMotorEffectScale);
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
    
    //std::cout << "create dir motor " << mMotorName.toStdString() << " scale " << scale << "\n";
    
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
    
    //std::cout << "CreateDirMotorEvent::execute() end\n";
}
