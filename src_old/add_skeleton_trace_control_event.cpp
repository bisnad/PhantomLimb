/** \file add_skeleton_trace_control_event.cpp
*/

#include "add_skeleton_trace_control_event.h"
#include "trace_growth.h"
#include "body_simulation.h"
#include "skeleton.h"

using namespace iso;

AddSkeletonTraceControlEvent::AddSkeletonTraceControlEvent( int pSkeletonId, const base::String& pSkeletonJointName, const base::String& pBodySegmentName, float pGrowthMinDistance, float pGrowthMaxDistance, float pGrowthWidth, double pGrowthDuration, double pGrowthInterval, int pGrowthMaxCount )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSkeletonId(pSkeletonId)
, mSkeletonJointName(pSkeletonJointName)
, mBodySegmentName(pBodySegmentName)
, mGrowthMinDistance(pGrowthMinDistance)
, mGrowthMaxDistance(pGrowthMaxDistance)
, mGrowthWidth(pGrowthWidth)
, mGrowthDuration(pGrowthDuration)
, mGrowthInterval(pGrowthInterval)
, mGrowthMaxCount(pGrowthMaxCount)
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonTraceControlEvent::AddSkeletonTraceControlEvent( const AddSkeletonTraceControlEvent& pEvent )
: event::Event(pEvent)
, mSkeletonId(pEvent.mSkeletonId)
, mSkeletonJointName(pEvent.mSkeletonJointName)
, mBodySegmentName(pEvent.mBodySegmentName)
, mGrowthMinDistance(pEvent.mGrowthMinDistance)
, mGrowthMaxDistance(pEvent.mGrowthMaxDistance)
, mGrowthWidth(pEvent.mGrowthWidth)
, mGrowthDuration(pEvent.mGrowthDuration)
, mGrowthInterval(pEvent.mGrowthInterval)
, mGrowthMaxCount(pEvent.mGrowthMaxCount)
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonTraceControlEvent::AddSkeletonTraceControlEvent( double pTime, const AddSkeletonTraceControlEvent& pEvent )
: event::Event( pTime, pEvent )
, mSkeletonId(pEvent.mSkeletonId)
, mSkeletonJointName(pEvent.mSkeletonJointName)
, mBodySegmentName(pEvent.mBodySegmentName)
, mGrowthMinDistance(pEvent.mGrowthMinDistance)
, mGrowthMaxDistance(pEvent.mGrowthMaxDistance)
, mGrowthWidth(pEvent.mGrowthWidth)
, mGrowthDuration(pEvent.mGrowthDuration)
, mGrowthInterval(pEvent.mGrowthInterval)
, mGrowthMaxCount(pEvent.mGrowthMaxCount)
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonTraceControlEvent::~AddSkeletonTraceControlEvent()
{}

event::Event*
AddSkeletonTraceControlEvent::copy() const
{
	return new AddSkeletonTraceControlEvent( *this );
}

event::Event*
AddSkeletonTraceControlEvent::copy( double pTime ) const
{
	return new AddSkeletonTraceControlEvent( pTime, *this );
}

void
AddSkeletonTraceControlEvent::execute() throw (event::EventException)
{
    //std::cout << "AddSkeletonTraceControlEvent::execute()\n";
    
    mStarted = true;
	mFinished = false;
    
    Skeleton* skeleton = BodySimulation::get().skeleton( mSkeletonId );
    
    if( skeleton == NULL )
    {
        std::cout << "AddSkeletonTraceControlEvent: skeleton " << mSkeletonId << "does not exist\n";
        
        mFinished = true;
        return;
    }
    
    MassPoint3D* skeletonJointPoint = skeleton->getJointPoint(mSkeletonJointName);
    
    if( skeletonJointPoint == NULL )
    {
        std::cout << "AddSkeletonTraceControlEvent: skeleton joint " << mSkeletonJointName.toStdString() << "does not exist\n";
        
        mFinished = true;
        return;
    }
    
    BodySegment* segment = BodySimulation::get().bodySegment(mBodySegmentName);
    
    if( segment == NULL )
    {
        std::cout << "AddSkeletonTraceControlEvent: segment " << mBodySegmentName.toStdString() << "does not exist\n";
        
        mFinished = true;
        return;
    }
    
    SkeletonTraceGrowthControl* traceControl = new SkeletonTraceGrowthControl( mSkeletonId, mSkeletonJointName, mBodySegmentName, mGrowthMinDistance, mGrowthMaxDistance, mGrowthWidth, mGrowthDuration, mGrowthInterval, mGrowthMaxCount );
    traceControl->setActive(true);
    
    TraceGrowthControlManager::get().addTraceControl(traceControl);
    
    mFinished = true;
}
