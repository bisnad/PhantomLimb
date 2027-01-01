/** \remove add_point_attraction_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/22/14.
//
*/

#include "add_point_attraction_event.h"
#include "body_simulation.h"

using namespace iso;

AddPointAttractionEvent::AddPointAttractionEvent( const base::String& pAttractionName, const base::String& pSegmentName, unsigned int pMassPointIndex, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mAttractionName( pAttractionName )
, mSegmentName(pSegmentName)
, mMassPointIndex( pMassPointIndex )
, mAttractionPosition( pAttractionPosition )
, mTargetAttractionForce( pAttractionForce )
, mStartAttractionForce( 0.0 )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

AddPointAttractionEvent::AddPointAttractionEvent( double pTime, const base::String& pAttractionName, const base::String& pSegmentName, unsigned int pMassPointIndex, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mAttractionName( pAttractionName )
, mSegmentName(pSegmentName)
, mMassPointIndex( pMassPointIndex )
, mAttractionPosition( pAttractionPosition )
, mTargetAttractionForce( pAttractionForce )
, mStartAttractionForce( 0.0 )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

AddPointAttractionEvent::AddPointAttractionEvent( const AddPointAttractionEvent& pEvent )
: event::Event( pEvent )
, mAttractionName( pEvent.mAttractionName )
, mSegmentName(pEvent.mSegmentName)
, mMassPointIndex( pEvent.mMassPointIndex )
, mAttractionPosition( pEvent.mAttractionPosition )
, mTargetAttractionForce( pEvent.mTargetAttractionForce )
, mStartAttractionForce( pEvent.mStartAttractionForce )
, mDuration( pEvent.mDuration )
{
    mFinished = false;
    mStarted = false;
}

AddPointAttractionEvent::AddPointAttractionEvent( double pTime, const AddPointAttractionEvent& pEvent )
: event::Event( pTime, pEvent )
, mAttractionName( pEvent.mAttractionName )
, mSegmentName(pEvent.mSegmentName)
, mMassPointIndex( pEvent.mMassPointIndex )
, mAttractionPosition( pEvent.mAttractionPosition )
, mTargetAttractionForce( pEvent.mTargetAttractionForce )
, mStartAttractionForce( pEvent.mStartAttractionForce )
, mDuration( pEvent.mDuration )
{
    mFinished = false;
    mStarted = false;
}

AddPointAttractionEvent::~AddPointAttractionEvent()
{}

event::Event*
AddPointAttractionEvent::copy() const
{
	return new AddPointAttractionEvent( *this );
}

event::Event*
AddPointAttractionEvent::copy( double pTime ) const
{
	return new AddPointAttractionEvent( pTime, *this );
}

void
AddPointAttractionEvent::execute() throw (event::EventException)
{
    std::cout << "AddPointAttractionEvent::execute()\n";
    
    //std::cout << "started " << mStarted << " finished " << mFinished << "\n";
    
    BodySegment* bodySegment = BodySimulation::get().bodySegment(mSegmentName);
    
    std::cout << "bodySegment " << bodySegment << "\n";
    
    if( bodySegment == NULL )
    {
        mFinished = true;
        return;
    }
    
//    std::cout << "beep1\n";
    
    const QVector<DirSpring3D*>& segmentSprings = bodySegment->springs();
    int springCount = segmentSprings.size();
    if(springCount == 0 || mMassPointIndex > springCount)
    {
        mFinished = true;
        return;
    }
    
//    std::cout << "beep2\n";
    
    BodySimulation& bodySim = BodySimulation::get();
    PointAttraction* pointAttraction = NULL;
    
    // check if point attraction with this name already ex
    pointAttraction = bodySim.pointAttraction(mAttractionName);
    
    if( mStarted == false )
    {
        if( mDuration <= 0.0 )
        {
            if( pointAttraction == NULL )
            {
                pointAttraction = new PointAttraction( mAttractionName, mSegmentName, mMassPointIndex, mAttractionPosition, mTargetAttractionForce );
                bodySim.addPointAttraction(pointAttraction);
            }
            else
            {
                pointAttraction->setMassPointIndex(mMassPointIndex);
                pointAttraction->setAttractionPosition(mAttractionPosition);
                pointAttraction->setAttractionForce(mTargetAttractionForce);
            }
            
            mStarted = true;
            mFinished = true;
            return;
        }
        else
        {
            if( pointAttraction == NULL )
            {
                pointAttraction = new PointAttraction( mAttractionName, mSegmentName, mMassPointIndex, mAttractionPosition, mStartAttractionForce );
                bodySim.addPointAttraction(pointAttraction);
            }
            else
            {
                pointAttraction->setMassPointIndex(mMassPointIndex);
                pointAttraction->setAttractionPosition(mAttractionPosition);
                pointAttraction->setAttractionForce(mStartAttractionForce);
            }

            mStartTime = base::Tools::get().milisecs();
            
            mStarted = true;
            mFinished = false;
            return;
        }
    }

    pointAttraction = bodySim.pointAttraction(mAttractionName);
    
    if( pointAttraction == NULL )
    {
        mStarted = true;
        mFinished = false;
        return;
    }

    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    if( scale >= 1.0 )
	{
		scale = 1.0;
		mFinished = true;
	}
    
    float attractionForce = mStartAttractionForce + ( mTargetAttractionForce - mStartAttractionForce ) * scale;
    
    pointAttraction->setAttractionForce(attractionForce);
    
}