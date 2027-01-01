/** \file shrink_body_segment_event.cpp
*/

#include "shrink_body_segment_event.h"
#include "body_simulation.h"

using namespace iso;


ShrinkBodySegmentEvent::ShrinkBodySegmentEvent( const base::String& pSegmentName, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mStartLength( 0.00001 )
, mTargetLength( 0.00001 )
, mStartWidth( 0.0 )
, mTargetWidth( 0.0 )
, mStartStiffness( 0.0 )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ShrinkBodySegmentEvent::ShrinkBodySegmentEvent(double pTime, const base::String& pSegmentName, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mStartLength( 0.00001 )
, mTargetLength( 0.00001 )
, mStartWidth( 0.0 )
, mTargetWidth( 0.0 )
, mStartStiffness( 0.0 )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ShrinkBodySegmentEvent::ShrinkBodySegmentEvent( const base::String& pSegmentName, float pWidth, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mStartLength( 0.00001 )
, mTargetLength( 0.00001 )
, mStartWidth( 0.0 )
, mTargetWidth( pWidth )
, mStartStiffness( 0.0 )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ShrinkBodySegmentEvent::ShrinkBodySegmentEvent(double pTime, const base::String& pSegmentName, float pWidth, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mStartLength( 0.00001 )
, mTargetLength( 0.00001 )
, mStartWidth( 0.0 )
, mTargetWidth( pWidth )
, mStartStiffness( 0.0 )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ShrinkBodySegmentEvent::ShrinkBodySegmentEvent( const ShrinkBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mStartLength( pEvent.mStartLength )
, mTargetLength( pEvent.mTargetLength )
, mStartWidth( pEvent.mStartWidth )
, mTargetWidth( pEvent.mTargetWidth )
, mStartStiffness( pEvent.mStartStiffness )
, mTargetStiffness( pEvent.mTargetStiffness )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

ShrinkBodySegmentEvent::ShrinkBodySegmentEvent( double pTime, const ShrinkBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mStartLength( pEvent.mStartLength )
, mTargetLength( pEvent.mTargetLength )
, mStartWidth( pEvent.mStartWidth )
, mTargetWidth( pEvent.mTargetWidth )
, mStartStiffness( pEvent.mStartStiffness )
, mTargetStiffness( pEvent.mTargetStiffness )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}


ShrinkBodySegmentEvent::~ShrinkBodySegmentEvent()
{}

event::Event*
ShrinkBodySegmentEvent::copy() const
{
	return new ShrinkBodySegmentEvent( *this );
}

event::Event*
ShrinkBodySegmentEvent::copy( double pTime ) const
{
	return new ShrinkBodySegmentEvent( pTime, *this );
}

void
ShrinkBodySegmentEvent::execute() throw (event::EventException)
{
    //std::cout << "ShrinkBodySegmentEvent::execute() begin\n";
    
    //std::cout << "started " << mStarted << " finished " << mFinished << "\n";
    
    BodySegment* bodySegment = NULL;
    bodySegment = BodySimulation::get().bodySegment(mSegmentName);
    
    if( bodySegment == NULL )
    {
        mFinished = true;
        return;
    }
    
    if( mStarted == false )
    {
        mSpringIndex = bodySegment->springs().size() - 1;
        DirSpring3D* spring = bodySegment->spring( mSpringIndex );
        
        mStartLength = spring->restLength();
        mStartWidth = bodySegment->widthProfile()[ mSpringIndex ];
        mStartStiffness = spring->stiffness();
        
        mStarted = true;
        mFinished = false;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    if( scale >= 1.0 )
	{
		scale = 1.0;
        
        //std::cout << "event finished\n";
        
        if( bodySegment->springs().size() > 1 ) bodySegment->shorten();
        else delete bodySegment;
        
		mFinished = true;
	}
    else
    {
        float springLength = mStartLength + ( mTargetLength - mStartLength ) * scale;
        float width = mStartWidth + ( mTargetWidth - mStartWidth ) * scale;
        float stiffness = mStartStiffness + ( mTargetStiffness - mStartStiffness ) * scale;
    
        //xstd::cout << "update: springIndex " << mSpringIndex << " length " << springLength << " width " << width << "\n";
    
        bodySegment->setSpringLength( mSpringIndex, springLength );
        bodySegment->setWidth( mSpringIndex, width );
        bodySegment->setSpringLengthStiffness( mSpringIndex, stiffness );
    }
    
    //std::cout << "ShrinkBodySegmentEvent::execute() end\n";
}