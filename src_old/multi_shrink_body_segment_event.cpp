/** \file multi_shrink_body_segment_event.cpp
*/

#include "multi_shrink_body_segment_event.h"
#include "body_simulation.h"

using namespace iso;


MultiShrinkBodySegmentEvent::MultiShrinkBodySegmentEvent( const base::String& pSegmentName, int pSpringCount, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringCount(pSpringCount)
, mStartLengths( pSpringCount )
, mTargetLength( 0.00001 )
, mStartWidths( pSpringCount )
, mTargetWidth( 0.0 )
, mStartStiffnesses( pSpringCount )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

MultiShrinkBodySegmentEvent::MultiShrinkBodySegmentEvent(double pTime, const base::String& pSegmentName, int pSpringCount, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringCount(pSpringCount)
, mStartLengths( pSpringCount )
, mTargetLength( 0.00001 )
, mStartWidths( pSpringCount )
, mTargetWidth( 0.0 )
, mStartStiffnesses( pSpringCount )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

MultiShrinkBodySegmentEvent::MultiShrinkBodySegmentEvent( const base::String& pSegmentName, int pSpringCount, float pWidth, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringCount(pSpringCount)
, mStartLengths( pSpringCount )
, mTargetLength( 0.00001 )
, mStartWidths( pSpringCount )
, mTargetWidth( pWidth )
, mStartStiffnesses( pSpringCount )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

MultiShrinkBodySegmentEvent::MultiShrinkBodySegmentEvent(double pTime, const base::String& pSegmentName, int pSpringCount, float pWidth, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringCount(pSpringCount)
, mStartLengths( pSpringCount )
, mTargetLength( 0.00001 )
, mStartWidths( pSpringCount )
, mTargetWidth( pWidth )
, mStartStiffnesses( pSpringCount )
, mTargetStiffness( 0.9 )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

MultiShrinkBodySegmentEvent::MultiShrinkBodySegmentEvent( const MultiShrinkBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringCount( pEvent.mSpringCount )
, mStartLengths( pEvent.mStartLengths )
, mTargetLength( pEvent.mTargetLength )
, mStartWidths( pEvent.mStartWidths )
, mTargetWidth( pEvent.mTargetWidth )
, mStartStiffnesses( pEvent.mStartStiffnesses )
, mTargetStiffness( pEvent.mTargetStiffness )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

MultiShrinkBodySegmentEvent::MultiShrinkBodySegmentEvent( double pTime, const MultiShrinkBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringCount( pEvent.mSpringCount )
, mStartLengths( pEvent.mStartLengths )
, mTargetLength( pEvent.mTargetLength )
, mStartWidths( pEvent.mStartWidths )
, mTargetWidth( pEvent.mTargetWidth )
, mStartStiffnesses( pEvent.mStartStiffnesses )
, mTargetStiffness( pEvent.mTargetStiffness )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}


MultiShrinkBodySegmentEvent::~MultiShrinkBodySegmentEvent()
{}

event::Event*
MultiShrinkBodySegmentEvent::copy() const
{
	return new MultiShrinkBodySegmentEvent( *this );
}

event::Event*
MultiShrinkBodySegmentEvent::copy( double pTime ) const
{
	return new MultiShrinkBodySegmentEvent( pTime, *this );
}

void
MultiShrinkBodySegmentEvent::execute() throw (event::EventException)
{
    try
    {
    //std::cout << "MultiShrinkBodySegmentEvent::execute() begin\n";
    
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
        int segmentSpringCount = bodySegment->springs().size();
        
        //std::cout << "mSpringCount " << mSpringCount << " segmentSpringCount " << segmentSpringCount << "\n";
        
        if( mSpringCount > segmentSpringCount )
        {
            mSpringCount = segmentSpringCount;
            
            mStartLengths.setSize(mSpringCount);
            mStartStiffnesses.setSize(mSpringCount);
            mStartWidths.setSize(mSpringCount);
            
            //std::cout << "corrected mSpringCount " << mSpringCount << "\n";
        }
        
        int startSpringIndex = segmentSpringCount - mSpringCount;
        
        //std::cout << "startSpringIndex " << startSpringIndex << "\n";
        
        for(int sI=startSpringIndex, aI=0; sI<segmentSpringCount; ++sI, ++aI)
        {
            DirSpring3D* spring = bodySegment->spring( sI );
            mStartLengths[aI] = spring->restLength();
            mStartWidths[aI] = bodySegment->widthProfile()[ sI ];
            mStartStiffnesses[aI] = spring->stiffness();
            
            //std::cout << "sI " << sI << " aI " << aI << " l " << mStartLengths[aI] << " w " << mStartWidths[aI] << " s " << mStartStiffnesses[aI] << "\n";
        }
        
        mStarted = true;
        mFinished = false;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    int segmentSpringCount = bodySegment->springs().size();
    int startSpringIndex = segmentSpringCount - mSpringCount;
    
    std::cout << "scale " << scale << "\n";
        
    if( scale >= 1.0 )
	{
		scale = 1.0;
        
        //std::cout << "event finished\n";
        
        if( startSpringIndex > 0 )
        {
            for(int i=0; i<mSpringCount; ++i) bodySegment->shorten();
        }
        else
        {
            delete bodySegment;
        }
        
		mFinished = true;
	}
    else
    {
        float springLength, width, stiffness;
        
        for(int sI=startSpringIndex, aI=0; sI<segmentSpringCount; ++sI, ++aI)
        {
            springLength = mStartLengths[aI] + ( mTargetLength - mStartLengths[aI] ) * scale;
            width = mStartWidths[aI] + ( mTargetWidth - mStartWidths[aI] ) * scale;
            stiffness = mStartStiffnesses[aI] + ( mTargetStiffness - mStartStiffnesses[aI] ) * scale;
            
            bodySegment->setSpringLength( sI, springLength );
            bodySegment->setWidth( sI, width );
            bodySegment->setSpringLengthStiffness( sI, stiffness );
            
            //std::cout << "update: spring " << sI << " length " << springLength << " width " << width << " stiffness " << stiffness << "\n";
        }
    }
        
    }
    catch (base::Exception& e)
    {
        std::cout << e << "\n";
    }

    //std::cout << "MultiShrinkBodySegmentEvent::execute() end\n";
}