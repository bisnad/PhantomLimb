/** \file detach_body_segments_event.cpp
*/

#include "detach_body_segments_event.h"
#include "body_simulation.h"

using namespace iso;

DetachBodySegmentsEvent::DetachBodySegmentsEvent( const base::String& pSegmentName1 )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName1(pSegmentName1)
{
    mFinished = false;
    mStarted = false;
}

DetachBodySegmentsEvent::DetachBodySegmentsEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName1(pSegmentName1)
, mSegmentName2(pSegmentName2)
{
    mFinished = false;
    mStarted = false;
}

DetachBodySegmentsEvent::DetachBodySegmentsEvent( const DetachBodySegmentsEvent& pEvent )
: event::Event( pEvent )
, mSegmentName1( pEvent.mSegmentName1 )
, mSegmentName2( pEvent.mSegmentName2 )
{}

DetachBodySegmentsEvent::DetachBodySegmentsEvent( double pTime, const DetachBodySegmentsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName1( pEvent.mSegmentName1 )
, mSegmentName2( pEvent.mSegmentName2 )
{}

DetachBodySegmentsEvent::~DetachBodySegmentsEvent()
{}

event::Event*
DetachBodySegmentsEvent::copy() const
{
	return new DetachBodySegmentsEvent( *this );
}

event::Event*
DetachBodySegmentsEvent::copy( double pTime ) const
{
	return new DetachBodySegmentsEvent( pTime, *this );
}

void
DetachBodySegmentsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;

    
    BodySimulation& bodySimulation = BodySimulation::get();
    
    if( mSegmentName2.isEmpty() == false )
    {
        BodySegment* segment1 = bodySimulation.bodySegment(mSegmentName1);
        BodySegment* segment2 = bodySimulation.bodySegment(mSegmentName2);
        
        if( segment1 != segment2 && segment1 != NULL && segment2 != NULL )
        {
            segment1->detach( segment2 );
        }
    }
    else
    {
        BodySegment* segment1 = bodySimulation.bodySegment(mSegmentName1);
        
        if( segment1 != NULL ) segment1->detach();
    }
	
	mStarted = false;
	mFinished = true;
}