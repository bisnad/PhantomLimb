/** \file attach_body_segments_event.cpp
 */

#include "attach_body_segments_event.h"
#include "body_simulation.h"

using namespace iso;

AttachBodySegmentsEvent::AttachBodySegmentsEvent( unsigned int pSegmentIndex1, unsigned int pSegmentIndex2, int pPointIndex )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentIndex1( pSegmentIndex1 )
, mSegmentIndex2( pSegmentIndex2 )
, mSegmentName1("")
, mSegmentName2("")
, mPointIndex( pPointIndex )
{
    mFinished = false;
    mStarted = false;
}

AttachBodySegmentsEvent::AttachBodySegmentsEvent( const base::String& pSegmentName1, const base::String& pSegmentName2, int pPointIndex )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentIndex1( -1 )
, mSegmentIndex2( -1 )
, mSegmentName1(pSegmentName1)
, mSegmentName2(pSegmentName2)
, mPointIndex( pPointIndex )
{
    mFinished = false;
    mStarted = false;
}

AttachBodySegmentsEvent::AttachBodySegmentsEvent( const AttachBodySegmentsEvent& pEvent )
: event::Event( pEvent )
, mSegmentIndex1( pEvent.mSegmentIndex1 )
, mSegmentIndex2( pEvent.mSegmentIndex2 )
, mSegmentName1( pEvent.mSegmentName1 )
, mSegmentName2( pEvent.mSegmentName2 )
, mPointIndex( pEvent.mPointIndex )
{}

AttachBodySegmentsEvent::AttachBodySegmentsEvent( double pTime, const AttachBodySegmentsEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentIndex1( pEvent.mSegmentIndex1 )
, mSegmentIndex2( pEvent.mSegmentIndex2 )
, mSegmentName1( pEvent.mSegmentName1 )
, mSegmentName2( pEvent.mSegmentName2 )
, mPointIndex( pEvent.mPointIndex )
{}

AttachBodySegmentsEvent::~AttachBodySegmentsEvent()
{}

event::Event*
AttachBodySegmentsEvent::copy() const
{
	return new AttachBodySegmentsEvent( *this );
}

event::Event*
AttachBodySegmentsEvent::copy( double pTime ) const
{
	return new AttachBodySegmentsEvent( pTime, *this );
}

void
AttachBodySegmentsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    BodySegment* segment1 = NULL;
    BodySegment* segment2 = NULL;
    
    BodySimulation& bodySimulation = BodySimulation::get();
	
    if( mSegmentIndex1 >= 0 && mSegmentIndex2 >= 0 )
    {
        segment1 = bodySimulation.bodySegment(mSegmentIndex1);
        segment2 = bodySimulation.bodySegment(mSegmentIndex2);
    }
    else if( mSegmentName1.isEmpty() == false && mSegmentName2.isEmpty() == false )
    {
        segment1 = bodySimulation.bodySegment(mSegmentName1);
        segment2 = bodySimulation.bodySegment(mSegmentName2);
    }
    
    if( segment1 != segment2 && segment1 != NULL && segment2 != NULL )
    {
        if( mPointIndex < 0 ) segment1->attach( segment2 );
        else segment1->attach( segment2, mPointIndex );
    }
	
	mStarted = false;
	mFinished = true;
}