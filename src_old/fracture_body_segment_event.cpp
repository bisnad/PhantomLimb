/** \file fracture_body_segment_event.cpp
 */

#include "fracture_body_segment_event.h"
#include "body_simulation.h"

using namespace iso;

FractureBodySegmentEvent::FractureBodySegmentEvent( const base::String& pSegmentName1, unsigned int pPosIndex, const base::String& pSegmentName2 )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName1( pSegmentName1 )
, mPosIndex( pPosIndex )
, mSegmentName2( pSegmentName2 )
{}

FractureBodySegmentEvent::FractureBodySegmentEvent( double pTime, const base::String& pSegmentName1, unsigned int pPosIndex, const base::String& pSegmentName2 )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName1( pSegmentName1 )
, mPosIndex( pPosIndex )
, mSegmentName2( pSegmentName2 )
{}

FractureBodySegmentEvent::FractureBodySegmentEvent( const FractureBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSegmentName1( pEvent.mSegmentName1 )
, mPosIndex( pEvent.mPosIndex )
, mSegmentName2( pEvent.mSegmentName2 )
{}

FractureBodySegmentEvent::FractureBodySegmentEvent( double pTime, const FractureBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName1( pEvent.mSegmentName1 )
, mPosIndex( pEvent.mPosIndex )
, mSegmentName2( pEvent.mSegmentName2 )
{}

FractureBodySegmentEvent::~FractureBodySegmentEvent()
{}

event::Event* 
FractureBodySegmentEvent::copy() const
{
	return new FractureBodySegmentEvent( *this );
}

event::Event*
FractureBodySegmentEvent::copy( double pTime ) const
{
	return new FractureBodySegmentEvent( pTime, *this );
}

void
FractureBodySegmentEvent::execute() throw (event::EventException)
{
//    std::cout << "FractureBodySegmentEvent::execute() throw (event::EventException)\n";
    
	mStarted = true;
	mFinished = false;
    
    BodySimulation& bodySimulation = BodySimulation::get();
	
    if( mSegmentName1.isEmpty() == false && mSegmentName2.isEmpty() == false )
    {
        BodySegment* segment1 = bodySimulation.bodySegment(mSegmentName1);
        
        if( segment1 != NULL )
        {
            BodySegment* segment2 = segment1->fracture( mPosIndex, mSegmentName2 );
            
        }
    }
	
	mStarted = false;
	mFinished = true;	
}