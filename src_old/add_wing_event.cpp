/** \file add_wing_event.cpp
 */

#include "add_wing_event.h"
#include "body_visualization.h"
#include "body_simulation.h"
#include "body_segment.h"

using namespace iso;

AddWingEvent::AddWingEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentNames( pSegmentName1, pSegmentName2 )
{
    mFinished = false;
    mStarted = false;
}

AddWingEvent::AddWingEvent( const vis2::Array< base::String > pSegmentNames )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentNames( pSegmentNames )
{
    mFinished = false;
    mStarted = false;
}

AddWingEvent::AddWingEvent( const AddWingEvent& pEvent )
: event::Event( pEvent )
, mSegmentNames( pEvent.mSegmentNames )
{}

AddWingEvent::AddWingEvent( double pTime, const AddWingEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentNames( pEvent.mSegmentNames )
{}

AddWingEvent::~AddWingEvent()
{}

event::Event*
AddWingEvent::copy() const
{
	return new AddWingEvent( *this );
}

event::Event*
AddWingEvent::copy( double pTime ) const
{
	return new AddWingEvent( pTime, *this );
}

void
AddWingEvent::execute() throw (event::EventException)
{
    //std::cout << "AddWingEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    int segmentCount = mSegmentNames.size();
    vis2::Array<BodySegment*> bodySegments( segmentCount );
    BodySegment* bodySegment;
    
    for(int sI=0; sI<segmentCount; ++sI)
    {
        bodySegment = BodySimulation::get().bodySegment( mSegmentNames.m[sI] );
        
        //std::cout << "segment " << sI << " name " << mSegmentNames.m[sI].toStdString() << " addr " << bodySegment << "\n";
        
        
        if( bodySegment == NULL )
        {
            mStarted = false;
            mFinished = true;
            
            std::cout << base::String("Add Wing Event: Segment %1 does not exist").arg( mSegmentNames.m[sI] ).toStdString() << "\n";
            
            return;
            
            //throw(event::EventException( "ERR_EVENT", base::String("Add Wing Event: Segment %1 does not exist").arg( mSegmentNames.m[sI] ), __FILE__, __FUNCTION__, __LINE__ ));
        }
        
        bodySegments.m[sI] = bodySegment;
    }
    
    if( mFinished != true )
    {
        BodyVisualization::get().addWing( bodySegments );
        
        mStarted = false;
        mFinished = true;
    }
    
    //std::cout << "AddWingEvent::execute() end\n";
}