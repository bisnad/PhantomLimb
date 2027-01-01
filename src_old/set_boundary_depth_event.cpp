/** \file set_boundary_depth_event.cpp
*/

#include "set_boundary_depth_event.h"
#include "body_simulation.h"
#include "boundary.h"

using namespace iso;

SetBoundaryDepthEvent::SetBoundaryDepthEvent( const base::String& pName, const vis2::Vector2f& pDepth, double pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetDepth(pDepth)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryDepthEvent::SetBoundaryDepthEvent( double pTime, const base::String& pName, const vis2::Vector2f& pDepth, double pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetDepth(pDepth)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryDepthEvent::SetBoundaryDepthEvent( const SetBoundaryDepthEvent& pEvent )
: event::Event(pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartDepth(pEvent.mStartDepth)
, mTargetDepth(pEvent.mTargetDepth)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryDepthEvent::SetBoundaryDepthEvent( double pTime, const SetBoundaryDepthEvent& pEvent )
: event::Event(pTime, pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartDepth(pEvent.mStartDepth)
, mTargetDepth(pEvent.mTargetDepth)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryDepthEvent::~SetBoundaryDepthEvent()
{}

event::Event*
SetBoundaryDepthEvent::copy() const
{
	return new SetBoundaryDepthEvent( *this );
}

event::Event*
SetBoundaryDepthEvent::copy( double pTime ) const
{
	return new SetBoundaryDepthEvent( pTime, *this );
}

void
SetBoundaryDepthEvent::execute() throw (event::EventException)
{
    //std::cout << "SetBoundaryDepthEvent::execute() begin\n";
    
    Boundary* boundary = BodySimulation::get().boundary(mBoundaryName);
    
    if( boundary == NULL )
    {
        mFinished = true;
        return;
    }
    
    if( mStarted == false )
    {
        mStarted = true;
        
        if( mDuration <= 0.0 )
        {
            boundary->setDepth(mTargetDepth);
            
            mFinished = true;
            return;
        }
        
        mStartTime = base::Tools::get().milisecs();
        
        mStartDepth = boundary->depth();
        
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
    
    vis2::Vector2f depth;
    depth.m[0] = mStartDepth.m[0] + ( mTargetDepth.m[0] - mStartDepth.m[0] ) * scale;
    depth.m[1] = mStartDepth.m[1] + ( mTargetDepth.m[1] - mStartDepth.m[1] ) * scale;
    
    boundary->setDepth(depth);
}