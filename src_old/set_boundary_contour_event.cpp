/** \file set_boundary_contour_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/26/14.
//
*/

#include "set_boundary_contour_event.h"
#include "body_simulation.h"
#include "boundary.h"
#include <iso_visual2/iso_vis_geom_polyline.h>

using namespace iso;

SetBoundaryContourEvent::SetBoundaryContourEvent( const base::String& pName, const vis2::Arrayf& pVertices, double pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetBoundaryVertices(pVertices)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryContourEvent::SetBoundaryContourEvent( double pTime, const base::String& pName, const vis2::Arrayf& pVertices, double pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mBoundaryName(pName)
, mTargetBoundaryVertices(pVertices)
, mDuration(pDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryContourEvent::SetBoundaryContourEvent( const SetBoundaryContourEvent& pEvent )
: event::Event(pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartBoundaryVertices(pEvent.mStartBoundaryVertices)
, mTargetBoundaryVertices(pEvent.mTargetBoundaryVertices)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryContourEvent::SetBoundaryContourEvent( double pTime, const SetBoundaryContourEvent& pEvent )
: event::Event(pTime, pEvent)
, mBoundaryName(pEvent.mBoundaryName)
, mStartBoundaryVertices(pEvent.mStartBoundaryVertices)
, mTargetBoundaryVertices(pEvent.mTargetBoundaryVertices)
, mDuration(pEvent.mDuration)
{
    mFinished = false;
    mStarted = false;
}

SetBoundaryContourEvent::~SetBoundaryContourEvent()
{}

event::Event*
SetBoundaryContourEvent::copy() const
{
	return new SetBoundaryContourEvent( *this );
}

event::Event*
SetBoundaryContourEvent::copy( double pTime ) const
{
	return new SetBoundaryContourEvent( pTime, *this );
}

void
SetBoundaryContourEvent::execute() throw (event::EventException)
{
    //std::cout << "SetBoundaryContourEvent::execute() begin\n";
    
    //std::cout << "mBoundaryName " << mBoundaryName.toStdString() << "\n";
    
    Boundary* boundary = BodySimulation::get().boundary(mBoundaryName);
    
    if( boundary == NULL )
    {
        mFinished = true;
        return;
    }
    
    const vis2::Arrayf& currentVertices = boundary->vertices();
    int arraySize = currentVertices.size();
    int vertexCount = arraySize / 2;
    
    if( mStarted == false )
    {
        mStarted = true;
        
        if( mDuration <= 0.0 )
        {
            boundary->setVertices(mTargetBoundaryVertices);
            
            mFinished = true;
            return;
        }
        
        mStartTime = base::Tools::get().milisecs();
        
        if( vertexCount * 2 != mTargetBoundaryVertices.size() )
        {
            boundary->setVertices(mTargetBoundaryVertices);
            
            mFinished = true;
            return;
        }
         
        mStartBoundaryVertices.setSize( mTargetBoundaryVertices.size() );
        for(int aI=0; aI<arraySize; ++aI)
        {
            mStartBoundaryVertices.m[aI] = currentVertices.m[aI];
        }
        
        mFinished = false;
        return;
    }
    
    if( vertexCount * 2 != mTargetBoundaryVertices.size() )
    {
        mFinished = true;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
	double scale = ( currentTime - mStartTime ) / mDuration;
    
    if( scale >= 1.0 )
	{
		scale = 1.0;
		mFinished = true;
	}
    
    vis2::Arrayf vertices( arraySize );
    
    for(int aI=0; aI<arraySize; ++aI)
    {
        vertices.m[aI] = mStartBoundaryVertices.m[aI] + ( mTargetBoundaryVertices.m[aI] - mStartBoundaryVertices.m[aI] ) * scale;
    }
    
    boundary->setVertices(vertices);
}