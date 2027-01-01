/** \file remove_body_segment_event.cpp
*/

#include "remove_body_segment_event.h"
#include "body_simulation.h"
#include "iso_com_manager.h"

using namespace iso;

RemoveBodySegmentEvent::RemoveBodySegmentEvent( const base::String& pSegmentName, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mTargetLength(0.0001)
, mTargetWidth(0.0)
, mTargetStiffness(0.9)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

RemoveBodySegmentEvent::RemoveBodySegmentEvent( const RemoveBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringCount( pEvent.mSpringCount )
, mStartLengths( pEvent.mStartLengths )
, mStartWidths( pEvent.mStartWidths )
, mStartStiffnesses( pEvent.mStartStiffnesses )
, mTargetLength( pEvent.mTargetLength )
, mTargetWidth( pEvent.mTargetWidth )
, mTargetStiffness( pEvent.mTargetStiffness )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{
    mFinished = pEvent.mFinished;
    mStarted = pEvent.mStarted;
}

RemoveBodySegmentEvent::RemoveBodySegmentEvent( double pTime, const RemoveBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringCount( pEvent.mSpringCount )
, mStartLengths( pEvent.mStartLengths )
, mStartWidths( pEvent.mStartWidths )
, mStartStiffnesses( pEvent.mStartStiffnesses )
, mTargetLength( pEvent.mTargetLength )
, mTargetWidth( pEvent.mTargetWidth )
, mTargetStiffness( pEvent.mTargetStiffness )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{
    mFinished = pEvent.mFinished;
    mStarted = pEvent.mStarted;
}

RemoveBodySegmentEvent::~RemoveBodySegmentEvent()
{}

event::Event*
RemoveBodySegmentEvent::copy() const
{
	return new RemoveBodySegmentEvent( *this );
}

event::Event*
RemoveBodySegmentEvent::copy( double pTime ) const
{
	return new RemoveBodySegmentEvent( pTime, *this );
}

void
RemoveBodySegmentEvent::execute() throw (event::EventException)
{
    try
    {
        BodySegment* bodySegment = BodySimulation::get().bodySegment( mSegmentName );
        
        if( bodySegment == NULL )
        {
            mFinished = true;
            return;
        }
        
        const QVector< DirSpring3D* >& springs = bodySegment->springs();
        const QVector< float >& widths = bodySegment->widthProfile();
        
        if( mStarted == false )
        {
            mStarted = true;
            
            if( mDuration < 0.0 )
            {
                ComManager::get().deregisterSegment( mSegmentName );
                delete bodySegment;
                mFinished = true;
                
                //std::cout << "delete bodySegment\n";
            }
            else
            {
                int springCount = springs.size();
                int massCount = widths.size();
                
                mStartLengths.setSize(springCount);
                mStartWidths.setSize(massCount);
                mStartStiffnesses.setSize(springCount);
                
                for(int mI=0; mI<massCount; ++mI)
                {
                    mStartWidths.m[mI] = widths[mI];
                }
                for(int sI=0; sI<springCount; ++sI)
                {
                    DirSpring3D* spring = bodySegment->spring( sI );
                    mStartLengths.m[sI] = spring->restLength();
                    mStartStiffnesses.m[sI] = spring->stiffness();
                }
                
                mFinished = false;
            }
            return;
        }

        double currentTime = base::Tools::get().milisecs();
        double scale = mDuration > 0.0 ? ( currentTime - mStartTime ) / mDuration : 1.0;
        
        //std::cout << "scale " << scale << "\n";
        
        int springCount = bodySegment->springs().size();
        int massCount = mStartWidths.size();
        
        //std::cout << "springCount " << springCount << " lengths " << mStartLengths.size() << "\n";
        
        if(springCount != mStartLengths.size() )
        {
            mFinished = true;
            return;
        }
        
        if( scale >= 1.0 )
        {
            scale = 1.0;
            
            ComManager::get().deregisterSegment( mSegmentName );
            delete bodySegment;
            mFinished = true;
            
            std::cout << "delete segment\n";
        }
        else
        {
            for(int pI=0; pI<massCount; ++pI)
            {
                float width = mStartWidths[pI] + ( mTargetWidth - mStartWidths[pI] ) * scale;
                
                bodySegment->setWidth(pI, width );
            }
            
            for(int sI=0; sI<springCount; ++sI)
            {
                DirSpring3D* spring = bodySegment->spring( sI );
                
                float restLength = mStartLengths[sI] + ( mTargetLength - mStartLengths[sI] ) * scale;
                float stiffness = mStartStiffnesses[sI] + ( mTargetStiffness - mStartStiffnesses[sI] ) * scale;
                
                spring->setRestLength(restLength);
                spring->setStiffness(stiffness);
            }
        }
    
    }
    catch( base::Exception& e )
    {
        std::cout << e << "\n";
    }
}

//void
//RemoveBodySegmentEvent::execute() throw (event::EventException)
//{
//    mStarted = true;
//	mFinished = false;
//	
//    BodySegment* segment = BodySimulation::get().bodySegment( mSegmentName );
//    
//    if( segment != NULL )
//    {
//        ComManager::get().deregisterSegment( mSegmentName );
//        delete segment;
//    }
//	
//	mStarted = false;
//	mFinished = true;
//}
