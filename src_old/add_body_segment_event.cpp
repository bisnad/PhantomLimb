/** \file add_body_segment_event.cpp
 */

#include "add_body_segment_event.h"
#include "extend_body_segment_event.h"
#include "body_simulation.h"

using namespace iso;

AddBodySegmentEvent::AddBodySegmentEvent( const vis2::Vector3f& pRootPosition, const vis2::Vector3f& pDirection, bool pRootFixed, float pWidth, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName("")
, mRootPosition( pRootPosition )
, mDirection( pDirection )
, mRootFixed( pRootFixed )
, mWidth( pWidth )
, mPrevWidth( 0.0 )
, mPrevSegmentName("")
, mAttachPointIndex(-1)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
, mStartWidth( 0.0 )
, mTargetWidth( mWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( mPrevWidth )
, mStartLength( 0.001 )
, mTargetLength( mDirection.length() )
{
    mFinished = false;
    mStarted = false;
}

AddBodySegmentEvent::AddBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pRootPosition, const vis2::Vector3f& pDirection, bool pRootFixed, float pWidth, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mRootPosition( pRootPosition )
, mDirection( pDirection )
, mRootFixed( pRootFixed )
, mWidth( pWidth )
, mPrevWidth( 0.0 )
, mPrevSegmentName("")
, mAttachPointIndex(-1)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
, mStartWidth( 0.0 )
, mTargetWidth( mWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( mPrevWidth )
, mStartLength( 0.001 )
, mTargetLength( mDirection.length() )
{
    mFinished = false;
    mStarted = false;
}

AddBodySegmentEvent::AddBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, const base::String& pPrevSegmentName, int pAttachPointIndex, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mDirection( pDirection )
, mWidth( pWidth )
, mPrevWidth( 0.0 )
, mPrevSegmentName( pPrevSegmentName )
, mAttachPointIndex( pAttachPointIndex )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
, mStartWidth( 0.0 )
, mTargetWidth( mWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( mPrevWidth )
, mStartLength( 0.001 )
, mTargetLength( mDirection.length() )
{
    mFinished = false;
    mStarted = false;
}

AddBodySegmentEvent::AddBodySegmentEvent( const base::String& pSegmentName, const base::String& pPrevSegmentName, int pAttachPointIndex, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth,float pDuration  )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mPrevSegmentName( pPrevSegmentName )
, mAttachPointIndex( pAttachPointIndex )
, mDirection( pDirection )
, mWidth( pWidth )
, mPrevWidth( pPrevWidth )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
, mStartWidth( 0.0 )
, mTargetWidth( mWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( mPrevWidth )
, mStartLength( 0.001 )
, mTargetLength( mDirection.length() )
{}

AddBodySegmentEvent::AddBodySegmentEvent( const AddBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mRootPosition( pEvent.mRootPosition )
, mDirection( pEvent.mDirection )
, mRootFixed( pEvent.mRootFixed )
, mWidth( pEvent.mWidth )
, mPrevWidth( pEvent.mPrevWidth )
, mPrevSegmentName( pEvent.mPrevSegmentName )
, mAttachPointIndex( pEvent.mAttachPointIndex )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
, mStartWidth( pEvent.mStartWidth )
, mTargetWidth( pEvent.mTargetWidth )
, mStartPrevWidth( pEvent.mStartPrevWidth )
, mTargetPrevWidth( pEvent.mTargetPrevWidth )
, mStartLength( pEvent.mStartLength )
, mTargetLength( pEvent.mTargetLength )
, mFinalAttachmentPointIndex( pEvent.mFinalAttachmentPointIndex )
{}

AddBodySegmentEvent::AddBodySegmentEvent( double pTime, const AddBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mRootPosition( pEvent.mRootPosition )
, mDirection( pEvent.mDirection )
, mRootFixed( pEvent.mRootFixed )
, mWidth( pEvent.mWidth )
, mPrevWidth( pEvent.mPrevWidth )
, mPrevSegmentName( pEvent.mPrevSegmentName )
, mAttachPointIndex( pEvent.mAttachPointIndex )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
, mStartWidth( pEvent.mStartWidth )
, mTargetWidth( pEvent.mTargetWidth )
, mStartPrevWidth( pEvent.mStartPrevWidth )
, mTargetPrevWidth( pEvent.mTargetPrevWidth )
, mStartLength( pEvent.mStartLength )
, mTargetLength( pEvent.mTargetLength )
, mFinalAttachmentPointIndex( pEvent.mFinalAttachmentPointIndex )
{}

AddBodySegmentEvent::~AddBodySegmentEvent()
{}

event::Event*
AddBodySegmentEvent::copy() const
{
	return new AddBodySegmentEvent( *this );
}

event::Event*
AddBodySegmentEvent::copy( double pTime ) const
{
	return new AddBodySegmentEvent( pTime, *this );
}

void
AddBodySegmentEvent::execute() throw (event::EventException)
{
    BodySimulation& bodySimulation = BodySimulation::get();
    
    if( mStarted == false )
    {
        mStarted = true;
        
        BodySegment* bodySegment;
        BodySegment* prevBodySegment = NULL;
        mFinalAttachmentPointIndex = mAttachPointIndex;
        
        if( mPrevSegmentName.isEmpty() == false ) prevBodySegment = bodySimulation.bodySegment(mPrevSegmentName);
        
        if( prevBodySegment != NULL )
        {
            const QVector<DirSpring3D*> prevSprings = prevBodySegment->springs();
            if( mFinalAttachmentPointIndex < 0 ) mFinalAttachmentPointIndex = prevSprings.size();
            
            if( mDuration <= 0.0 )
            {
                bodySegment = new BodySegment( mSegmentName, prevBodySegment, mFinalAttachmentPointIndex, mDirection, mPrevWidth, mWidth );
                
                mFinished = true;
                return;
            }
            else
            {
                vis2::Vector3f direction = mDirection;
                direction.setLength( mStartLength );
                
                bodySegment = new BodySegment( mSegmentName, prevBodySegment, mFinalAttachmentPointIndex, direction, mStartPrevWidth, mStartWidth );
            }
        }
        else
        {
            if(mSegmentName.isEmpty() == false ) bodySegment = new BodySegment( mSegmentName, mRootPosition );
            else bodySegment = new BodySegment( mRootPosition );
            
            bodySegment->fixRoot( mRootFixed );
            
            if( mDuration < 0.0 )
            {
                bodySegment->extend( mDirection, mWidth );
                mFinished = true;
                return;
            }
            
            vis2::Vector3f direction = mDirection;
            direction.setLength( mStartLength );
            
            bodySegment->extend( direction, mStartWidth );
        }
        
        std::cout << "AddBodySegmentEvent execute seg " << mSegmentName.toStdString() << " prev " << mPrevSegmentName.toStdString() << " aIndex " << mFinalAttachmentPointIndex << "\n";
        
    }
    else
    {
        BodySegment* bodySegment = bodySimulation.bodySegment(mSegmentName);
        if( bodySegment == NULL )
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
        
        float length = mStartLength + ( mTargetLength - mStartLength ) * scale;
        float width = mStartWidth + ( mTargetWidth - mStartWidth ) * scale;
        float prevWidth = mStartPrevWidth + ( mTargetPrevWidth - mStartPrevWidth ) * scale;
        
        bodySegment->setSpringLength( 0, length );
        bodySegment->setWidth( 0, prevWidth );
        bodySegment->setWidth( 1, width );
    }
}

void
AddBodySegmentEvent::setSegmentName( const base::String& pSegmentName )
{
    if( mStarted == false ) mSegmentName = pSegmentName;
}

void
AddBodySegmentEvent::setPrevSegmentName( const base::String& pPrevSegmentName )
{
    if( mStarted == false ) mPrevSegmentName = pPrevSegmentName;
}