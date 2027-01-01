/** \file extend_body_segment_event.cpp
*/

#include "extend_body_segment_event.h"
#include "body_simulation.h"

using namespace iso;

ExtendBodySegmentEvent::ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( 0.1 )
, mStartPrevWidth( -1.0 )
, mTargetPrevWidth( -1.0 )
, mExtendedParameters(false)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent(double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( 0.1 )
, mStartPrevWidth( -1.0 )
, mTargetPrevWidth( -1.0 )
, mExtendedParameters(false)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( pWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( pPrevWidth )
, mExtendedParameters(false)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent(double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( pWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( pPrevWidth )
, mExtendedParameters(false)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( 0.1 )
, mStartPrevWidth( -1.0 )
, mTargetPrevWidth( -1.0 )
, mPointMass( pPointMass )
, mSpringLengthStiffness( pSpringLengthStiffness )
, mSpringAngleStiffness( pSpringAngleStiffness )
, mSpringDamping( pSpringDamping )
, mExtendedParameters(true)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( 0.1 )
, mStartPrevWidth( -1.0 )
, mTargetPrevWidth( -1.0 )
, mPointMass( pPointMass )
, mSpringLengthStiffness( pSpringLengthStiffness )
, mSpringAngleStiffness( pSpringAngleStiffness )
, mSpringDamping( pSpringDamping )
, mExtendedParameters(true)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( pWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( pPrevWidth )
, mPointMass( pPointMass )
, mSpringLengthStiffness( pSpringLengthStiffness )
, mSpringAngleStiffness( pSpringAngleStiffness )
, mSpringDamping( pSpringDamping )
, mExtendedParameters(true)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( double pTime, const base::String& pSegmentName, const vis2::Vector3f& pDirection, float pWidth, float pPrevWidth, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pDuration )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName(pSegmentName)
, mSpringIndex( 0 )
, mDirection( pDirection )
, mStartLength( 0.00001 )
, mTargetLength( mDirection.length() )
, mStartWidth( 0.0 )
, mTargetWidth( pWidth )
, mStartPrevWidth( 0.0 )
, mTargetPrevWidth( pPrevWidth )
, mPointMass( pPointMass )
, mSpringLengthStiffness( pSpringLengthStiffness )
, mSpringAngleStiffness( pSpringAngleStiffness )
, mSpringDamping( pSpringDamping )
, mExtendedParameters(true)
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( const ExtendBodySegmentEvent& pEvent )
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mDirection( pEvent.mDirection )
, mStartLength( pEvent.mStartLength )
, mTargetLength( pEvent.mTargetLength )
, mStartWidth( pEvent.mStartWidth )
, mTargetWidth( pEvent.mTargetWidth )
, mStartPrevWidth( pEvent.mStartPrevWidth )
, mTargetPrevWidth( pEvent.mTargetPrevWidth )
, mPointMass( pEvent.mPointMass )
, mSpringLengthStiffness( pEvent.mSpringLengthStiffness )
, mSpringAngleStiffness( pEvent.mSpringAngleStiffness )
, mSpringDamping( pEvent.mSpringDamping )
, mExtendedParameters( pEvent.mExtendedParameters )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}

ExtendBodySegmentEvent::ExtendBodySegmentEvent( double pTime, const ExtendBodySegmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mSpringIndex( pEvent.mSpringIndex )
, mDirection( pEvent.mDirection )
, mStartLength( pEvent.mStartLength )
, mTargetLength( pEvent.mTargetLength )
, mStartWidth( pEvent.mStartWidth )
, mTargetWidth( pEvent.mTargetWidth )
, mStartPrevWidth( pEvent.mStartPrevWidth )
, mTargetPrevWidth( pEvent.mTargetPrevWidth )
, mPointMass( pEvent.mPointMass )
, mSpringLengthStiffness( pEvent.mSpringLengthStiffness )
, mSpringAngleStiffness( pEvent.mSpringAngleStiffness )
, mSpringDamping( pEvent.mSpringDamping )
, mExtendedParameters( pEvent.mExtendedParameters )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{}


ExtendBodySegmentEvent::~ExtendBodySegmentEvent()
{}

event::Event* 
ExtendBodySegmentEvent::copy() const
{
	return new ExtendBodySegmentEvent( *this );
}

event::Event*
ExtendBodySegmentEvent::copy( double pTime ) const
{
	return new ExtendBodySegmentEvent( pTime, *this );
}

void
ExtendBodySegmentEvent::execute() throw (event::EventException)
{
    //std::cout << "ExtendBodySegmentEvent::execute()\n";
    
    //std::cout << "started " << mStarted << " finished " << mFinished << "\n";
    
    BodySegment* bodySegment = BodySimulation::get().bodySegment(mSegmentName);

    if( bodySegment == NULL )
    {
        mFinished = true;
        return;
    }
    
    if( mStarted == false )
    {
        vis2::Vector3f startSpringDirection = mDirection.normalised() * mStartLength;
        
        if( mExtendedParameters == false ) bodySegment->extend( startSpringDirection );
        else bodySegment->extend( startSpringDirection, mPointMass, mSpringLengthStiffness, mSpringAngleStiffness, mSpringDamping );
        mSpringIndex = bodySegment->springs().size() - 1;
        
        if( mTargetPrevWidth >= 0.0 && mSpringIndex > 0 ) mStartPrevWidth = bodySegment->widthProfile()[mSpringIndex];
        else mStartPrevWidth = -1.0;
   
        //std::cout << "ExtendBodySegmentEvent start " << mSegmentName.toStdString() << " spring " << mSpringIndex << " dir " << mDirection.normalised() << "\n";
        
        //std::cout << "start: springIndex " << mSpringIndex << " length " << startSpringDirection.length() << "\n";
        
        mStarted = true;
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
    
    float springLength = mStartLength + ( mTargetLength - mStartLength ) * scale;
    float width = mStartWidth + ( mTargetWidth - mStartWidth ) * scale;
    
    //xstd::cout << "update: springIndex " << mSpringIndex << " length " << springLength << " width " << width << "\n";
    
    bodySegment->setSpringLength( mSpringIndex, springLength );
    bodySegment->setWidth( mSpringIndex, width );
    
    //std::cout << "ExtendBodySegmentEvent continue " << mSegmentName.toStdString() << " spring " << mSpringIndex << " length " << springLength << "\n";
    
    if( mStartPrevWidth >= 0.0 )
    {
        float prevWidth = mStartPrevWidth + ( mTargetPrevWidth - mStartPrevWidth ) * scale;
        bodySegment->setWidth( (int)mSpringIndex, prevWidth );
    }
}

void
ExtendBodySegmentEvent::setSegmentName(const base::String &pSegmentName)
{
    if( mStarted == false ) mSegmentName = pSegmentName;
}