/** \file remove_skeleton_attachment_event.cpp
 */

#include "remove_skeleton_attachment_event.h"
#include "body_simulation.h"
#include "skeleton.h"

using namespace iso;

RemoveSkeletonAttachmentEvent::RemoveSkeletonAttachmentEvent( const base::String& pAttachmentName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mAttachmentName( pAttachmentName )
{
    mFinished = false;
    mStarted = false;
}

RemoveSkeletonAttachmentEvent::RemoveSkeletonAttachmentEvent( const RemoveSkeletonAttachmentEvent& pEvent )
: event::Event( pEvent )
, mAttachmentName( pEvent.mAttachmentName )
{}

RemoveSkeletonAttachmentEvent::RemoveSkeletonAttachmentEvent( double pTime, const RemoveSkeletonAttachmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mAttachmentName( pEvent.mAttachmentName )
{}

RemoveSkeletonAttachmentEvent::~RemoveSkeletonAttachmentEvent()
{}

event::Event*
RemoveSkeletonAttachmentEvent::copy() const
{
	return new RemoveSkeletonAttachmentEvent( *this );
}

event::Event*
RemoveSkeletonAttachmentEvent::copy( double pTime ) const
{
	return new RemoveSkeletonAttachmentEvent( pTime, *this );
}

void
RemoveSkeletonAttachmentEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
	
    BodySimulation& bodySimulation = BodySimulation::get();
    
    //std::cout << "event: remove skeleton attachment " << mAttachmentName.toStdString() << "\n";
    
    SkeletonAttachment* skelAttach = bodySimulation.skeletonAttachment(mAttachmentName);
    
    std::cout << "event: remove skeleton attachment " << mAttachmentName.toStdString() << "\n";
    
    if( skelAttach != NULL ) delete skelAttach;
    
	mStarted = false;
	mFinished = true;
}