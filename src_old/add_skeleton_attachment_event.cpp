/** \file add_skeleton_attachment_event.cpp
 */

#include "add_skeleton_attachment_event.h"
#include "body_simulation.h"
#include "skeleton.h"

using namespace iso;

AddSkeletonAttachmentEvent::AddSkeletonAttachmentEvent( const base::String& pAttachmentName, const base::String& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const base::String& pSkelJointName, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mAttachmentName( pAttachmentName )
, mSegmentName(pSegmentName)
, mMassPointIndex(pMassPointIndex )
, mSpringIndex( -1 )
, mSkeletonIndex( pSkeletonIndex )
, mSkelJoint1Name( pSkelJointName )
, mSkelJoint2Name( "" )
, mAttachOffset( 0.0 )
, mMirrored( false )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonAttachmentEvent::AddSkeletonAttachmentEvent( const base::String& pAttachmentName, const base::String& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const base::String& pSkelJoint1Name, const base::String& pSkelJoint2Name, float pAttachOffset, bool pMirrored, float pDuration )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mAttachmentName( pAttachmentName )
, mSegmentName(pSegmentName)
, mMassPointIndex( -1 )
, mSpringIndex( pSpringIndex )
, mSkeletonIndex( pSkeletonIndex )
, mSkelJoint1Name( pSkelJoint1Name )
, mSkelJoint2Name( pSkelJoint2Name )
, mAttachOffset( pAttachOffset )
, mMirrored( pMirrored )
, mDuration( pDuration )
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonAttachmentEvent::AddSkeletonAttachmentEvent( const AddSkeletonAttachmentEvent& pEvent )
: event::Event( pEvent )
, mAttachmentName( pEvent.mAttachmentName )
, mSegmentName( pEvent.mSegmentName )
, mMassPointIndex( pEvent.mMassPointIndex )
, mSpringIndex( pEvent.mSpringIndex )
, mSkeletonIndex( pEvent.mSkeletonIndex )
, mSkelJoint1Name( pEvent.mSkelJoint1Name )
, mSkelJoint2Name( pEvent.mSkelJoint2Name )
, mAttachOffset( pEvent.mAttachOffset )
, mMirrored( pEvent.mMirrored )
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonAttachmentEvent::AddSkeletonAttachmentEvent( double pTime, const AddSkeletonAttachmentEvent& pEvent )
: event::Event( pTime, pEvent )
, mAttachmentName( pEvent.mAttachmentName )
, mSegmentName( pEvent.mSegmentName )
, mMassPointIndex( pEvent.mMassPointIndex )
, mSpringIndex( pEvent.mSpringIndex )
, mSkeletonIndex( pEvent.mSkeletonIndex )
, mSkelJoint1Name( pEvent.mSkelJoint1Name )
, mSkelJoint2Name( pEvent.mSkelJoint2Name )
, mAttachOffset( pEvent.mAttachOffset )
, mMirrored( pEvent.mMirrored )
{
    mFinished = false;
    mStarted = false;
}

AddSkeletonAttachmentEvent::~AddSkeletonAttachmentEvent()
{}

event::Event*
AddSkeletonAttachmentEvent::copy() const
{
	return new AddSkeletonAttachmentEvent( *this );
}

event::Event*
AddSkeletonAttachmentEvent::copy( double pTime ) const
{
	return new AddSkeletonAttachmentEvent( pTime, *this );
}

void
AddSkeletonAttachmentEvent::execute() throw (event::EventException)
{
   //std::cout << "AddSkeletonAttachmentEvent::execute()\n";
    
    BodySimulation& bodySim = BodySimulation::get();
    SkeletonAttachment* skelAttachment;
    
    if( mStarted == false )
    {
        skelAttachment = bodySim.skeletonAttachment(mAttachmentName);
        if(skelAttachment != NULL) delete skelAttachment;
        
        if(mMassPointIndex >= 0)
        {
            skelAttachment = new SkeletonAttachment(mAttachmentName, mSegmentName, mMassPointIndex, mSkeletonIndex, mSkelJoint1Name );
        }
        else
        {
            //std::cout << "add spring skeleton attachment\n";
            
            skelAttachment = new SkeletonAttachment(mAttachmentName, mSegmentName, mSpringIndex, mSkeletonIndex, mSkelJoint1Name, mSkelJoint2Name, mAttachOffset, mMirrored );
        }
        
        if( skelAttachment->valid() == false )
        {
            delete skelAttachment;
            
            mStarted = true;
            mFinished = true;
            return;
        }
        
        if( mDuration <= 0.0 )
        {            
            skelAttachment->setAttachmentStiffness( skelAttachment->attachmentMaxStiffness() );
            
            //std::cout << "set attachment stiffness to " << skelAttachment->attachmentMaxStiffness() << "\n";
            
            mStarted = true;
            mFinished = true;
            return;
        }
        else
        {
            mMaxAttractionStiffness = skelAttachment->attachmentMaxStiffness();
            skelAttachment->setAttachmentStiffness( 0.0 );
            
            mStartTime = base::Tools::get().milisecs();
            
            mStarted = true;
            mFinished = false;
            return;
        }
    }
    
    skelAttachment  = bodySim.skeletonAttachment(mAttachmentName);
    
    //std::cout << "fullyAttached " << skelAttachment->fullyAttached() << "\n";
    
    if( skelAttachment == NULL || skelAttachment->fullyAttached() == true )
    {
        if(skelAttachment != NULL) skelAttachment->setAttachmentStiffness( skelAttachment->attachmentMaxStiffness() );
        
        mStarted = true;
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
    
    float attractionStiffness = mMaxAttractionStiffness * scale;

    //std::cout << "scale " << scale << " attractionStiffness " << attractionStiffness << " fullyAttached " << skelAttachment->fullyAttached() << "\n";
    
    skelAttachment->setAttachmentStiffness(attractionStiffness);
}