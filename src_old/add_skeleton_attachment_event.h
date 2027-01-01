/**  add_skeleton_attachment_event.h
 */

#ifndef _add_skeleton_attachment_event_h_
#define _add_skeleton_attachment_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
class AddSkeletonAttachmentEvent : public event::Event
{
public:
    AddSkeletonAttachmentEvent( const base::String& pAttachmentName, const base::String& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const base::String& pSkelJointName, float pDuration = -1 );
    AddSkeletonAttachmentEvent( const base::String& pAttachmentName, const base::String& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const base::String& pSkelJoint1Name, const base::String& pSkelJoint2Name, float pAttachOffset, bool pMirrored, float pDuration = -1 );
    AddSkeletonAttachmentEvent( const AddSkeletonAttachmentEvent& pEvent );
    AddSkeletonAttachmentEvent( double pTime, const AddSkeletonAttachmentEvent& pEvent );
    virtual ~AddSkeletonAttachmentEvent();
    
    event::Event* copy() const;
    event::Event* copy( double pTime ) const;
    void execute() throw (event::EventException);
    
protected:
    base::String mAttachmentName;
    base::String mSegmentName;
    int mMassPointIndex;
    int mSpringIndex;
    int mSkeletonIndex;
    base::String mSkelJoint1Name;
    base::String mSkelJoint2Name;
    float mAttachOffset;
    bool mMirrored;
    
    float mMaxAttractionStiffness;
    double mDuration;
    double mStartTime;
    
};
    
};

#endif
