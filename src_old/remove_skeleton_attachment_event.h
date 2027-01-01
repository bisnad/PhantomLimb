/**  remove_skeleton_attachment_event.h
 */

#ifndef _remove_skeleton_attachment_event_h_
#define _remove_skeleton_attachment_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class RemoveSkeletonAttachmentEvent : public event::Event
	{
	public:
        RemoveSkeletonAttachmentEvent( const base::String& pAttachmentName );
        RemoveSkeletonAttachmentEvent( const RemoveSkeletonAttachmentEvent& pEvent );
		RemoveSkeletonAttachmentEvent( double pTime, const RemoveSkeletonAttachmentEvent& pEvent );
		virtual ~RemoveSkeletonAttachmentEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mAttachmentName;
	};
};

#endif
