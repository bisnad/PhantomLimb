/** \file remove_wing_event.h
 */

#ifndef _remove_wing_event_h_
#define _remove_wing_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_array.h>

namespace iso
{
	
	class RemoveWingEvent : public event::Event
	{
	public:
        RemoveWingEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 );
        RemoveWingEvent( const vis2::Array< base::String > pSegmentNames );
        
        RemoveWingEvent( const RemoveWingEvent& pEvent );
		RemoveWingEvent( double pTime, const RemoveWingEvent& pEvent );
		virtual ~RemoveWingEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        vis2::Array<base::String> mSegmentNames;
	};
};

#endif
