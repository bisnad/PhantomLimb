/** \file add_wing_event.h
*/

#ifndef _add_wing_event_h_
#define _add_wing_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_array.h>

namespace iso
{
	
	class AddWingEvent : public event::Event
	{
	public:
        AddWingEvent( const base::String& pSegmentName1, const base::String& pSegmentName2 );
        AddWingEvent( const vis2::Array< base::String > pSegmentNames );
        
        AddWingEvent( const AddWingEvent& pEvent );
		AddWingEvent( double pTime, const AddWingEvent& pEvent );
		virtual ~AddWingEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        vis2::Array<base::String> mSegmentNames;
	};
};

#endif 
