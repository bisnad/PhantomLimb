/** \file restore_visualization_event.h
*/

#ifndef _restore_visualization_event_h_
#define _restore_visualization_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class RestoreVisualizationEvent : public event::Event
	{
	public:
        RestoreVisualizationEvent( const base::String& mFileName );
        RestoreVisualizationEvent( const RestoreVisualizationEvent& pEvent );
		RestoreVisualizationEvent( double pTime, const RestoreVisualizationEvent& pEvent );
		virtual ~RestoreVisualizationEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mFileName;
	};
};

#endif
