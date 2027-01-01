/** \file save_visualization_event.h
*/

#ifndef _save_visualization_event_h_
#define _save_visualization_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class SaveVisualizationEvent : public event::Event
	{
	public:
        SaveVisualizationEvent( const base::String& mFileName );
        SaveVisualizationEvent( const SaveVisualizationEvent& pEvent );
		SaveVisualizationEvent( double pTime, const SaveVisualizationEvent& pEvent );
		virtual ~SaveVisualizationEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mFileName;
	};
};

#endif
