/** \file save_creature_event.h
*/

#ifndef _save_creature_event_h_
#define _save_creature_event_h_

#include <iostream>
#include <iso_event/iso_event.h>

namespace iso
{
    class SaveCreatureEvent : public event::Event
	{
	public:
        SaveCreatureEvent( const base::String& pSegmentName, const base::String& mFileName );
        SaveCreatureEvent( const SaveCreatureEvent& pEvent );
		SaveCreatureEvent( double pTime, const SaveCreatureEvent& pEvent );
		virtual ~SaveCreatureEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSegmentName;
        base::String mFileName;
	};
};

#endif
