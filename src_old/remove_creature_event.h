/** \file remove_creature_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/17/14.
//
*/

#ifndef _remove_creature_event_h_
#define _remove_creature_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>


namespace iso
{
	
	class RemoveCreatureEvent : public event::Event
	{
	public:
		RemoveCreatureEvent( const base::String& pCreatureName );
        RemoveCreatureEvent( double pTime, const base::String& pCreatureName );
        RemoveCreatureEvent( const RemoveCreatureEvent& pEvent );
		RemoveCreatureEvent( double pTime, const RemoveCreatureEvent& pEvent );
		virtual ~RemoveCreatureEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mCreatureName;
	};
};

#endif