/**  remove_neuron_event.h
 */

#ifndef _remove_neuron_event_h_
#define _remove_neuron_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class RemoveNeuronEvent : public event::Event
	{
	public:
        RemoveNeuronEvent( const base::String& pNeuronName );
        RemoveNeuronEvent( const RemoveNeuronEvent& pEvent );
		RemoveNeuronEvent( double pTime, const RemoveNeuronEvent& pEvent );
		virtual ~RemoveNeuronEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mNeuronName;
	};
};

#endif