/** \file deregister_neuron_event.h
 */

#ifndef _deregister_neuron_event_h_
#define _deregister_neuron_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{
	
	class DeregisterNeuronEvent : public event::Event
	{
	public:
        DeregisterNeuronEvent( const base::String& pNeuronName );
        DeregisterNeuronEvent( const base::String& pSenderName, const base::String& pNeuronName );
        DeregisterNeuronEvent( const DeregisterNeuronEvent& pEvent );
		DeregisterNeuronEvent( double pTime, const DeregisterNeuronEvent& pEvent );
		virtual ~DeregisterNeuronEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSenderName;
        base::String mNeuronName;
	};
};


#endif
