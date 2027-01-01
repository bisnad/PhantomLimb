/** \file register_neuron_event.h
*/

#ifndef _register_neuron_event_h_
#define _register_neuron_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{
	
	class RegisterNeuronEvent : public event::Event
	{
	public:
        RegisterNeuronEvent( const base::String& pSenderName, const base::String& pNeuronName );
        RegisterNeuronEvent( const RegisterNeuronEvent& pEvent );
		RegisterNeuronEvent( double pTime, const RegisterNeuronEvent& pEvent );
		virtual ~RegisterNeuronEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mSenderName;
        base::String mNeuronName;
	};
};


#endif
