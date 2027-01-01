/**  disconnect_neurons_event.h
 */

#ifndef _disconnect_neurons_event_h_
#define _disconnect_neurons_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class DisconnectNeuronsEvent : public event::Event
	{
	public:
		DisconnectNeuronsEvent( unsigned pNeuronIndex1, unsigned int pNeuronIndex2 );
        DisconnectNeuronsEvent( const base::String& pNeuronName1, const base::String& pNeuronName2 );
        DisconnectNeuronsEvent( const DisconnectNeuronsEvent& pEvent );
		DisconnectNeuronsEvent( double pTime, const DisconnectNeuronsEvent& pEvent );
		virtual ~DisconnectNeuronsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        int mNeuronIndex1;
        int mNeuronIndex2;
        base::String mNeuronName1;
        base::String mNeuronName2;
	};
};

#endif