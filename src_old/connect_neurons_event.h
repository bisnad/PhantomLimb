/**  connect_neurons_event.h
 */

#ifndef _connect_neurons_event_h_
#define _connect_neurons_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class ConnectNeuronsEvent : public event::Event
	{
	public:
		ConnectNeuronsEvent( unsigned pNeuronIndex1, unsigned int pNeuronIndex2, float pScale, unsigned int pDelay );
        ConnectNeuronsEvent( const base::String& pNeuronName1, const base::String& pNeuronName2, float pScale, unsigned int pDelay );
        ConnectNeuronsEvent( const ConnectNeuronsEvent& pEvent );
		ConnectNeuronsEvent( double pTime, const ConnectNeuronsEvent& pEvent );
		virtual ~ConnectNeuronsEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        int mNeuronIndex1;
        int mNeuronIndex2;
        base::String mNeuronName1;
        base::String mNeuronName2;
        float mScale;
        unsigned int mDelay;
	};
};

#endif