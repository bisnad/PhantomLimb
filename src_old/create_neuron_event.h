/**  create_neuron_event.h
 */

#ifndef _create_neuron_event_h_
#define _create_neuron_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"

namespace iso
{
	
	class CreateNeuronEvent : public event::Event
	{
	public:
		CreateNeuronEvent( float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod );
        CreateNeuronEvent( const base::String& pNeuronName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod );
        CreateNeuronEvent( const CreateNeuronEvent& pEvent );
		CreateNeuronEvent( double pTime, const CreateNeuronEvent& pEvent );
		virtual ~CreateNeuronEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mNeuronName;
        float mActivity;
        float mMinActivity;
        float mMaxActivity;
        float mGain;
        float mDecay;
        float mFireThreshold;
        float mFireDecay;
        int mRefractoryPeriod;
	};
};

#endif