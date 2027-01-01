/** \file create_neuron_event.cpp
 */

#include "create_neuron_event.h"
#include "neural_simulation.h"

using namespace iso;

CreateNeuronEvent::CreateNeuronEvent( float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronName("")
, mActivity( pActivity )
, mMinActivity( pMinActivity )
, mMaxActivity( pMaxActivity )
, mGain( pGain )
, mDecay( pDecay )
, mFireThreshold( pFireThreshold )
, mFireDecay( pFireDecay )
, mRefractoryPeriod( pRefractoryPeriod )
{
    mFinished = false;
    mStarted = false;
}

CreateNeuronEvent::CreateNeuronEvent( const base::String& pNeuronName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronName(pNeuronName)
, mActivity( pActivity )
, mMinActivity( pMinActivity )
, mMaxActivity( pMaxActivity )
, mGain( pGain )
, mDecay( pDecay )
, mFireThreshold( pFireThreshold )
, mFireDecay( pFireDecay )
, mRefractoryPeriod( pRefractoryPeriod )
{
    mFinished = false;
    mStarted = false;
}

CreateNeuronEvent::CreateNeuronEvent( const CreateNeuronEvent& pEvent )
: event::Event( pEvent )
, mNeuronName( pEvent.mNeuronName )
, mActivity( pEvent.mActivity )
, mMinActivity( pEvent.mMinActivity )
, mMaxActivity( pEvent.mMaxActivity )
, mGain( pEvent.mGain )
, mDecay( pEvent.mDecay )
, mFireThreshold( pEvent.mFireThreshold )
, mFireDecay( pEvent.mFireDecay )
, mRefractoryPeriod( pEvent.mRefractoryPeriod )
{}

CreateNeuronEvent::CreateNeuronEvent( double pTime, const CreateNeuronEvent& pEvent )
: event::Event( pTime, pEvent )
, mNeuronName( pEvent.mNeuronName )
, mActivity( pEvent.mActivity )
, mMinActivity( pEvent.mMinActivity )
, mMaxActivity( pEvent.mMaxActivity )
, mGain( pEvent.mGain )
, mDecay( pEvent.mDecay )
, mFireThreshold( pEvent.mFireThreshold )
, mFireDecay( pEvent.mFireDecay )
, mRefractoryPeriod( pEvent.mRefractoryPeriod )
{}

CreateNeuronEvent::~CreateNeuronEvent()
{}

event::Event*
CreateNeuronEvent::copy() const
{
	return new CreateNeuronEvent( *this );
}

event::Event*
CreateNeuronEvent::copy( double pTime ) const
{
	return new CreateNeuronEvent( pTime, *this );
}

void
CreateNeuronEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
	
    if(mNeuronName.isEmpty() == false) Neuron* neuron = new Neuron( mNeuronName, mActivity, mMinActivity, mMaxActivity, mGain, mDecay, mFireThreshold, mFireDecay, mRefractoryPeriod );
    else Neuron* neuron = new Neuron( mActivity, mMinActivity, mMaxActivity, mGain, mDecay, mFireThreshold, mFireDecay, mRefractoryPeriod );
	
	mStarted = false;
	mFinished = true;
}