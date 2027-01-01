/** \file deregister_neuron_event.cpp
 */

#include "deregister_neuron_event.h"
#include "iso_com_manager.h"

using namespace iso;

DeregisterNeuronEvent::DeregisterNeuronEvent( const base::String& pNeuronName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronName(pNeuronName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterNeuronEvent::DeregisterNeuronEvent( const base::String& pSenderName, const base::String& pNeuronName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName( pSenderName )
, mNeuronName(pNeuronName)
{
    mFinished = false;
    mStarted = false;
}

DeregisterNeuronEvent::DeregisterNeuronEvent( const DeregisterNeuronEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mNeuronName( pEvent.mNeuronName )
{}

DeregisterNeuronEvent::DeregisterNeuronEvent( double pTime, const DeregisterNeuronEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mNeuronName( pEvent.mNeuronName )
{}

DeregisterNeuronEvent::~DeregisterNeuronEvent()
{}

event::Event*
DeregisterNeuronEvent::copy() const
{
	return new DeregisterNeuronEvent( *this );
}

event::Event*
DeregisterNeuronEvent::copy( double pTime ) const
{
	return new DeregisterNeuronEvent( pTime, *this );
}

void
DeregisterNeuronEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    Neuron* neuron = NeuralSimulation::get().neuron(mNeuronName);
    
    if(neuron == NULL)
    {
        mStarted = false;
        mFinished = true;
        
        std::cout << base::String("Deregister Neuron Event: Neuron %1 does not exist").arg( mNeuronName ).toStdString() << "\n";
        
        return;
        
        //throw(event::EventException( "ERR_EVENT", base::String("Deregister Neuron Event: Neuron %1 does not exist").arg( mNeuronName ), __FILE__, __FUNCTION__, __LINE__ ));
    }
    
    if(mSenderName.isEmpty() == true ) ComManager::get().deregisterNeuron( mNeuronName );
    else ComManager::get().deregisterNeuron( mSenderName, mNeuronName );

	
	mStarted = false;
	mFinished = true;
}