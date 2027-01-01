/** \file remove_neuron_event.cpp
 */

#include "remove_neuron_event.h"
#include "neural_simulation.h"
#include "body_simulation.h"
#include "iso_com_manager.h"

using namespace iso;

RemoveNeuronEvent::RemoveNeuronEvent( const base::String& pNeuronName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronName(pNeuronName)
{
    mFinished = false;
    mStarted = false;
}

RemoveNeuronEvent::RemoveNeuronEvent( const RemoveNeuronEvent& pEvent )
: event::Event( pEvent )
, mNeuronName( pEvent.mNeuronName )
{}

RemoveNeuronEvent::RemoveNeuronEvent( double pTime, const RemoveNeuronEvent& pEvent )
: event::Event( pTime, pEvent )
, mNeuronName( pEvent.mNeuronName )
{}

RemoveNeuronEvent::~RemoveNeuronEvent()
{}

event::Event*
RemoveNeuronEvent::copy() const
{
	return new RemoveNeuronEvent( *this );
}

event::Event*
RemoveNeuronEvent::copy( double pTime ) const
{
	return new RemoveNeuronEvent( pTime, *this );
}

void
RemoveNeuronEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    Neuron* neuron = NeuralSimulation::get().neuron(mNeuronName);
    MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron(mNeuronName);
    SensorNeuron* sensorNeuron = BodySimulation::get().sensorNeuron(mNeuronName);
    
    if( motorNeuron != NULL ) delete motorNeuron;
    if( sensorNeuron != NULL ) delete sensorNeuron;
    if( neuron != NULL )
    {
        ComManager::get().deregisterNeuron( mNeuronName );
        delete neuron;
    }
	
	mStarted = false;
	mFinished = true;
}