/** \file disconnect_neurons_event.cpp
 */

#include "disconnect_neurons_event.h"
#include "neural_simulation.h"

using namespace iso;

DisconnectNeuronsEvent::DisconnectNeuronsEvent( unsigned pNeuronIndex1, unsigned int pNeuronIndex2 )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronIndex1( pNeuronIndex1 )
, mNeuronIndex2( pNeuronIndex2 )
, mNeuronName1("")
, mNeuronName2("")
{
    mFinished = false;
    mStarted = false;
}

DisconnectNeuronsEvent::DisconnectNeuronsEvent( const base::String& pNeuronName1, const base::String& pNeuronName2 )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronIndex1( -1 )
, mNeuronIndex2( -1 )
, mNeuronName1(pNeuronName1)
, mNeuronName2(pNeuronName2)
{
    mFinished = false;
    mStarted = false;
}

DisconnectNeuronsEvent::DisconnectNeuronsEvent( const DisconnectNeuronsEvent& pEvent )
: event::Event( pEvent )
, mNeuronIndex1( pEvent.mNeuronIndex1 )
, mNeuronIndex2( pEvent.mNeuronIndex2 )
, mNeuronName1( pEvent.mNeuronName1 )
, mNeuronName2( pEvent.mNeuronName2 )
{}

DisconnectNeuronsEvent::DisconnectNeuronsEvent( double pTime, const DisconnectNeuronsEvent& pEvent )
: event::Event( pTime, pEvent )
, mNeuronIndex1( pEvent.mNeuronIndex1 )
, mNeuronIndex2( pEvent.mNeuronIndex2 )
, mNeuronName1( pEvent.mNeuronName1 )
, mNeuronName2( pEvent.mNeuronName2 )
{}

DisconnectNeuronsEvent::~DisconnectNeuronsEvent()
{}

event::Event*
DisconnectNeuronsEvent::copy() const
{
	return new DisconnectNeuronsEvent( *this );
}

event::Event*
DisconnectNeuronsEvent::copy( double pTime ) const
{
	return new DisconnectNeuronsEvent( pTime, *this );
}

void
DisconnectNeuronsEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();
    
    Neuron* neuron1 = NULL;
    Neuron* neuron2 = NULL;
    if(mNeuronIndex1 >= 0) neuron1 = neuralSimulation.neuron( mNeuronIndex1 );
    else if( mNeuronName1.isEmpty() == false ) neuron1 = neuralSimulation.neuron( mNeuronName1 );
    if(mNeuronIndex2 >= 0) neuron2 = neuralSimulation.neuron( mNeuronIndex2 );
    else if( mNeuronName2.isEmpty() == false ) neuron2 = neuralSimulation.neuron( mNeuronName2 );

    if( neuron1 == NULL )
    {
        mStarted = false;
        mFinished = true;
        
        std::cout << base::String("Disconnect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ).toStdString() << "\n";
        
        return;
    }
    
    if( neuron2 == NULL )
    {
        mStarted = false;
        mFinished = true;
        
        std::cout << base::String("Disconnect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ).toStdString() << "\n";
        
        return;
    }
    
//    if( neuron1 == NULL ) throw(event::EventException( "ERR_EVENT", base::String("Disconnect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ), __FILE__, __FUNCTION__, __LINE__ ));
//    if( neuron2 == NULL ) throw(event::EventException( "ERR_EVENT", base::String("Disconnect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ), __FILE__, __FUNCTION__, __LINE__ ));
	
    neuron1->disconnect( neuron2 );
	
	mStarted = false;
	mFinished = true;
}