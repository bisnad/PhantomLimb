/** \file connect_neurons_event.cpp
 */

#include "connect_neurons_event.h"
#include "neural_simulation.h"

using namespace iso;

ConnectNeuronsEvent::ConnectNeuronsEvent( unsigned pNeuronIndex1, unsigned int pNeuronIndex2, float pScale, unsigned int pDelay )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronIndex1( pNeuronIndex1 )
, mNeuronIndex2( pNeuronIndex2 )
, mNeuronName1("")
, mNeuronName2("")
, mScale( pScale )
, mDelay( pDelay )
{
    mFinished = false;
    mStarted = false;
}

ConnectNeuronsEvent::ConnectNeuronsEvent( const base::String& pNeuronName1, const base::String& pNeuronName2, float pScale, unsigned int pDelay )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mNeuronIndex1( -1 )
, mNeuronIndex2( -1 )
, mNeuronName1(pNeuronName1)
, mNeuronName2(pNeuronName2)
, mScale( pScale )
, mDelay( pDelay )
{
    mFinished = false;
    mStarted = false;
}

ConnectNeuronsEvent::ConnectNeuronsEvent( const ConnectNeuronsEvent& pEvent )
: event::Event( pEvent )
, mNeuronIndex1( pEvent.mNeuronIndex1 )
, mNeuronIndex2( pEvent.mNeuronIndex2 )
, mNeuronName1( pEvent.mNeuronName1 )
, mNeuronName2( pEvent.mNeuronName2 )
, mScale( pEvent.mScale )
, mDelay( pEvent.mDelay )
{}

ConnectNeuronsEvent::ConnectNeuronsEvent( double pTime, const ConnectNeuronsEvent& pEvent )
: event::Event( pTime, pEvent )
, mNeuronIndex1( pEvent.mNeuronIndex1 )
, mNeuronIndex2( pEvent.mNeuronIndex2 )
, mNeuronName1( pEvent.mNeuronName1 )
, mNeuronName2( pEvent.mNeuronName2 )
, mScale( pEvent.mScale )
, mDelay( pEvent.mDelay )
{}

ConnectNeuronsEvent::~ConnectNeuronsEvent()
{}

event::Event*
ConnectNeuronsEvent::copy() const
{
	return new ConnectNeuronsEvent( *this );
}

event::Event*
ConnectNeuronsEvent::copy( double pTime ) const
{
	return new ConnectNeuronsEvent( pTime, *this );
}

void
ConnectNeuronsEvent::execute() throw (event::EventException)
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
        
        std::cout << base::String("Connect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ).toStdString() << "\n";
        
        return;
    }
    
    if( neuron2 == NULL )
    {
        mStarted = false;
        mFinished = true;
        
        std::cout << base::String("Connect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ).toStdString() << "\n";
        
        return;
    }
    
//    if( neuron1 == NULL ) throw(event::EventException( "ERR_EVENT", base::String("Connect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ), __FILE__, __FUNCTION__, __LINE__ ));
//    if( neuron2 == NULL ) throw(event::EventException( "ERR_EVENT", base::String("Connect Neuron Event: Neuron index %1 does not exist").arg( mNeuronIndex2 ), __FILE__, __FUNCTION__, __LINE__ ));
    
    neuron1->connect( neuron2, mScale, mDelay );
	
	mStarted = false;
	mFinished = true;
}