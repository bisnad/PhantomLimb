/** \file register_neuron_event.cpp
*/

#include "register_neuron_event.h"
#include "iso_com_manager.h"

using namespace iso;

RegisterNeuronEvent::RegisterNeuronEvent( const base::String& pSenderName, const base::String& pNeuronName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSenderName( pSenderName )
, mNeuronName(pNeuronName)
{
    //std::cout << "RegisterNeuronEvent::RegisterNeuronEvent( " << pSenderName.toStdString() << ", " << pNeuronName.toStdString() << " )\n";
    
    mFinished = false;
    mStarted = false;
}

RegisterNeuronEvent::RegisterNeuronEvent( const RegisterNeuronEvent& pEvent )
: event::Event( pEvent )
, mSenderName( pEvent.mSenderName )
, mNeuronName( pEvent.mNeuronName )
{}

RegisterNeuronEvent::RegisterNeuronEvent( double pTime, const RegisterNeuronEvent& pEvent )
: event::Event( pTime, pEvent )
, mSenderName( pEvent.mSenderName )
, mNeuronName( pEvent.mNeuronName )
{}

RegisterNeuronEvent::~RegisterNeuronEvent()
{}

event::Event*
RegisterNeuronEvent::copy() const
{
	return new RegisterNeuronEvent( *this );
}

event::Event*
RegisterNeuronEvent::copy( double pTime ) const
{
	return new RegisterNeuronEvent( pTime, *this );
}

void
RegisterNeuronEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    Neuron* neuron = NeuralSimulation::get().neuron(mNeuronName);
    
    if(neuron == NULL)
    {
        mStarted = false;
        mFinished = true;
        
        std::cout << base::String("Register Neuron Event: Neuron %1 does not exist").arg( mNeuronName ).toStdString() << "\n";
        
        return;
        
        //throw(event::EventException( "ERR_EVENT", base::String("Register Neuron Event: Neuron %1 does not exist").arg( mNeuronName ), __FILE__, __FUNCTION__, __LINE__ ));
    }
    
    ComManager::get().registerNeuron( mSenderName, mNeuronName );
	
	mStarted = false;
	mFinished = true;
}