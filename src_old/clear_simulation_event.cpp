/** \file clear_simulation_event.cpp
 */

#include "clear_simulation_event.h"
#include "body_simulation.h"
#include "neural_simulation.h"

using namespace iso;

ClearSimulationEvent::ClearSimulationEvent()
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
{
    mFinished = false;
    mStarted = false;
}

ClearSimulationEvent::ClearSimulationEvent( double pTime )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
{
    mFinished = false;
    mStarted = false;
}

ClearSimulationEvent::ClearSimulationEvent( const ClearSimulationEvent& pEvent )
: event::Event( pEvent )
{}

ClearSimulationEvent::ClearSimulationEvent( double pTime, const ClearSimulationEvent& pEvent )
: event::Event( pTime, pEvent )
{}

ClearSimulationEvent::~ClearSimulationEvent()
{}

event::Event*
ClearSimulationEvent::copy() const
{
    return new ClearSimulationEvent( *this );
}

event::Event*
ClearSimulationEvent::copy( double pTime ) const
{
    return new ClearSimulationEvent( pTime, *this );
}

void
ClearSimulationEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    BodySimulation::get().removeMotorNeurons();
    BodySimulation::get().removeSensorNeurons();
    BodySimulation::get().removeBodySegments();
    BodySimulation::get().removeBoundaries();
    NeuralSimulation::get().removeNeurons();
    
    mStarted = false;
	mFinished = true;
}