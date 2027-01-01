/** \file remove_creature_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/17/14.
//
*/

#include "remove_creature_event.h"
#include "body_simulation.h"
#include "neural_simulation.h"

using namespace iso;

RemoveCreatureEvent::RemoveCreatureEvent( const base::String& pCreatureName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mCreatureName( pCreatureName )
{
    mFinished = false;
    mStarted = false;
}

RemoveCreatureEvent::RemoveCreatureEvent( double pTime, const base::String& pCreatureName )
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mCreatureName( pCreatureName )
{
    mFinished = false;
    mStarted = false;
}

RemoveCreatureEvent::RemoveCreatureEvent( const RemoveCreatureEvent& pEvent )
: event::Event( pEvent )
, mCreatureName( pEvent.mCreatureName )
{}

RemoveCreatureEvent::RemoveCreatureEvent( double pTime, const RemoveCreatureEvent& pEvent )
: event::Event( pTime, pEvent )
, mCreatureName( pEvent.mCreatureName )
{}

RemoveCreatureEvent::~RemoveCreatureEvent()
{}

event::Event*
RemoveCreatureEvent::copy() const
{
    return new RemoveCreatureEvent( *this );
}

event::Event*
RemoveCreatureEvent::copy( double pTime ) const
{
    return new RemoveCreatureEvent( pTime, *this );
}

void
RemoveCreatureEvent::execute() throw (event::EventException)
{
    mStarted = true;
	mFinished = false;
    
    BodySimulation& bodySim = BodySimulation::get();
    NeuralSimulation& neuralSim = NeuralSimulation::get();
    
//    base::String namePattern = base::String("_reg_%1").arg( mCreatureName );
//    
//    std::cout << "RemoveCreatureEvent namePattern " << namePattern.toStdString() << "\n";
    
    QVector< BodySegment* > bodySegments = bodySim.bodySegments( mCreatureName );
    QVector< Neuron* > neurons = neuralSim.neurons( mCreatureName );

    int bodySegmentCount = bodySegments.size();
    int neuronCount = neurons.size();
    
//    std::cout << "bodySegmentCount " << bodySegmentCount << "\n";
//    std::cout << "neuronCount " << neuronCount << "\n";
    
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        delete bodySegments[bsI];
    }
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        delete neurons[nI];
    }
    
//    // debug
//    std::cout << "totalSegmentCount " << bodySim.bodySegments().size() << "\n";
//    std::cout << "motorNeuronsCount " << bodySim.motorNeurons().size() << "\n";
//    std::cout << "sensorNeuronsCount " << bodySim.sensorNeurons().size() << "\n";
//    std::cout << "neuronCount " << neuralSim.neurons().size() << "\n";
//    // debug done
    
    mStarted = false;
	mFinished = true;
}