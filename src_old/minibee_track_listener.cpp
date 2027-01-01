/** \file minibee_track_listener.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 6/1/14.
//
*/

#include "minibee_track_listener.h"
#include "neural_simulation.h"

using namespace iso;

#pragma mark MiniBeeTrackData Implementation

MiniBeeTrackData::MiniBeeTrackData()
: mId(-1)
, mAcceleration(0.0, 0.0, 0.0)
, mOrientation(0.0, 0.0, 0.0)
{}

MiniBeeTrackData::MiniBeeTrackData( const MiniBeeTrackData& pMiniBeeTrackData )
: mId(pMiniBeeTrackData.mId)
, mAcceleration(pMiniBeeTrackData.mAcceleration)
, mOrientation(pMiniBeeTrackData.mOrientation)
{}

MiniBeeTrackData::~MiniBeeTrackData()
{}

const MiniBeeTrackData&
MiniBeeTrackData::operator= ( const MiniBeeTrackData& pMiniBeeTrackData )
{
    mId = pMiniBeeTrackData.mId;
    mAcceleration = pMiniBeeTrackData.mAcceleration;
    mOrientation = pMiniBeeTrackData.mOrientation;
    
    return *this;
}

#pragma mark MiniBeeTrackListener Implementation

MiniBeeTrackListener::MiniBeeTrackListener()
{}

MiniBeeTrackListener::~MiniBeeTrackListener()
{}

void
MiniBeeTrackListener::notify(const com::Message& pMessage)
{
    //std::cout << "MiniBeeTrackListener::notify(const com::Message& pMessage)\n";
    
    try
    {
        const QVector< com::MessageValueGroup* >& valueGroups = pMessage.valueGroups();
        unsigned int valueGroupCount = valueGroups.size();
        base::String address;
        
        //std::cout << "valueGroupCount " << valueGroupCount << "\n";
        
        if( valueGroupCount < 2 ) return;
        
        base::String addressString = base::String( valueGroups[0]->values<char>() );
        
        if( addressString.startsWith("/miniBee" ) == false ) return;
        
        //std::cout << "addressString " << addressString.toStdString() << "\n";
        
        //std::cout << "valid " << static_cast<bool>(valueGroups[1]->values<int>()[0]) << "\n";
        
        int miniBeeId = addressString.remove("/miniBee").toInt();
        
//        std::cout << "miniBeeId " << miniBeeId << "\n";
//        std::cout << "valueGroupCount " << valueGroupCount << "\n";
        
        if( valueGroupCount != 2 || valueGroups[1]->valueCount() != 6 ) return;
        
        const float* miniBeeData = valueGroups[1]->values<float>();
        
        mMiniBeeTrackData.mId = miniBeeId;
        mMiniBeeTrackData.mAcceleration = vis2::Vector3f( &( miniBeeData[0] ) );
        mMiniBeeTrackData.mOrientation = vis2::Vector3f( &( miniBeeData[3] ) );
        
        //std::cout << "miniBee " << mMiniBeeTrackData.mId  << " orient " << mMiniBeeTrackData.mOrientation << " accel " << mMiniBeeTrackData.mAcceleration << "\n";
        
        updateTrackNeuron();
        
    }
    catch( com::ComException& e )
    {
        std::cout << e << "\n";
    }
}

void
MiniBeeTrackListener::updateTrackNeuron()
{
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();

    int miniBeeId = mMiniBeeTrackData.mId;
    vis2::Vector3f miniBeeOrient = mMiniBeeTrackData.mOrientation;
    vis2::Vector3f miniBeeAccel = mMiniBeeTrackData.mAcceleration;
    Neuron* neuron;
    
    //std::cout << "miniBee " << miniBeeId << " orient " << miniBeeOrient << "\n";
    
    // Pos X Orientation
    neuron = neuralSimulation.neuron( base::String("trackNeuronRXP%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeOrient.x ) == false )
    {
        if( miniBeeOrient.x > 0.0 ) neuron->setActivity(miniBeeOrient.x);
        else neuron->setActivity(0.0);
    }
    
    // Neg X Orientation
    neuron = neuralSimulation.neuron( base::String("trackNeuronRXN%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeOrient.x ) == false )
    {
        if( miniBeeOrient.x < 0.0 ) neuron->setActivity(miniBeeOrient.x * -1.0);
        else neuron->setActivity(0.0);
    }
    
    // Pos Y Orientation
    neuron = neuralSimulation.neuron( base::String("trackNeuronRYP%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeOrient.y ) == false )
    {
        if( miniBeeOrient.y > 0.0 ) neuron->setActivity(miniBeeOrient.y);
        else neuron->setActivity(0.0);
    }
    
    // Neg Y Orientation
    neuron = neuralSimulation.neuron( base::String("trackNeuronRYN%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeOrient.y ) == false )
    {
        if( miniBeeOrient.y < 0.0 ) neuron->setActivity(miniBeeOrient.y * -1.0);
        else neuron->setActivity(0.0);
    }
    
    // Pos Z Orientation
    neuron = neuralSimulation.neuron( base::String("trackNeuronRZP%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeOrient.z ) == false )
    {
        if( miniBeeOrient.z > 0.0 ) neuron->setActivity(miniBeeOrient.z);
        else neuron->setActivity(0.0);
    }
    
    // Neg Z Orientation
    neuron = neuralSimulation.neuron( base::String("trackNeuronRZN%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeOrient.z ) == false )
    {
        if( miniBeeOrient.z < 0.0 ) neuron->setActivity(miniBeeOrient.z * -1.0);
        else neuron->setActivity(0.0);
    }
    
    // Pos X Acceleration
    neuron = neuralSimulation.neuron( base::String("trackNeuronAXP%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeAccel.x ) == false )
    {
        if( miniBeeAccel.x > 0.0 ) neuron->setActivity(miniBeeAccel.x);
        else neuron->setActivity(0.0);
    }
    
    // Neg X Acceleration
    neuron = neuralSimulation.neuron( base::String("trackNeuronAXN%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeAccel.x ) == false )
    {
        if( miniBeeOrient.x < 0.0 ) neuron->setActivity(miniBeeAccel.x * -1.0);
        else neuron->setActivity(0.0);
    }
    
    // Pos Y Acceleration
    neuron = neuralSimulation.neuron( base::String("trackNeuronAYP%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeAccel.y ) == false )
    {
        if( miniBeeOrient.y > 0.0 ) neuron->setActivity(miniBeeAccel.y);
        else neuron->setActivity(0.0);
    }
    
    // Neg Y Acceleration
    neuron = neuralSimulation.neuron( base::String("trackNeuronAYN%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeAccel.y ) == false )
    {
        if( miniBeeOrient.y < 0.0 ) neuron->setActivity(miniBeeAccel.y * -1.0);
        else neuron->setActivity(0.0);
    }
    
    // Pos Z Acceleration
    neuron = neuralSimulation.neuron( base::String("trackNeuronAZP%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeAccel.z ) == false )
    {
        if( miniBeeOrient.z > 0.0 ) neuron->setActivity(miniBeeAccel.z);
        else neuron->setActivity(0.0);
    }
    
    // Neg Z Acceleration
    neuron = neuralSimulation.neuron( base::String("trackNeuronAZN%1").arg( mMiniBeeTrackData.mId ) );
    if( neuron != NULL && isnan( miniBeeAccel.z ) == false )
    {
        if( miniBeeOrient.z < 0.0 ) neuron->setActivity(miniBeeAccel.z * -1.0);
        else neuron->setActivity(0.0);
    }
}
