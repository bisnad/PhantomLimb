/** \file json_tools.cpp
*/

#include "serialize_tools.h"
#include "spring_simulation.h"
#include "neural_simulation.h"
#include "body_simulation.h"
#include "glwindow.h"
#include "glpanel.h"
#include "body_visualization.h"
#include "evolution.h"
#include "skeleton_recorder.h"
#include "boundary.h"

using namespace iso;

#pragma mark CreatureData implementation

CreatureData::CreatureData( const base::String& pSegmentName )
{
    QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(pSegmentName);
    if( bodySegments.size() > 0 ) gatherCreatureData( BodySimulation::get().bodySegment( bodySegments[0]->name() ) );
}

CreatureData::~CreatureData()
{}
    
void
CreatureData::gatherCreatureData( const BodySegment* pStartSegment)
{
    if( pStartSegment == NULL ) return;
    
    const BodyNode* startNode = pStartSegment->node();
    while( startNode->previousNode() != NULL ) startNode = startNode->previousNode();

    gatherSegments( startNode );
    gatherSprings();
    gatherMotorNeurons();
    gatherSensorNeurons();
    gatherNeurons();
    
//    std::cout << "CreatureData mNeuralConnections " << mNeuralConnections.size() << "\n";
//    // debug
//    std::cout << "segments:\n";
//    for(int i=0; i<mBodySegments.size(); ++i) std::cout << "i " << i << " segment " << mBodySegments[i]->name().toStdString() << "\n";
//    std::cout << "neurons:\n";
//    for(int i=0; i<mNeurons.size(); ++i) std::cout << "i " << i << " neuron " << mNeurons[i]->name().toStdString() << "\n";
//    // debug done
}

void
CreatureData::gatherSegments( const BodyNode* pNode )
{
    mBodyNodes.append( pNode );
    mBodySegments.append( pNode->bodySegment() );
    
    const QVector<BodyNode*>& nextNodes = pNode->nextNodes();
    int nextNodeCount = nextNodes.size();
    
    for(int nnI=0; nnI<nextNodeCount; ++nnI) gatherSegments( nextNodes[nnI] );
}

void
CreatureData::gatherSprings()
{
    int bodySegmentCount = mBodySegments.size();
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        const QVector< DirSpring3D* > springs = mBodySegments[bsI]->springs();
        int springCount = springs.size();
        
        for(int sI=0; sI<springCount; ++sI)
        {
            DirSpring3D* spring = springs[sI];
            
            mSprings.append( spring );
            
            const MassPoint3D* mass1 = spring->massPoint1();
            const MassPoint3D* mass2 = spring->massPoint2();
            
            if( mMassPoints.contains( mass1 ) == false ) mMassPoints.append(mass1);
            if( mMassPoints.contains( mass2 ) == false ) mMassPoints.append(mass2);
        }
    }
}

void
CreatureData::gatherMotorNeurons()
{
    int bodySegmentCount = mBodySegments.size();
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        const QVector<MotorNeuron*>& motorNeurons = mBodySegments[bsI]->motorNeurons();
        int motorNeuronCount = motorNeurons.size();
        
        for(int mnI=0; mnI<motorNeuronCount; ++mnI) mMotorNeurons.append( motorNeurons[mnI] );
    }
}

void
CreatureData::gatherSensorNeurons()
{
    int bodySegmentCount = mBodySegments.size();
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        const QVector<SensorNeuron*>& sensorNeurons = mBodySegments[bsI]->sensorNeurons();
        int sensorNeuronCount = sensorNeurons.size();
        
        for(int snI=0; snI<sensorNeuronCount; ++snI) mSensorNeurons.append( sensorNeurons[snI] );
    }
}

void
CreatureData::gatherNeurons()
{
    QVector<const Neuron*> mainNeurons;
    
    int motorNeuronCount = mMotorNeurons.size();
    int sensorNeuronCount = mSensorNeurons.size();
    
    for(int mnI=0; mnI<motorNeuronCount; ++mnI) mainNeurons.append( mMotorNeurons[mnI]->neuron() );
    for(int snI=0; snI<sensorNeuronCount; ++snI) mainNeurons.append( mSensorNeurons[snI]->neuron() );
    
    int mainNeuronCount = mainNeurons.size();
    for(int nI=0; nI<mainNeuronCount; ++nI) gatherNeurons( mainNeurons[nI] );
}

void
CreatureData::gatherNeurons( const Neuron* pNeuron )
{
    if( mNeurons.contains(pNeuron) == false ) mNeurons.append( pNeuron );
    
    //std::cout << "gatherNeurons neuron " << pNeuron->name().toStdString() << "\n";
    
    const QVector< NeuralConnection* >& inputConnections = pNeuron->inputConnections();
    const QVector< NeuralConnection* >& outputConnections = pNeuron->outputConnections();
    
    //std::cout << "input connection count " << inputConnections.size() << " output connection count " << outputConnections.size() << "\n";
    
    int inputConnectionCount = inputConnections.size();
    for(int icI=0; icI<inputConnectionCount; ++icI)
    {
        NeuralConnection* inputConnection = inputConnections[icI];
        if( mNeuralConnections.contains( inputConnection ) == false )
        {
            mNeuralConnections.append( inputConnection );
            gatherNeurons( inputConnection->neuron1() );
        }
    }
    
    int outputConnectionCount = outputConnections.size();
    for(int ocI=0; ocI<outputConnectionCount; ++ocI)
    {
        NeuralConnection* outputConnection = outputConnections[ocI];
        if( mNeuralConnections.contains( outputConnection ) == false )
        {
            mNeuralConnections.append( outputConnection );
            gatherNeurons( outputConnection->neuron2() );
        }
    }
}

#pragma mark SerializeData implementation

SerializeData::SerializeData()
: mData( json_object() )
{}

SerializeData::SerializeData( const base::String& pName )
: mData( json_object() )
, mName( pName )
{}

SerializeData::SerializeData( const base::String& pName, bool pData )
: mData( json_boolean( pData ) )
, mName( pName )
{}

SerializeData::SerializeData( const base::String& pName, int pData )
: mData( json_integer( pData ) )
, mName( pName )
{}

SerializeData::SerializeData( const base::String& pName, float pData )
: mData( json_real( pData ) )
, mName( pName )
{}

SerializeData::SerializeData( const base::String& pName, const base::String& pData )
: mData( json_string( pData.toStdString().c_str() ) )
, mName( pName )
{}

SerializeData::SerializeData( const base::String& pName, const vis2::Array<SerializeData>& pData)
: mData( json_array() )
, mName( pName )
{
    int arraySize = pData.size();
    for(int i=0; i<arraySize; ++i)
    {
        json_array_append_new(mData, pData[i].mData );
    }
}

SerializeData::SerializeData( json_t *pData )
: mData(pData)
{}

SerializeData::SerializeData( const SerializeData& pData )
: mData( pData.mData )
, mName( pData.mName )
{}

SerializeData::~SerializeData()
{}

const SerializeData&
SerializeData::operator= ( const SerializeData& pData )
{
    mData = pData.mData;
    return *this;
}

bool
SerializeData::hasData(const base::String& pDataName )
{
    json_t* json_data = json_object_get(mData, pDataName.toStdString().c_str() );
    
    if( !json_data ) return 0;
    
    return 1;
}

SerializeData
SerializeData::data( const base::String& pDataName ) const throw (serialize::SerializeException)
{
    //std::cout << "data: " << pDataName.toStdString() << "\n";
    
    json_t* json_data = json_object_get(mData, pDataName.toStdString().c_str() );
    
    if( !json_data ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data %1 Not Found").arg(pDataName), __FILE__, __FUNCTION__, __LINE__ ));
    
    return SerializeData( json_data );
}

SerializeData::operator vis2::Array< SerializeData >() const throw (serialize::SerializeException)
{
    if( json_is_array(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not An Array"), __FILE__, __FUNCTION__, __LINE__ ));
    
    int arraySize = json_array_size(mData);
    
    vis2::Array<SerializeData> serializeDataArray( arraySize );
    
    for(int i=0; i<arraySize; ++i)
    {
        serializeDataArray[i].mData = json_array_get(mData, i);
    }
    
    return serializeDataArray;
}

SerializeData::operator bool() const throw (serialize::SerializeException)
{
    if( json_is_boolean(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not A Boolean"), __FILE__, __FUNCTION__, __LINE__ ));

    return json_is_true(mData);
}

SerializeData::operator int() const throw (serialize::SerializeException)
{
    //std::cout << "SerializeData::operator int()\n";
    
    if( json_is_integer(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not An Integer"), __FILE__, __FUNCTION__, __LINE__ ));
    
    return json_integer_value(mData);
}

SerializeData::operator float() const throw (serialize::SerializeException)
{
    //std::cout << "SerializeData::operator float()\n";
    
    if( json_is_real(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not A Float"), __FILE__, __FUNCTION__, __LINE__ ));
    
    return json_real_value(mData);
}

SerializeData::operator base::String() const throw (serialize::SerializeException)
{
    if( json_is_string(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not A String"), __FILE__, __FUNCTION__, __LINE__ ));
    
    
    return base::String( json_string_value(mData) );
}

SerializeData::operator vis2::Array<int>() const throw (serialize::SerializeException)
{
    //std::cout << "SerializeData::operator vis2::Array<float>()\n";
    
    if( json_is_array(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not An Array"), __FILE__, __FUNCTION__, __LINE__ ));
    
    int arraySize = json_array_size(mData);
    
    vis2::Array<int> dataArray( arraySize );
    
    for(int i=0; i<arraySize; ++i)
    {
        json_t* arrayElement = json_array_get(mData, i);
        
        if( json_is_integer(arrayElement) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Array Element Is Not An Integer"), __FILE__, __FUNCTION__, __LINE__ ));
        
        dataArray[i] = json_integer_value(arrayElement);
    }
    
    return dataArray;
}

SerializeData::operator vis2::Array<float>() const throw (serialize::SerializeException)
{
    //std::cout << "SerializeData::operator vis2::Array<float>()\n";
    
    if( json_is_array(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not An Array"), __FILE__, __FUNCTION__, __LINE__ ));
    
    int arraySize = json_array_size(mData);
    
    vis2::Array<float> dataArray( arraySize );
    
    for(int i=0; i<arraySize; ++i)
    {
        json_t* arrayElement = json_array_get(mData, i);
        
        if( json_is_real(arrayElement) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Array Element Is Not A Real"), __FILE__, __FUNCTION__, __LINE__ ));
        
        dataArray[i] = json_real_value(arrayElement);
    }
    
    return dataArray;
}

SerializeData::operator vis2::Array<base::String>() const throw (serialize::SerializeException)
{
    //std::cout << "SerializeData::operator vis2::Array<base::String>()\n";
    
    if( json_is_array(mData) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Data Is Not An Array"), __FILE__, __FUNCTION__, __LINE__ ));
    
    int arraySize = json_array_size(mData);
    
    vis2::Array<base::String> dataArray( arraySize );
    
    for(int i=0; i<arraySize; ++i)
    {
        json_t* arrayElement = json_array_get(mData, i);
        
        if( json_is_string(arrayElement) == false ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Array Element Is Not A String"), __FILE__, __FUNCTION__, __LINE__ ));
        
        dataArray[i] = json_string_value(arrayElement);
    }
    
    return dataArray;
}


void
SerializeData::add( const base::String& pName, const SerializeData& pData )
{
    json_object_set_new(mData, pName.toStdString().c_str(), pData.mData);
}

void
SerializeData::add( const base::String& pName, bool pData )
{
    json_object_set_new(mData, pName.toStdString().c_str(), json_boolean(pData) );
}

void
SerializeData::add( const base::String& pName, int pData )
{
    json_object_set_new(mData, pName.toStdString().c_str(), json_integer(pData) );
}

void
SerializeData::add( const base::String& pName, float pData )
{
    json_object_set_new(mData, pName.toStdString().c_str(), json_real(pData) );
}

void
SerializeData::add( const base::String& pName, const base::String& pData )
{
    json_object_set_new(mData, pName.toStdString().c_str(), json_string(pData.toStdString().c_str()) );
}

void
SerializeData::add( const base::String& pName, const vis2::Array<bool>& pData )
{
    json_t *arrayData = json_array();
    
    int arraySize = pData.size();
    for(int i=0; i<arraySize; ++i)
    {
        json_array_append_new(arrayData, json_boolean( pData[i] ) );
    }
    
    json_object_set_new(mData, pName.toStdString().c_str(), arrayData);
}

void
SerializeData::add( const base::String& pName, const vis2::Array<int>& pData )
{
    json_t *arrayData = json_array();
    
    int arraySize = pData.size();
    for(int i=0; i<arraySize; ++i)
    {
        json_array_append_new(arrayData, json_integer( pData[i] ) );
    }
    
    json_object_set_new(mData, pName.toStdString().c_str(), arrayData);
}

void
SerializeData::add( const base::String& pName, const vis2::Array<float>& pData )
{
    json_t *arrayData = json_array();
    
    int arraySize = pData.size();
    for(int i=0; i<arraySize; ++i)
    {
        json_array_append_new(arrayData, json_real( pData[i] ) );
    }
    
    json_object_set_new(mData, pName.toStdString().c_str(), arrayData);
}

void
SerializeData::add( const base::String& pName, const vis2::Array<base::String>& pData )
{
    json_t *arrayData = json_array();
    
    int arraySize = pData.size();
    for(int i=0; i<arraySize; ++i)
    {
        json_array_append_new(arrayData, json_string(pData[i].toStdString().c_str()) );
    }
    
    json_object_set_new(mData, pName.toStdString().c_str(), arrayData);
}

void
SerializeData::add( const base::String& pName, const vis2::Array<SerializeData>& pData )
{
    json_t *arrayData = json_array();
  
    int arraySize = pData.size();
    for(int i=0; i<arraySize; ++i)
    {
        json_array_append_new(arrayData, pData[i].mData);
    }
    
    json_object_set_new(mData, pName.toStdString().c_str(), arrayData);
}

#pragma mark SerializeTools implementation


void
SerializeTools::restoreSimulation( const base::String& pFileName ) throw (serialize::SerializeException)
{
    try
    {
        SerializeData simulationData = restore(pFileName);
        deserializeSimulation( simulationData );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::restoreCreature( const base::String& pFileName, const base::String& pCreatureName, const vis2::Vector3f& pCreaturePosition, const vis2::Vector3f& pCreatureDirection, float pCreatureScale ) throw (serialize::SerializeException)
{
    try
    {
        SerializeData creatureData = restore(pFileName);
        deserializeCreature( pCreatureName, pCreaturePosition, pCreatureDirection, pCreatureScale, creatureData );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::restoreVisualization( const base::String& pFileName ) throw (serialize::SerializeException)
{
    try
    {
        SerializeData visualizationData = restore(pFileName);
        deserializeVisualization( visualizationData );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::restoreSkeletons( const base::String& pFileName ) throw (serialize::SerializeException)
{
    try
    {
        SerializeData skeletonsData = restore(pFileName);
        deserializeSkeletons( skeletonsData );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::saveSimulation(const base::String& pFileName ) throw (serialize::SerializeException)
{
    try
    {
        SerializeData simimulationData = serializeSimulation();
        save( simimulationData, pFileName );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::saveCreature( const base::String& pSegmentName, const base::String& pFileName )
{
    try
    {
        SerializeData creatureData = serializeCreature(pSegmentName);
        save( creatureData, pFileName );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::saveSkeletons(const base::String& pFileName ) throw (serialize::SerializeException)
{
    try
    {
        SerializeData skeletonsData = serializeSkeletons();
        save( skeletonsData, pFileName );
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

void
SerializeTools::save( const SerializeData& pData, const base::String& pFileName ) throw (serialize::SerializeException)
{
    int result = json_dump_file(pData.mData, pFileName.toStdString().c_str(), JSON_INDENT(2) );
    
    if( result < 0 ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Filed to Save File %1").arg(pFileName), __FILE__, __FUNCTION__, __LINE__ ));
}

SerializeData
SerializeTools::restore( const base::String& pFileName ) throw (serialize::SerializeException)
{
    json_error_t error;
    
    json_t* json_data = json_load_file(pFileName.toStdString().c_str(), JSON_INDENT(2), &error);
    
    if( !(json_data) ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Filed to Load File %1").arg(pFileName), __FILE__, __FUNCTION__, __LINE__ ));
    
    return SerializeData( json_data );
}

SerializeData
SerializeTools::serializeSimulation()
{
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();
    SpringSimulation3D& springSimulation = SpringSimulation3D::get();
    BodySimulation& bodySimulation = BodySimulation::get();
    
    SerializeData simulationData;
    
    /////////////////////////
    // Simulation Settings //
    /////////////////////////
    
    SerializeData simulationSettings;
    simulationData.add("SimulationSettings", simulationSettings);
    
    simulationSettings.add( "SpringStepSize", bodySimulation.springStepSize() );
    simulationSettings.add( "SpringStepCount", bodySimulation.springStepCount() );
    
    ////////////////
    // Boundaries //
    ////////////////
    
    const QVector< Boundary* >& boundaries = bodySimulation.boundaries();
    int boundaryCount = boundaries.size();
    vis2::PolyLine* boundaryCollisionContour;
    
    vis2::Array<SerializeData> boundariesData(boundaryCount);
    simulationData.add("Boundaries", boundariesData);
    
    Boundary* boundary;
    
    for(int bI=0; bI<boundaryCount; ++bI)
    {
        boundary = boundaries[bI];
        
        SerializeData boundaryData;
        boundariesData[bI].add( "Boundary", boundaryData );
        
        boundaryData.add("Index", bI);
        boundaryData.add("Name", boundary->name());
        boundaryData.add("OuterBoundary", boundary->outerBoundary());
        boundaryData.add("RepulsionDistance", boundary->repulsionDistance());
        boundaryData.add("RepulsionAmount", boundary->repulsionAmount());
        boundaryData.add("Coordinates", boundary->vertices());
    }
    
//    ////////////////////////
//    // Collision Contours //
//    ////////////////////////
//    
//    const QVector< vis2::PolyLine* >& collisionContours = bodySimulation.collisionContours();
//    int collisionContourCount = collisionContours.size();
//    vis2::PolyLine* collisionContour;
//    
//    vis2::Array<SerializeData> collisionContoursData(collisionContourCount);
//    simulationData.add("CollisionContours", collisionContoursData);
//    
//    for(int ccI=0; ccI<collisionContourCount; ++ccI)
//    {
//        collisionContour = collisionContours[ccI];
//        
//        SerializeData collisionContourData;
//        collisionContoursData[ccI].add( "CollisionContour", collisionContourData );
//        
//        collisionContourData.add("Index", ccI);
//        
//        QVector< vis2::Vector3f >& collisionVertices = collisionContour->vertices();
//        int vertexCount = collisionVertices.size();
//        int vertexCoordinateCount = vertexCount * 3;
//        
//        vis2::Array<float> vertexCoordinates(vertexCoordinateCount);
//        
//        for(int vI=0, vcI=0; vI<vertexCount; ++vI)
//        {
//            const vis2::Vector3f& vertex = collisionVertices[vI];
//            
//            for(int d=0; d<3; ++d, ++vcI)
//            {
//                vertexCoordinates[vcI] = vertex[d];
//            }
//        }
//        
//        collisionContourData.add("Coordinates", vertexCoordinates);
//    }
    
    ////////////////////
    // Neural Network //
    ////////////////////
    
    SerializeData neuralNetworkData;
    simulationData.add("NeuralNetwork", neuralNetworkData );
    
    // neurons
    const QVector< Neuron* >& neurons = neuralSimulation.neurons();
    int neuronCount = neurons.size();
    Neuron* neuron;
    
    vis2::Array<SerializeData> neuronsData(neuronCount);
    neuralNetworkData.add("Neurons", neuronsData);
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        neuron = neurons[nI];
        
        SerializeData neuronData;
        neuronsData[nI].add( "Neuron", neuronData );
        
        //neuronData.add("Index", nI);
        neuronData.add("Name", neuron->name() );
        neuronData.add("Activity", neuron->activity() );
        neuronData.add("MinActivity", neuron->minActivity() );
        neuronData.add("MaxActivity", neuron->maxActivity() );
        neuronData.add("Gain", neuron->gain() );
        neuronData.add("Decay", neuron->decay() );
        neuronData.add("FireThreshold", neuron->fireThreshold() );
        neuronData.add("FireDecay", neuron->fireDecay() );
        neuronData.add("RefractoryPeriod", neuron->refractoryPeriod() );
    }
    
    // connections
    int totalConnectionCount = 0;
    for(int nI=0; nI<neuronCount; ++nI) totalConnectionCount += neurons[nI]->outputConnectionCount();
    NeuralConnection* connection;
    
    vis2::Array<SerializeData> connectionsData(totalConnectionCount);
    neuralNetworkData.add("Connections", connectionsData);
    
    for(int nI=0, tcI=0; nI<neuronCount; ++nI)
    {
        QVector< NeuralConnection* >& connections = neurons[nI]->outputConnections();
        int connectionCount = connections.size();
        
        for(int cI=0; cI<connectionCount; ++cI, ++tcI)
        {
            connection = connections[cI];
            
            SerializeData connectionData;
            connectionsData[tcI].add( "Connection", connectionData );
            
            //connectionData.add("Index", tcI);
            connectionData.add("Neuron1", connection->neuron1()->name() );
            connectionData.add("Neuron2", connection->neuron2()->name() );
            connectionData.add("Scale", connection->scale() );
            connectionData.add("Delay", connection->delay() );
        }
    }
    
    ///////////////////
    // Spring System //
    ///////////////////
    
    SerializeData springSystemData;
    simulationData.add("SpringSystem",springSystemData);
    
    // settings
    SerializeData springSystemSettingsData;
    springSystemData.add("Settings", springSystemSettingsData);
    
    const vis2::Vector3f& gravity = springSimulation.gravity();
    float damping = springSimulation.damping();
    float viscosityScale = springSimulation.viscosityScale();
    float propulsionScale = springSimulation.propulsionScale();
    
    springSystemSettingsData.add( "Gravity", vis2::Array<float>( gravity.x, gravity.y, gravity.z ) );
    springSystemSettingsData.add( "Damping", damping );
    springSystemSettingsData.add( "ViscosityScale", viscosityScale );
    springSystemSettingsData.add( "PropulsionScale", propulsionScale );

    // mass points
    const QVector< MassPoint3D* > massPoints = springSimulation.massPoints();
    int massPointCount = massPoints.size();
    MassPoint3D* massPoint;
    
    vis2::Array<SerializeData> massPointsData(massPointCount);
    springSystemData.add("MassPoints", massPointsData);
    
    for(int mpI=0; mpI<massPointCount; ++mpI)
    {
        massPoint = massPoints[mpI];
        
        SerializeData massPointData;
        massPointsData[mpI].add( "MassPoint", massPointData );
        
        massPointData.add("Index", mpI);
        massPointData.add("Mass", massPoint->mass());
        massPointData.add("Position", vis2::Array<float>( massPoint->position().x, massPoint->position().y, massPoint->position().z )  );
        massPointData.add("Velocity", vis2::Array<float>( massPoint->velocity().x, massPoint->velocity().y, massPoint->velocity().z )  );
    }
    
    // springs
    const QVector< Spring3D* > springs = springSimulation.springs();
    int springCount = springs.size();
    
    vis2::Array<SerializeData> springsData(springCount);
    springSystemData.add("Springs", springsData);
    DirSpring3D* spring;
    
    for(int sI=0; sI<springCount; ++sI)
    {
        spring = static_cast<DirSpring3D*>( springs[sI] );
        
        SerializeData springData;
        springsData[sI].add( "Spring", springData );
        
        springData.add("Index", sI);
        springData.add("MassPoint1", massPoints.indexOf(spring->massPoint1()));
        springData.add("MassPoint2", massPoints.indexOf(spring->massPoint2()));
        springData.add("RestLength", spring->restLength() );
        springData.add("RestDirection", vis2::Array<float>( spring->restDir().x, spring->restDir().y, spring->restDir().z ) );
        springData.add("Stiffness", spring->stiffness() );
        springData.add("DirStiffness", spring->dirStiffness() );
        springData.add("Damping", spring->damping() );
    }
    
    ///////////////////
    // motor neurons //
    ///////////////////

    const QVector< MotorNeuron* >& motorNeurons = bodySimulation.motorNeurons();
    int motorNeuronCount = motorNeurons.size();
    MotorNeuron* motorNeuron;
    DirMotor* dirMotor;
    LengthMotor* lengthMotor;
    
    vis2::Array<SerializeData> motorNeuronsData(motorNeuronCount);
    simulationData.add("MotorNeurons", motorNeuronsData);
    
    for(int mnI=0; mnI<motorNeuronCount; ++mnI)
    {
        motorNeuron = motorNeurons[mnI];
        
        SerializeData motorNeuronData;
        motorNeuronsData[mnI].add("MotorNeuron", motorNeuronData);
        
        motorNeuronData.add("Name", motorNeuron->name());
        motorNeuronData.add("Neuron", motorNeuron->neuron()->name());
        motorNeuronData.add("BodySegment", motorNeuron->segment()->name());
        motorNeuronData.add("Spring", motorNeuron->segment()->springIndex( motorNeuron->spring() ) );
        motorNeuronData.add("MinActivity", motorNeuron->minActivity());
        motorNeuronData.add("MaxActivity", motorNeuron->maxActivity());
        
        dirMotor = dynamic_cast<DirMotor*>(motorNeuron);
        if( dirMotor != NULL )
        {
            motorNeuronData.add("Type", base::String("DirMotor") );
            
            const vis2::Vector3f& minDir = dirMotor->minDirection();
            const vis2::Vector3f& maxDir = dirMotor->maxDirection();
            
            motorNeuronData.add("MinDirection", vis2::Array<float>( minDir.x, minDir.y, minDir.z ));
            motorNeuronData.add("MaxDirection", vis2::Array<float>( maxDir.x, maxDir.y, maxDir.z ));
            
            continue;
        }
        
        lengthMotor = dynamic_cast<LengthMotor*>(motorNeuron);
        if( lengthMotor != NULL )
        {
            motorNeuronData.add("Type", base::String("LengthMotor") );
            
            float minLength = lengthMotor->minLength();
            float maxLength = lengthMotor->maxLength();
            
            motorNeuronData.add("MinLength", minLength);
            motorNeuronData.add("MaxLength", maxLength);
            
            continue;
        }
    }
    
    ////////////////////
    // sensor neurons //
    ////////////////////
    
    const QVector< SensorNeuron* >& sensorNeurons = bodySimulation.sensorNeurons();
    int sensorNeuronCount = sensorNeurons.size();
    SensorNeuron* sensorNeuron;
    DirSensor* dirSensor;
    LengthSensor* lengthSensor;
    
    vis2::Array<SerializeData> sensorNeuronsData(sensorNeuronCount);
    simulationData.add("SensorNeurons", sensorNeuronsData);
    
    for(int snI=0; snI<sensorNeuronCount; ++snI)
    {
        sensorNeuron = sensorNeurons[snI];
        
        SerializeData sensorNeuronData;
        sensorNeuronsData[snI].add("SensorNeuron", sensorNeuronData);
        
        sensorNeuronData.add("Name", sensorNeuron->name());
        sensorNeuronData.add("Neuron", sensorNeuron->neuron()->name());
        if( sensorNeuron->segment() != NULL)
        {
            sensorNeuronData.add("BodySegment", sensorNeuron->segment()->name());
            sensorNeuronData.add("Spring", sensorNeuron->segment()->springIndex( sensorNeuron->spring() ) );
        }
        else
        {
            sensorNeuronData.add("BodySegment", base::String(""));
            sensorNeuronData.add("Spring", springs.indexOf( const_cast<DirSpring3D*>(sensorNeuron->spring())) );
        }
        
        dirSensor = dynamic_cast<DirSensor*>(sensorNeuron);
        if( dirSensor != NULL )
        {
            sensorNeuronData.add("Type", base::String("DirSensor") );
            
            const vis2::Vector3f& minDir = dirSensor->minDirection();
            const vis2::Vector3f& maxDir = dirSensor->maxDirection();
            
            sensorNeuronData.add("MinDirection", vis2::Array<float>( minDir.x, minDir.y, minDir.z ));
            sensorNeuronData.add("MaxDirection", vis2::Array<float>( maxDir.x, maxDir.y, maxDir.z ));
            
            continue;
        }
        
        lengthSensor = dynamic_cast<LengthSensor*>(sensorNeuron);
        if( lengthSensor != NULL )
        {
            sensorNeuronData.add("Type", base::String("LengthSensor") );
            
            float minLength = lengthSensor->minLength();
            float maxLength = lengthSensor->maxLength();
            
            sensorNeuronData.add("MinLength", minLength);
            sensorNeuronData.add("MaxLength", maxLength);
            
            continue;
        }
    }
    
    ////////////////
    // Body Nodes //
    ////////////////
    
    const QVector<BodyNode*> bodyNodes = bodySimulation.bodyNodes();
    int bodyNodeCount = bodyNodes.size();
    BodyNode* bodyNode;
    
    vis2::Array<SerializeData> bodyNodesData(bodyNodeCount);
    simulationData.add("BodyNodes", bodyNodesData);
    
    for(int bnI=0; bnI<bodyNodeCount; ++bnI)
    {
        bodyNode = bodyNodes[bnI];
        
        SerializeData bodyNodeData;
        bodyNodesData[bnI].add( "BodyNode", bodyNodeData );
        
        bodyNodeData.add("Index", bnI );
        bodyNodeData.add("BodySegment", bodyNode->bodySegment()->name() );
        bodyNodeData.add("AttachmentIndex", bodyNode->attachmentIndex() );
        
        if( bodyNode->previousNode() != NULL ) bodyNodeData.add("PreviousNode", bodyNodes.indexOf( const_cast<BodyNode*>(bodyNode->previousNode())));
        else bodyNodeData.add("PreviousNode", -1);
        
        const QVector< BodyNode* >& nextNodes = bodyNode->nextNodes();
        int nextNodeCount = nextNodes.size();
        BodyNode* nextNode;
        
        vis2::Array< int > nextNodeIndices(nextNodeCount);
        for(int nnI=0; nnI<nextNodeCount; ++nnI)
        {
            nextNode = nextNodes[nnI];
            nextNodeIndices[nnI] = bodyNodes.indexOf(nextNode);
        }
        bodyNodeData.add("NextNodes", nextNodeIndices );
    }
    
    ///////////////////
    // Body Segments //
    ///////////////////
    
    SerializeData bodySegmentSystemData;
    simulationData.add("BodySegmentSystem",bodySegmentSystemData);
    
    bodySegmentSystemData.add("SpringLength", BodySegment::sSpringLength);
    bodySegmentSystemData.add("SpringLengthStiffness", BodySegment::sSpringLengthStiffness);
    bodySegmentSystemData.add("SpringDirStiffness", BodySegment::sSpringDirStiffness);
    bodySegmentSystemData.add("SpringDamping", BodySegment::sSpringDamping);
    bodySegmentSystemData.add("PointMass", BodySegment::sPointMass);
    bodySegmentSystemData.add("Width", BodySegment::sWidth);
    
    const QVector<BodySegment*> bodySegments = bodySimulation.bodySegments();
    int bodySegmentCount = bodySegments.size();
    BodySegment* bodySegment;
    
    vis2::Array<SerializeData> bodySegmentsData(bodySegmentCount);
    bodySegmentSystemData.add("BodySegments", bodySegmentsData);
    
    const QMultiHash< BodySegment*, Boundary* >& boundaryMap = bodySimulation.mSegmentBoundaryMap;
    //const QHash< BodySegment*, int >& collisionContourMap = bodySimulation.mSegmentCollisionContourMap;
    
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        bodySegment = bodySegments[bsI];
        
        SerializeData bodySegmentData;
        bodySegmentsData[bsI].add( "BodySegment", bodySegmentData );
        
        bodySegmentData.add("Index", bsI);
        bodySegmentData.add("Id", bodySegment->mId);
        bodySegmentData.add("Name", bodySegment->mName);
        bodySegmentData.add("BodyNode", bodyNodes.indexOf(bodySegment->node()));
        bodySegmentData.add("SpringLength", bodySegment->mSpringLength);
        bodySegmentData.add("PointMass", bodySegment->mPointMass);
        bodySegmentData.add("SpringLengthStiffness", bodySegment->mSpringLengthStiffness);
        bodySegmentData.add("SpringDirStiffness", bodySegment->mSpringDirStiffness);
        bodySegmentData.add("SpringDamping", bodySegment->mSpringDamping);
        bodySegmentData.add("RootFixed", bodySegment->mRootFixed);
        bodySegmentData.add("TipFixed", bodySegment->mTipFixed);
        bodySegmentData.add("Width", bodySegment->mWidth);
        
        SerializeData rootPositionData;
        bodySegmentData.add("RootPosition", vis2::Array<float>( bodySegment->mRootPosition.x, bodySegment->mRootPosition.y, bodySegment->mRootPosition.z ) );
        
        SerializeData widthProfileData;
        int widthProfileSize = bodySegment->mWidthProfile.size();
        vis2::Array<float> widthprofile(widthProfileSize);
        for(int wpI=0; wpI<widthProfileSize; ++wpI) widthprofile[wpI] = bodySegment->mWidthProfile[wpI];
        bodySegmentData.add("WidthProfile", widthprofile );
        
        if( boundaryMap.contains( bodySegment ) )
        {
            QList< Boundary* > boundaries = boundaryMap.values(bodySegment);
            int boundaryCount = boundaries.size();
            
            vis2::Array<base::String> boundaryNames(boundaryCount);
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaryNames[bI] = boundaries[bI]->name();
            }
            
            bodySegmentData.add("Boundaries", boundaryNames);
        }
        
//        if( collisionContourMap.contains( bodySegment ) ) bodySegmentData.add("CollisionContour", collisionContourMap.value(bodySegment));
//        else bodySegmentData.add("CollisionContour", -1);
        
        const QVector<DirSpring3D*>& bodySegmentSprings = bodySegment->springs();
        int bodySegmentSpringCount = bodySegmentSprings.size();
        
        vis2::Array<int> springsArray(bodySegmentSpringCount);
        for(int sI=0; sI<bodySegmentSpringCount; ++sI)
        {
            springsArray[sI] = springs.indexOf( bodySegmentSprings[sI] );
        }
        
        bodySegmentData.add("Springs", springsArray);
    }
    
    //////////////////////////
    // Skeleton Attachments //
    //////////////////////////
    
    const QVector< SkeletonAttachment* >& skeletonAttachments = bodySimulation.mSkeletonAttachments;
    int skeletonAttachmentCount = skeletonAttachments.size();
    SkeletonAttachment* skeletonAttachment;
    
    vis2::Array<SerializeData> skeletonAttachmentsData(skeletonAttachmentCount);
    simulationData.add("SkeletonAttachments", skeletonAttachmentsData);
    
    for(int saI=0; saI<skeletonAttachmentCount; ++saI)
    {
        skeletonAttachment = skeletonAttachments[saI];
        
        SerializeData skeletonAttachmentData;
        skeletonAttachmentsData[saI].add("SkeletonAttachment",skeletonAttachmentData);
        
        skeletonAttachmentData.add("Name", skeletonAttachment->name());
        skeletonAttachmentData.add("Segment", skeletonAttachment->segmentName());
        skeletonAttachmentData.add("MassPoint", skeletonAttachment->massPointIndex());
        skeletonAttachmentData.add("Spring", skeletonAttachment->springIndex());
        skeletonAttachmentData.add("Skeleton", skeletonAttachment->skeletonIndex());
        skeletonAttachmentData.add("SkeletonJoint1", skeletonAttachment->skelJoint1Name());
        skeletonAttachmentData.add("SkeletonJoint2", skeletonAttachment->skelJoint2Name());
        skeletonAttachmentData.add("AttachmentOffset", skeletonAttachment->attachmentOffset());
        skeletonAttachmentData.add("Mirrored", static_cast<int>(skeletonAttachment->mirrored()));
    }
    
    return simulationData;
}

void
SerializeTools::deserializeSimulation( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        NeuralSimulation& neuralSimulation = NeuralSimulation::get();
        SpringSimulation3D& springSimulation = SpringSimulation3D::get();
        BodySimulation& bodySimulation = BodySimulation::get();
        
        /////////////////////////
        // Simulation Settings //
        /////////////////////////
        
        SerializeData simulationSettings = pData.data("SimulationSettings");
        
        float springStepSize = simulationSettings.data("SpringStepSize");
        int springStepCount = simulationSettings.data("SpringStepCount");

        bodySimulation.setSpringSimStepSize(springStepSize);
        bodySimulation.setSpringSimStepCount(springStepCount);
        
        
        ////////////////
        // Boundaries //
        ////////////////

        vis2::Array<SerializeData> boundariesData = pData.data( "Boundaries" );
        int boundaryCount = boundariesData.size();
        
        vis2::Array< const Boundary* > boundariesArray(boundaryCount);
        
        for(int bI=0; bI<boundaryCount; ++bI)
        {
            SerializeData boundaryData = boundariesData[bI].data("Boundary");
            
            base::String boundaryName = boundaryData.data("Name");
            bool outerBoundary = boundaryData.data("OuterBoundary");
            float repulsionDistance = boundaryData.data("RepulsionDistance");
            float repulsionAmount = boundaryData.data("RepulsionAmount");
            vis2::Array<float> vertices = boundaryData.data("Coordinates");
            
            bodySimulation.addBoundary( Boundary( boundaryName, vertices, outerBoundary, repulsionDistance, repulsionAmount) );
            
            boundariesArray[bI] = bodySimulation.boundary(boundaryName);
        }
        
//        ////////////////////////
//        // Collision Contours //
//        ////////////////////////
//        
//        vis2::Array<SerializeData> collisionContoursData = pData.data( "CollisionContours" );
//        int collisionContourCount = collisionContoursData.size();
//        
//        vis2::Array< vis2::PolyLine > collisionContoursArray(collisionContourCount);
//        
//        for(int ccI=0; ccI<collisionContourCount; ++ccI)
//        {
//            SerializeData collisionContourData = collisionContoursData[ccI].data("CollisionContour");
//            
//            int collisionContourIndex = collisionContourData.data("Index");
//            vis2::Array<float> vertexCoordinates = collisionContourData.data("Coordinates");
//            int vertexCount = vertexCoordinates.size() / 3;
//            
//            QVector< vis2::Vector3f > collisionVertices(vertexCount);
//            vis2::Vector3f vertex;
//            
//            for(int vI=0, vcI=0; vI<vertexCount; ++vI)
//            {
//                for(int d=0; d<3; ++d, ++vcI)
//                {
//                    vertex[d] = vertexCoordinates[vcI];
//                }
//                
//                collisionVertices[vI] = vertex;
//            }
//            
//            collisionContoursArray[collisionContourIndex] = vis2::PolyLine( collisionVertices );
//        }
//        
//        for(int ccI=0; ccI<collisionContourCount; ++ccI)
//        {
//            bodySimulation.addCollisionContour( collisionContoursArray[ccI] );
//        }
        
        ////////////////////
        // Neural Network //
        ////////////////////
        
        SerializeData neuralNetworkData = pData.data("NeuralNetwork");
        
        // neurons
        
        vis2::Array<SerializeData> neuronsData = neuralNetworkData.data("Neurons");
        int neuronCount = neuronsData.size();
        Neuron* neuron;
        
        for(int nI=0; nI<neuronCount; ++nI)
        {
            SerializeData neuronData = neuronsData[nI].data("Neuron");
            
            base::String name = neuronData.data("Name");
            float activity = neuronData.data("Activity");
            float minActivity = neuronData.data("MinActivity");
            float maxActivity = neuronData.data("MaxActivity");
            float gain = neuronData.data("Gain");
            float decay = neuronData.data("Decay");
            float fireThreshold = neuronData.data("FireThreshold");
            float fireDecay = neuronData.data("FireDecay");
            int refractoryPeriod = neuronData.data("RefractoryPeriod");
            
            neuron = new Neuron( name, activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, refractoryPeriod );
        }
        
        // connections
        vis2::Array<SerializeData> connectionsData = neuralNetworkData.data("Connections");
        int connectionCount = connectionsData.size();
        
        for(int cI=0; cI<connectionCount; ++cI)
        {
            SerializeData connectionData = connectionsData[cI].data("Connection");
            
            base::String neuron1Name = connectionData.data("Neuron1");
            base::String neuron2Name = connectionData.data("Neuron2");
            float scale = connectionData.data("Scale");
            int delay = connectionData.data("Delay");
           
            Neuron* neuron1 = neuralSimulation.neuron(neuron1Name);
            Neuron* neuron2 = neuralSimulation.neuron(neuron2Name);
            
            if( neuron1 == NULL) throw(serialize::SerializeException( "ERR_Serialize", base::String("Failed to Create Neural Connection because Neuron %1 Was Not Found").arg(neuron1Name), __FILE__, __FUNCTION__, __LINE__ ));
            if( neuron2 == NULL) throw(serialize::SerializeException( "ERR_Serialize", base::String("Failed to Create Neural Connection because Neuron %1 Was Not Found").arg(neuron2Name), __FILE__, __FUNCTION__, __LINE__ ));
            
            neuron1->connect(neuron2, scale, delay);
        }
        
        ///////////////////
        // Spring System //
        ///////////////////
        
        SerializeData springSystemData = pData.data("SpringSystem");
        
        // settings
    
        SerializeData springSystemSettingsData = springSystemData.data("Settings");
        vis2::Array<float> gravity = springSystemSettingsData.data("Gravity");        
        float damping = springSystemSettingsData.data("Damping");
        float viscosityScale = springSystemSettingsData.data("ViscosityScale");
        float propulsionScale = springSystemSettingsData.data("PropulsionScale");
        
        springSimulation.setGravity( vis2::Vector3f( gravity[0], gravity[1], gravity[2] ) );
        springSimulation.setDamping(damping);
        springSimulation.setViscosityScale(viscosityScale);
        springSimulation.setPropulsionScale(propulsionScale);
        
        // mass points
        
        vis2::Array<SerializeData> massPointsData = springSystemData.data("MassPoints");
        int massPointCount = massPointsData.size();
        vis2::Array< MassPoint3D* > massPointsArray( massPointCount );
        
        for(int mpI=0; mpI<massPointCount; ++mpI)
        {
            SerializeData massPointData = massPointsData[mpI].data("MassPoint");
            
            int index = massPointData.data("Index");
            float mass = massPointData.data("Mass");
            vis2::Array<float> position = massPointData.data("Position");
            vis2::Array<float> velocity = massPointData.data("Velocity");
            
            massPointsArray[index] = new MassPoint3D( mass, vis2::Vector3f( position[0], position[1], position[2] ) );
            massPointsArray[index]->setVelocity( vis2::Vector3f( velocity[0], velocity[1], velocity[2] ) );
        }
        
        // springs
        
        vis2::Array<SerializeData> springsData = springSystemData.data("Springs");
        int springCount = springsData.size();
        vis2::Array< DirSpring3D* > springsArray( springCount );
        
        for(int spI=0; spI<springCount; ++spI)
        {
            SerializeData springData = springsData[spI].data("Spring");
            
            int index = springData.data("Index");
            int massPoint1Index = springData.data("MassPoint1");
            int massPoint2Index = springData.data("MassPoint2");
            float restLength = springData.data("RestLength");
            vis2::Array<float> restDir = springData.data("RestDirection");
            float stiffness = springData.data("Stiffness");
            float dirStiffness = springData.data("DirStiffness");
            float damping = springData.data("Damping");

            springsArray[index] = new DirSpring3D( massPointsArray[massPoint1Index], massPointsArray[massPoint2Index], restLength, stiffness, vis2::Vector3f( restDir[0], restDir[1], restDir[2] ), dirStiffness, damping );
            
            springSimulation.addSpring( springsArray[index] );
        }
        
        ///////////////////
        // Body Segments //
        ///////////////////
        
        SerializeData bodySegmentSystemData = pData.data("BodySegmentSystem");
        
        float springLength = bodySegmentSystemData.data("SpringLength");
        float springLengthStiffness = bodySegmentSystemData.data("SpringLengthStiffness");
        float springDirStiffness = bodySegmentSystemData.data("SpringDirStiffness");
        float springDamping = bodySegmentSystemData.data("SpringDamping");
        float pointMass = bodySegmentSystemData.data("PointMass");
        float width = bodySegmentSystemData.data("Width");
        
        BodySegment::configureSpringLength(springLength);
        BodySegment::configureSpringLengthStiffness(springLengthStiffness);
        BodySegment::configureSpringDirStiffness(springDirStiffness);
        BodySegment::configureSpringDamping(springDamping);
        BodySegment::configurePointMass(pointMass);
        BodySegment::configureWidth(width);
        
        vis2::Array<SerializeData> bodySegmentsData = bodySegmentSystemData.data("BodySegments");
        int bodySegmentCount = bodySegmentsData.size();
        BodySegment* bodySegment;
        
        for(int bsI=0; bsI<bodySegmentCount; ++bsI)
        {
            SerializeData bodySegmentData = bodySegmentsData[bsI].data("BodySegment");
            
            base::String name = bodySegmentData.data("Name");
            int bodyNodeIndex = bodySegmentData.data("BodyNode");
            float springLength = bodySegmentData.data("SpringLength");
            float pointMass = bodySegmentData.data("PointMass");
            float springLengthStiffness = bodySegmentData.data("SpringLengthStiffness");
            float springDirStiffness = bodySegmentData.data("SpringDirStiffness");
            float springDamping = bodySegmentData.data("SpringDamping");
            bool rootFixed = bodySegmentData.data("RootFixed");
            bool tipFixed = bodySegmentData.data("TipFixed");
            float width = bodySegmentData.data("Width");
            //vis2::Array<float> rootPosition = bodySegmentData.data("RootPosition");
            vis2::Array<float> widthProfileArray = bodySegmentData.data("WidthProfile");
            int widthProfileCount = widthProfileArray.size();
            QVector<float> widthProfile(widthProfileCount);
            for(int wI=0; wI<widthProfileCount; ++wI) widthProfile[wI] = widthProfileArray[wI];
            
            //int collisionContourIndex = bodySegmentData.data("CollisionContour");
            vis2::Array<int> springIndicesArray = bodySegmentData.data("Springs");
            int springCount = springIndicesArray.size();
            QVector<DirSpring3D*> bodySegmentSprings( springCount );
            for(int sI=0; sI<springCount; ++sI) bodySegmentSprings[sI] = springsArray[ springIndicesArray[sI] ];
            
            bodySegment = new BodySegment(name, bodySegmentSprings, widthProfile);
            bodySegment->setSpringLength(springLength);
            bodySegment->setPointMass(pointMass);
            bodySegment->setSpringLengthStiffness(springLengthStiffness);
            bodySegment->setSpringDirStiffness(springDirStiffness);
            bodySegment->setSpringDamping(springDamping);
            bodySegment->fixRoot(rootFixed);
            bodySegment->fixTip(tipFixed);
            bodySegment->setWidth(width);
            
            try
            {
                vis2::Array<base::String> boundaryNames = bodySegmentData.data("Boundaries");
                int boundaryCount = boundaryNames.size();
                
                for(int bI=0; bI<boundaryCount; ++bI)
                {
                    bodySimulation.addBoundaryAssignment(name, boundaryNames[bI]);
                }
            }
            catch(serialize::SerializeException& e)
            {}
            
//            if( collisionContourIndex > -1 ) bodySimulation.assignCollisionContour(name, collisionContourIndex);
        }
        
        ////////////////
        // Body Nodes //
        ////////////////
                
        vis2::Array<SerializeData> bodyNodesData = pData.data("BodyNodes");
        int bodyNodeCount = bodyNodesData.size();
        vis2::Array<BodyNode*> bodyNodesArray(bodyNodeCount);
        BodyNode* bodyNode;
        
        for(int bnI=0; bnI<bodyNodeCount; ++bnI)
        {
            SerializeData bodyNodeData = bodyNodesData[bnI].data("BodyNode");
            
            int index = bodyNodeData.data("Index");
            base::String bodySegmentName = bodyNodeData.data("BodySegment");
            
            //std::cout << "bnI " << bnI << " index " << index << " seg name " << bodySegmentName.toStdString() << "\n";
            
            BodySegment* bodySegment = bodySimulation.bodySegment(bodySegmentName);
            
            if( bodySegment == NULL ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Failed to Create Body Node because Body Segment %1 Was Not Found").arg(bodySegmentName), __FILE__, __FUNCTION__, __LINE__ ));
            
            bodyNodesArray[index] = bodySegment->node();
        }
        
        for(int bnI=0; bnI<bodyNodeCount; ++bnI)
        {
            SerializeData bodyNodeData = bodyNodesData[bnI].data("BodyNode");
            
            int index = bodyNodeData.data("Index");
            int attachmentIndex = bodyNodeData.data("AttachmentIndex");
            int previousNodeIndex = bodyNodeData.data("PreviousNode");
            //vis2::Array<int> nextNodesIndices = bodyNodeData.data("NextNodes");

            if(previousNodeIndex >= 0) bodyNodesArray[previousNodeIndex]->directAttach( bodyNodesArray[index], attachmentIndex );
        }
        
        ///////////////////
        // motor neurons //
        ///////////////////
        
        vis2::Array<SerializeData> motorNeuronsData = pData.data("MotorNeurons");
        int motorNeuronCount = motorNeuronsData.size();
        
        for(int mnI=0; mnI<motorNeuronCount; ++mnI)
        {
            SerializeData motorNeuronData = motorNeuronsData[mnI].data("MotorNeuron");
            
            base::String name = motorNeuronData.data("Name");
            base::String neuronName = motorNeuronData.data("Neuron");
            base::String bodySegmentName = motorNeuronData.data("BodySegment");
            int springIndex = motorNeuronData.data("Spring");
            float minActivity = motorNeuronData.data("MinActivity");
            float maxActivity = motorNeuronData.data("MaxActivity");

            base::String type = motorNeuronData.data("Type");
            
            if( type == base::String("DirMotor") )
            {
                vis2::Array<float> minDir = motorNeuronData.data("MinDirection");
                vis2::Array<float> maxDir = motorNeuronData.data("MaxDirection");
                
                DirMotor* dirMotor = new DirMotor(name, neuronName, bodySegmentName, springIndex);
                dirMotor->setMinDirection( vis2::Vector3f( minDir[0], minDir[1], minDir[2] ) );
                dirMotor->setMaxDirection( vis2::Vector3f( maxDir[0], maxDir[1], maxDir[2] ) );
                dirMotor->setMinNeuralActivity(minActivity);
                dirMotor->setMaxNeuralActivity(maxActivity);
            }
            else if( type == base::String("LengthMotor") )
            {
                float minLength = motorNeuronData.data("MinLength");
                float maxLength = motorNeuronData.data("MaxLength");
                
                LengthMotor* lenghMotor = new LengthMotor(name, neuronName, bodySegmentName, springIndex);
                lenghMotor->setMinLength( minLength );
                lenghMotor->setMaxLength( maxLength );
                lenghMotor->setMinNeuralActivity(minActivity);
                lenghMotor->setMaxNeuralActivity(maxActivity);
            }
        }
        
        ////////////////////
        // sensor neurons //
        ////////////////////
        
        vis2::Array<SerializeData> sensorNeuronsData = pData.data("SensorNeurons");
        int sensorNeuronCount = sensorNeuronsData.size();
        
        for(int snI=0; snI<sensorNeuronCount; ++snI)
        {
            SerializeData sensorNeuronData = sensorNeuronsData[snI].data("SensorNeuron");
            
            base::String name = sensorNeuronData.data("Name");
            base::String neuronName = sensorNeuronData.data("Neuron");
            base::String bodySegmentName = sensorNeuronData.data("BodySegment");
            int springIndex = sensorNeuronData.data("Spring");
            
            if( bodySegmentName.isEmpty() ) continue;
            
            //std::cout << "deserialize sensor neuron " << name.toStdString() << " seg " << bodySegmentName.toStdString() << "\n";
            
            base::String type = sensorNeuronData.data("Type");
            
            if( type == base::String("DirSensor") )
            {
                vis2::Array<float> minDir = sensorNeuronData.data("MinDirection");
                vis2::Array<float> maxDir = sensorNeuronData.data("MaxDirection");
                
                DirSensor* dirSensor = new DirSensor(name, neuronName, bodySegmentName, springIndex);
                dirSensor->setMinDirection( vis2::Vector3f( minDir[0], minDir[1], minDir[2] ) );
                dirSensor->setMaxDirection( vis2::Vector3f( maxDir[0], maxDir[1], maxDir[2] ) );
            }
            else if( type == base::String("LengthSensor") )
            {
                float minLength = sensorNeuronData.data("MinLength");
                float maxLength = sensorNeuronData.data("MaxLength");
                
                LengthSensor* lenghSensor = new LengthSensor(name, neuronName, bodySegmentName, springIndex);
                lenghSensor->setMinLength( minLength );
                lenghSensor->setMaxLength( maxLength );
            }
        }
        
        //////////////////////////
        // Skeleton Attachments //
        //////////////////////////
        
        vis2::Array<SerializeData> skeletonAttachmentsData = pData.data("SkeletonAttachments");
        int skeletonAttachmentCount = skeletonAttachmentsData.size();
        
        for(int saI=0; saI<skeletonAttachmentCount; ++saI)
        {
            SerializeData skeletonAttachmentData = skeletonAttachmentsData[saI].data("SkeletonAttachment");
            
            base::String name = skeletonAttachmentData.data("Name");
            base::String segmentName = skeletonAttachmentData.data("Segment");
            int massPointIndex = skeletonAttachmentData.data("MassPoint");
            int springIndex = skeletonAttachmentData.data("Spring");
            int skeletonIndex = skeletonAttachmentData.data("Skeleton");
            base::String skeletonJoint1Name = skeletonAttachmentData.data("SkeletonJoint1");
            base::String skeletonJoint2Name = skeletonAttachmentData.data("SkeletonJoint2");
            float attachmentOffset = skeletonAttachmentData.data("AttachmentOffset");
            
            int mirrored = skeletonAttachmentData.data("Mirrored");

            if( massPointIndex >= 0 )
            {
                SkeletonAttachment* skelAttachment = new SkeletonAttachment(name, segmentName, massPointIndex, skeletonIndex, skeletonJoint1Name );
            }
            else if( springIndex >= 0 )
            {
                SkeletonAttachment* skelAttachment = new SkeletonAttachment(name, segmentName, springIndex, skeletonIndex, skeletonJoint1Name, skeletonJoint2Name, attachmentOffset, static_cast<bool>(mirrored) );
            }
        }
        
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

SerializeData
SerializeTools::serializeCreature( const base::String& pSegmentName )
{
    BodySimulation& bodySimulation = BodySimulation::get();
    
    CreatureData creature( pSegmentName );
    
    SerializeData creatureData;
    
    ////////////////////
    // Neural Network //
    ////////////////////
    
    SerializeData neuralNetworkData;
    creatureData.add("NeuralNetwork", neuralNetworkData );
    
    // neurons
    QVector< const Neuron* >& neurons = creature.mNeurons;
    int neuronCount = neurons.size();
    const Neuron* neuron;
    
    vis2::Array<SerializeData> neuronsData(neuronCount);
    neuralNetworkData.add("Neurons", neuronsData);
    
    for(int nI=0; nI<neuronCount; ++nI)
    {
        neuron = neurons[nI];
        
        SerializeData neuronData;
        neuronsData[nI].add( "Neuron", neuronData );
        
        neuronData.add("Name", neuron->name() );
        neuronData.add("Activity", neuron->activity() );
        neuronData.add("MinActivity", neuron->minActivity() );
        neuronData.add("MaxActivity", neuron->maxActivity() );
        neuronData.add("Gain", neuron->gain() );
        neuronData.add("Decay", neuron->decay() );
        neuronData.add("FireThreshold", neuron->fireThreshold() );
        neuronData.add("FireDecay", neuron->fireDecay() );
        neuronData.add("RefractoryPeriod", neuron->refractoryPeriod() );
    }
    
    // connections
    QVector< const NeuralConnection* >& neuralConnections = creature.mNeuralConnections;
    int connectionCount = neuralConnections.size();
    const NeuralConnection* connection;
    
    //std::cout << "save creature neuronCount " << neuronCount << " connectionCount " << connectionCount << "\n";
        
    vis2::Array<SerializeData> connectionsData(connectionCount);
    neuralNetworkData.add("Connections", connectionsData);
    
    for(int cI=0; cI<connectionCount; ++cI)
    {
        connection = neuralConnections[cI];
        
        SerializeData connectionData;
        connectionsData[cI].add( "Connection", connectionData );
            
        connectionData.add("Neuron1", connection->neuron1()->name() );
        connectionData.add("Neuron2", connection->neuron2()->name() );
        connectionData.add("Scale", connection->scale() );
        connectionData.add("Delay", connection->delay() );
    }

    /////////////
    // Springs //
    /////////////
    
    SerializeData springSystemData;
    creatureData.add("SpringSystem",springSystemData);
    
    // mass points
    QVector< const MassPoint3D* > massPoints = creature.mMassPoints;
    int massPointCount = massPoints.size();
    const MassPoint3D* massPoint;
    
    vis2::Array<SerializeData> massPointsData(massPointCount);
    springSystemData.add("MassPoints", massPointsData);
    
    for(int mpI=0; mpI<massPointCount; ++mpI)
    {
        massPoint = massPoints[mpI];
        
        SerializeData massPointData;
        massPointsData[mpI].add( "MassPoint", massPointData );
        
        massPointData.add("Index", mpI);
        massPointData.add("Mass", massPoint->mass());
        massPointData.add("Position", vis2::Array<float>( massPoint->position().x, massPoint->position().y, massPoint->position().z )  );
        massPointData.add("Velocity", vis2::Array<float>( massPoint->velocity().x, massPoint->velocity().y, massPoint->velocity().z )  );
    }
    
    // springs
    QVector< const DirSpring3D* > springs = creature.mSprings;
    int springCount = springs.size();
    const DirSpring3D* spring;
    
    vis2::Array<SerializeData> springsData(springCount);
    springSystemData.add("Springs", springsData);
    
    for(int sI=0; sI<springCount; ++sI)
    {
        spring = springs[sI];
        
        SerializeData springData;
        springsData[sI].add( "Spring", springData );
        
        springData.add("Index", sI);
        springData.add("MassPoint1", massPoints.indexOf(spring->massPoint1()));
        springData.add("MassPoint2", massPoints.indexOf(spring->massPoint2()));
        springData.add("RestLength", spring->restLength() );
        springData.add("RestDirection", vis2::Array<float>( spring->restDir().x, spring->restDir().y, spring->restDir().z ) );
        springData.add("Stiffness", spring->stiffness() );
        springData.add("DirStiffness", spring->dirStiffness() );
        springData.add("Damping", spring->damping() );
    }

    ///////////////////
    // motor neurons //
    ///////////////////
    
    QVector< const MotorNeuron* >& motorNeurons = creature.mMotorNeurons;
    int motorNeuronCount = motorNeurons.size();
    const MotorNeuron* motorNeuron;
    const DirMotor* dirMotor;
    const LengthMotor* lengthMotor;
    
    vis2::Array<SerializeData> motorNeuronsData(motorNeuronCount);
    creatureData.add("MotorNeurons", motorNeuronsData);
    
    for(int mnI=0; mnI<motorNeuronCount; ++mnI)
    {
        motorNeuron = motorNeurons[mnI];
        
        SerializeData motorNeuronData;
        motorNeuronsData[mnI].add("MotorNeuron", motorNeuronData);
        
        motorNeuronData.add("Name", motorNeuron->name());
        motorNeuronData.add("Neuron", motorNeuron->neuron()->name());
        motorNeuronData.add("BodySegment", motorNeuron->segment()->name());
        motorNeuronData.add("Spring", motorNeuron->segment()->springIndex( motorNeuron->spring() ) );
        motorNeuronData.add("MinActivity", motorNeuron->minActivity());
        motorNeuronData.add("MaxActivity", motorNeuron->maxActivity());
        motorNeuronData.add("EffectScale", motorNeuron->effectScale());
        
        dirMotor = dynamic_cast<const DirMotor*>(motorNeuron);
        if( dirMotor != NULL )
        {
            motorNeuronData.add("Type", base::String("DirMotor") );
            
            const vis2::Vector3f& minDir = dirMotor->minDirection();
            const vis2::Vector3f& maxDir = dirMotor->maxDirection();
            
            motorNeuronData.add("MinDirection", vis2::Array<float>( minDir.x, minDir.y, minDir.z ));
            motorNeuronData.add("MaxDirection", vis2::Array<float>( maxDir.x, maxDir.y, maxDir.z ));
            
            continue;
        }
        
        lengthMotor = dynamic_cast<const LengthMotor*>(motorNeuron);
        if( lengthMotor != NULL )
        {
            motorNeuronData.add("Type", base::String("LengthMotor") );
            
            float minLength = lengthMotor->minLength();
            float maxLength = lengthMotor->maxLength();
            
            motorNeuronData.add("MinLength", minLength);
            motorNeuronData.add("MaxLength", maxLength);
            
            continue;
        }
    }
    
    ////////////////////
    // sensor neurons //
    ////////////////////
    
    QVector< const SensorNeuron* >& sensorNeurons = creature.mSensorNeurons;
    int sensorNeuronCount = sensorNeurons.size();
    const SensorNeuron* sensorNeuron;
    const DirSensor* dirSensor;
    const LengthSensor* lengthSensor;
    
    vis2::Array<SerializeData> sensorNeuronsData(sensorNeuronCount);
    creatureData.add("SensorNeurons", sensorNeuronsData);
    
    for(int snI=0; snI<sensorNeuronCount; ++snI)
    {
        sensorNeuron = sensorNeurons[snI];
        
        SerializeData sensorNeuronData;
        sensorNeuronsData[snI].add("SensorNeuron", sensorNeuronData);
        
        sensorNeuronData.add("Name", sensorNeuron->name());
        sensorNeuronData.add("Neuron", sensorNeuron->neuron()->name());
        if( sensorNeuron->segment() != NULL)
        {
            sensorNeuronData.add("BodySegment", sensorNeuron->segment()->name());
            sensorNeuronData.add("Spring", sensorNeuron->segment()->springIndex( sensorNeuron->spring() ) );
        }
        else
        {
            sensorNeuronData.add("BodySegment", base::String(""));
            sensorNeuronData.add("Spring", springs.indexOf( const_cast<DirSpring3D*>(sensorNeuron->spring())) );
        }
        
        dirSensor = dynamic_cast<const DirSensor*>(sensorNeuron);
        if( dirSensor != NULL )
        {
            sensorNeuronData.add("Type", base::String("DirSensor") );
            
            const vis2::Vector3f& minDir = dirSensor->minDirection();
            const vis2::Vector3f& maxDir = dirSensor->maxDirection();
            
            sensorNeuronData.add("MinDirection", vis2::Array<float>( minDir.x, minDir.y, minDir.z ));
            sensorNeuronData.add("MaxDirection", vis2::Array<float>( maxDir.x, maxDir.y, maxDir.z ));
            
            continue;
        }
        
        lengthSensor = dynamic_cast<const LengthSensor*>(sensorNeuron);
        if( lengthSensor != NULL )
        {
            sensorNeuronData.add("Type", base::String("LengthSensor") );
            
            float minLength = lengthSensor->minLength();
            float maxLength = lengthSensor->maxLength();
            
            sensorNeuronData.add("MinLength", minLength);
            sensorNeuronData.add("MaxLength", maxLength);
            
            continue;
        }
    }

    ////////////////
    // Body Nodes //
    ////////////////
    
    QVector<const BodyNode*> bodyNodes = creature.mBodyNodes;
    int bodyNodeCount = bodyNodes.size();
    const BodyNode* bodyNode;
    
    vis2::Array<SerializeData> bodyNodesData(bodyNodeCount);
    creatureData.add("BodyNodes", bodyNodesData);
    
    for(int bnI=0; bnI<bodyNodeCount; ++bnI)
    {
        bodyNode = bodyNodes[bnI];
        
        SerializeData bodyNodeData;
        bodyNodesData[bnI].add( "BodyNode", bodyNodeData );
        
        bodyNodeData.add("Index", bnI );
        bodyNodeData.add("BodySegment", bodyNode->bodySegment()->name() );
        bodyNodeData.add("AttachmentIndex", bodyNode->attachmentIndex() );
        
        if( bodyNode->previousNode() != NULL ) bodyNodeData.add("PreviousNode", bodyNodes.indexOf( const_cast<BodyNode*>(bodyNode->previousNode())));
        else bodyNodeData.add("PreviousNode", -1);
        
        const QVector< BodyNode* >& nextNodes = bodyNode->nextNodes();
        int nextNodeCount = nextNodes.size();
        BodyNode* nextNode;
        
        vis2::Array< int > nextNodeIndices(nextNodeCount);
        for(int nnI=0; nnI<nextNodeCount; ++nnI)
        {
            nextNode = nextNodes[nnI];
            nextNodeIndices[nnI] = bodyNodes.indexOf(nextNode);
        }
        bodyNodeData.add("NextNodes", nextNodeIndices );
    }

    ///////////////////
    // Body Segments //
    ///////////////////
    
    QVector<const BodySegment*> bodySegments = creature.mBodySegments;
    int bodySegmentCount = bodySegments.size();
    const BodySegment* bodySegment;
    
    SerializeData bodySegmentSystemData;
    creatureData.add("BodySegmentSystem",bodySegmentSystemData);
    
    vis2::Array<SerializeData> bodySegmentsData(bodySegmentCount);
    bodySegmentSystemData.add("BodySegments", bodySegmentsData);
    
    //const QHash< BodySegment*, int >& collisionContourMap = BodySimulation::get().mSegmentCollisionContourMap;
    const QMultiHash< BodySegment*, Boundary* >& boundaryMap = bodySimulation.mSegmentBoundaryMap;
    
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        bodySegment = bodySegments[bsI];
        
        SerializeData bodySegmentData;
        bodySegmentsData[bsI].add( "BodySegment", bodySegmentData );
        
        bodySegmentData.add("Index", bsI);
        bodySegmentData.add("Id", bodySegment->mId);
        bodySegmentData.add("Name", bodySegment->mName);
        bodySegmentData.add("BodyNode", bodyNodes.indexOf(bodySegment->node()));
        bodySegmentData.add("SpringLength", bodySegment->mSpringLength);
        bodySegmentData.add("PointMass", bodySegment->mPointMass);
        bodySegmentData.add("SpringLengthStiffness", bodySegment->mSpringLengthStiffness);
        bodySegmentData.add("SpringDirStiffness", bodySegment->mSpringDirStiffness);
        bodySegmentData.add("SpringDamping", bodySegment->mSpringDamping);
        bodySegmentData.add("RootFixed", bodySegment->mRootFixed);
        bodySegmentData.add("TipFixed", bodySegment->mTipFixed);
        bodySegmentData.add("Width", bodySegment->mWidth);
        
        SerializeData rootPositionData;
        bodySegmentData.add("RootPosition", vis2::Array<float>( bodySegment->mRootPosition.x, bodySegment->mRootPosition.y, bodySegment->mRootPosition.z ) );
        
        SerializeData widthProfileData;
        int widthProfileSize = bodySegment->mWidthProfile.size();
        vis2::Array<float> widthprofile(widthProfileSize);
        for(int wpI=0; wpI<widthProfileSize; ++wpI) widthprofile[wpI] = bodySegment->mWidthProfile[wpI];
        bodySegmentData.add("WidthProfile", widthprofile );
        
        if( boundaryMap.contains( const_cast<BodySegment*>(bodySegment) ) )
        {
            QList< Boundary* > boundaries = boundaryMap.values( const_cast<BodySegment*>(bodySegment) );
            int boundaryCount = boundaries.size();
            
            vis2::Array<base::String> boundaryNames(boundaryCount);
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaryNames[bI] = boundaries[bI]->name();
            }
            
            bodySegmentData.add("Boundaries", boundaryNames);
        }
        
//        if( collisionContourMap.contains( const_cast<BodySegment*>(bodySegment) ) ) bodySegmentData.add("CollisionContour", collisionContourMap.value( const_cast<BodySegment*>(bodySegment) ));
//        else bodySegmentData.add("CollisionContour", -1);
        
        const QVector<DirSpring3D*>& bodySegmentSprings = bodySegment->springs();
        int bodySegmentSpringCount = bodySegmentSprings.size();
        
        vis2::Array<int> springsArray(bodySegmentSpringCount);
        for(int sI=0; sI<bodySegmentSpringCount; ++sI)
        {
            springsArray[sI] = springs.indexOf( bodySegmentSprings[sI] );
        }
        
        bodySegmentData.add("Springs", springsArray);
    }

    return creatureData;
}

void
SerializeTools::deserializeCreature( const base::String& pCreatureName, const vis2::Vector3f& pPosition, const vis2::Vector3f& pDirection, float pScale, const SerializeData& pData ) throw (serialize::SerializeException)
{
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();
    SpringSimulation3D& springSimulation = SpringSimulation3D::get();
    BodySimulation& bodySimulation = BodySimulation::get();
    
    try
    {
        
        ////////////////////
        // Neural Network //
        ////////////////////
        
        SerializeData neuralNetworkData = pData.data("NeuralNetwork");
        
        // neurons
        vis2::Array<SerializeData> neuronsData = neuralNetworkData.data("Neurons");
        int neuronCount = neuronsData.size();
        Neuron* neuron;
        
        for(int nI=0; nI<neuronCount; ++nI)
        {
            SerializeData neuronData = neuronsData[nI].data("Neuron");
            
            base::String name = neuronData.data("Name");
            
            if( name.startsWith("Skeleton") ) continue;
            if(pCreatureName.isEmpty() == false) name = base::String("%1_%2").arg(pCreatureName).arg(name);
            
            float activity = neuronData.data("Activity");
            float minActivity = neuronData.data("MinActivity");
            float maxActivity = neuronData.data("MaxActivity");
            float gain = neuronData.data("Gain");
            float decay = neuronData.data("Decay");
            float fireThreshold = neuronData.data("FireThreshold");
            float fireDecay = neuronData.data("FireDecay");
            int refractoryPeriod = neuronData.data("RefractoryPeriod");
            
            neuron = new Neuron( name, activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, refractoryPeriod );
        }
        
        // connections
        vis2::Array<SerializeData> connectionsData = neuralNetworkData.data("Connections");
        int connectionCount = connectionsData.size();
        
        for(int cI=0; cI<connectionCount; ++cI)
        {
            SerializeData connectionData = connectionsData[cI].data("Connection");
            
            base::String neuron1Name = connectionData.data("Neuron1");
            base::String neuron2Name = connectionData.data("Neuron2");
            float scale = connectionData.data("Scale");
            int delay = connectionData.data("Delay");
            
            if( neuron1Name.startsWith("Skeleton") == false )
            {
                if(pCreatureName.isEmpty() == false) neuron1Name = base::String("%1_%2").arg(pCreatureName).arg(neuron1Name);
            }
            if( neuron2Name.startsWith("Skeleton") == false )
            {
                if(pCreatureName.isEmpty() == false) neuron2Name = base::String("%1_%2").arg(pCreatureName).arg(neuron2Name);
            }
            
            Neuron* neuron1 = neuralSimulation.neuron( neuron1Name );
            Neuron* neuron2 = neuralSimulation.neuron( neuron2Name );
            
            if( neuron1 == NULL) throw(serialize::SerializeException( "ERR_Serialize", base::String("Failed to Create Neural Connection because Neuron %1 Was Not Found").arg( neuron1Name ), __FILE__, __FUNCTION__, __LINE__ ));
            if( neuron2 == NULL) throw(serialize::SerializeException( "ERR_Serialize", base::String("Failed to Create Neural Connection because Neuron %1 Was Not Found").arg( neuron2Name ), __FILE__, __FUNCTION__, __LINE__ ));
            
            neuron1->connect(neuron2, scale, delay);
        }
        
        ///////////////////
        // Spring System //
        ///////////////////

        SerializeData springSystemData = pData.data("SpringSystem");
        
        // mass points
        vis2::Array<SerializeData> massPointsData = springSystemData.data("MassPoints");
        int massPointCount = massPointsData.size();
        vis2::Array< MassPoint3D* > massPointsArray( massPointCount );
        
        vis2::Vector3f creatureCenterPos(0.0, 0.0, 0.0);
        
        for(int mpI=0; mpI<massPointCount; ++mpI)
        {
            SerializeData massPointData = massPointsData[mpI].data("MassPoint");
            int index = massPointData.data("Index");
            float mass = massPointData.data("Mass");
            vis2::Array<float> positionArray = massPointData.data("Position");
            vis2::Array<float> velocityArray = massPointData.data("Velocity");
            
            vis2::Vector3f position( positionArray[0], positionArray[1], positionArray[2] );
            vis2::Vector3f velocity( velocityArray[0], velocityArray[1], velocityArray[2] );
            
            massPointsArray[index] = new MassPoint3D( mass, vis2::Vector3f( position[0], position[1], position[2] ) );
            massPointsArray[index]->setVelocity( vis2::Vector3f( velocity[0], velocity[1], velocity[2] ) );
        }
        
        // springs
        vis2::Array<SerializeData> springsData = springSystemData.data("Springs");
        int springCount = springsData.size();
        vis2::Array< DirSpring3D* > springsArray( springCount );
        
        for(int spI=0; spI<springCount; ++spI)
        {
            SerializeData springData = springsData[spI].data("Spring");
            
            int index = springData.data("Index");
            int massPoint1Index = springData.data("MassPoint1");
            int massPoint2Index = springData.data("MassPoint2");
            float restLength = springData.data("RestLength");
            vis2::Array<float> restDir = springData.data("RestDirection");
            float stiffness = springData.data("Stiffness");
            float dirStiffness = springData.data("DirStiffness");
            float damping = springData.data("Damping");
            
            restLength *= pScale;
            
            springsArray[index] = new DirSpring3D( massPointsArray[massPoint1Index], massPointsArray[massPoint2Index], restLength, stiffness, vis2::Vector3f( restDir[0], restDir[1], restDir[2] ), dirStiffness, damping );
            
            springSimulation.addSpring( springsArray[index] );
        }
        
        // set position and direction and scale
        vis2::Vector3f avgDirection( 0.0, 0.0, 0.0 );
        vis2::Vector3f avgMassPos( 0.0, 0.0, 0.0 );
        
        // calculate average spring direction
        for(int sI=0; sI<springCount; ++sI) avgDirection += springsArray[sI]->direction();
        avgDirection.normalise();
        
        // calculate average masspoint position
        for(int mI=0; mI<massPointCount; ++mI) avgMassPos += massPointsArray[mI]->position();
        avgMassPos /= static_cast<float>(massPointCount);
        
        vis2::Matrix44f posOffsetMatrix;
        vis2::Matrix44f posOffsetMatrixInv;
        posOffsetMatrix.setTranslation(avgMassPos);
        posOffsetMatrixInv.setTranslation(avgMassPos * -1.0);
        vis2::Matrix44f translationMatrix;
        translationMatrix.setTranslation(pPosition);
        vis2::Quaternionf rotQuat( avgDirection, pDirection );
        vis2::Matrix44f rotMatrix = rotQuat.matrix();
        
        vis2::Matrix44f scaleMatrix;
        scaleMatrix.setScale( vis2::Vector3f(pScale, pScale, pScale ) );
        
        for(int mI=0; mI<massPointCount; ++mI)
        {
            massPointsArray[mI]->setPosition( translationMatrix * rotMatrix * scaleMatrix *  posOffsetMatrixInv * massPointsArray[mI]->position() );
            massPointsArray[mI]->setVelocity( rotMatrix * massPointsArray[mI]->velocity() );
        }
        
        //        // debug
        //        std::cout << "current avgPos " << avgMassPos << " target position " << pPosition;
        //
        //        avgMassPos = vis2::Vector3f( 0.0, 0.0, 0.0 );
        //        for(int mI=0; mI<massPointCount; ++mI) avgMassPos += massPointsArray[mI]->position();
        //        avgMassPos /= static_cast<float>(massPointCount);
        //
        //        std::cout << " new avgPos " << avgMassPos << "\n";
        //        // debug done
        
        ///////////////////
        // Body Segments //
        ///////////////////
        
        SerializeData bodySegmentSystemData = pData.data("BodySegmentSystem");
        
        vis2::Array<SerializeData> bodySegmentsData = bodySegmentSystemData.data("BodySegments");
        int bodySegmentCount = bodySegmentsData.size();
        BodySegment* bodySegment;
        
        for(int bsI=0; bsI<bodySegmentCount; ++bsI)
        {
            SerializeData bodySegmentData = bodySegmentsData[bsI].data("BodySegment");
            
            base::String name = bodySegmentData.data("Name");
            if(pCreatureName.isEmpty() == false) name = base::String("%1_%2").arg(pCreatureName).arg(name);
            
            int bodyNodeIndex = bodySegmentData.data("BodyNode");
            float springLength = bodySegmentData.data("SpringLength");
            float pointMass = bodySegmentData.data("PointMass");
            float springLengthStiffness = bodySegmentData.data("SpringLengthStiffness");
            float springDirStiffness = bodySegmentData.data("SpringDirStiffness");
            float springDamping = bodySegmentData.data("SpringDamping");
            bool rootFixed = bodySegmentData.data("RootFixed");
            bool tipFixed = bodySegmentData.data("TipFixed");
            float width = bodySegmentData.data("Width");
            vis2::Array<float> widthProfileArray = bodySegmentData.data("WidthProfile");
            int widthProfileCount = widthProfileArray.size();
            QVector<float> widthProfile(widthProfileCount);
            
            //std::cout << "restore name " << name.toStdString() << ": ";
            for(int wI=0; wI<widthProfileCount; ++wI)
            {
                widthProfile[wI] = widthProfileArray[wI];
                
                //std::cout << widthProfileArray[wI] << " ";
            }
            //std::cout << "\n";
            
            //int collisionContourIndex = bodySegmentData.data("CollisionContour");
            vis2::Array<int> springIndicesArray = bodySegmentData.data("Springs");
            int springCount = springIndicesArray.size();
            QVector<DirSpring3D*> bodySegmentSprings( springCount );
            for(int sI=0; sI<springCount; ++sI) bodySegmentSprings[sI] = springsArray[ springIndicesArray[sI] ];
            
            bodySegment = new BodySegment(name, bodySegmentSprings, widthProfile);
            bodySegment->setSpringLength(springLength);
            bodySegment->setPointMass(pointMass);
            bodySegment->setSpringLengthStiffness(springLengthStiffness);
            bodySegment->setSpringDirStiffness(springDirStiffness);
            bodySegment->setSpringDamping(springDamping);
            bodySegment->fixRoot(rootFixed);
            bodySegment->fixTip(tipFixed);
            bodySegment->setWidth(width);
            
            try
            {
                vis2::Array<base::String> boundaryNames = bodySegmentData.data("Boundaries");
                int boundaryCount = boundaryNames.size();
                
                for(int bI=0; bI<boundaryCount; ++bI)
                {
                    bodySimulation.addBoundaryAssignment(name, boundaryNames[bI]);
                }
            }
            catch(serialize::SerializeException& e)
            {}
            
            //if( collisionContourIndex > -1 ) bodySimulation.assignCollisionContour(name, collisionContourIndex);
        }
        
        ////////////////
        // Body Nodes //
        ////////////////

        vis2::Array<SerializeData> bodyNodesData = pData.data("BodyNodes");
        int bodyNodeCount = bodyNodesData.size();
        vis2::Array<BodyNode*> bodyNodesArray(bodyNodeCount);
        BodyNode* bodyNode;
        
        for(int bnI=0; bnI<bodyNodeCount; ++bnI)
        {
            SerializeData bodyNodeData = bodyNodesData[bnI].data("BodyNode");
            
            int index = bodyNodeData.data("Index");
            base::String bodySegmentName = bodyNodeData.data("BodySegment");
            if(pCreatureName.isEmpty() == false) bodySegmentName = base::String("%1_%2").arg(pCreatureName).arg(bodySegmentName);
            
            BodySegment* bodySegment = bodySimulation.bodySegment(bodySegmentName);
            
            if( bodySegment == NULL ) throw(serialize::SerializeException( "ERR_Serialize", base::String("Failed to Create Body Node because Body Segment %1 Was Not Found").arg(bodySegmentName), __FILE__, __FUNCTION__, __LINE__ ));
            
            bodyNodesArray[index] = bodySegment->node();
        }
        
        for(int bnI=0; bnI<bodyNodeCount; ++bnI)
        {
            SerializeData bodyNodeData = bodyNodesData[bnI].data("BodyNode");
            
            int index = bodyNodeData.data("Index");
            int attachmentIndex = bodyNodeData.data("AttachmentIndex");
            int previousNodeIndex = bodyNodeData.data("PreviousNode");
            //vis2::Array<int> nextNodesIndices = bodyNodeData.data("NextNodes");
            
            if(previousNodeIndex >= 0) bodyNodesArray[previousNodeIndex]->directAttach( bodyNodesArray[index], attachmentIndex );
        }
        
        ///////////////////
        // motor neurons //
        ///////////////////
        
        vis2::Array<SerializeData> motorNeuronsData = pData.data("MotorNeurons");
        int motorNeuronCount = motorNeuronsData.size();
        
        for(int mnI=0; mnI<motorNeuronCount; ++mnI)
        {
            SerializeData motorNeuronData = motorNeuronsData[mnI].data("MotorNeuron");
            
            base::String name = motorNeuronData.data("Name");
            if( name.startsWith("Skeleton") == false )
            {
                if(pCreatureName.isEmpty() == false) name = base::String("%1_%2").arg(pCreatureName).arg(name);
            }
            
            base::String neuronName = motorNeuronData.data("Neuron");
            if( neuronName.startsWith("Skeleton") == false )
            {
                if(pCreatureName.isEmpty() == false) neuronName = base::String("%1_%2").arg(pCreatureName).arg(neuronName);
            }
            
            base::String bodySegmentName = motorNeuronData.data("BodySegment");
            if(pCreatureName.isEmpty() == false) bodySegmentName = base::String("%1_%2").arg(pCreatureName).arg(bodySegmentName);
            
            int springIndex = motorNeuronData.data("Spring");
            float minActivity = motorNeuronData.data("MinActivity");
            float maxActivity = motorNeuronData.data("MaxActivity");
            
            float effectScale = 1.0;
            if( motorNeuronData.hasData("EffectScale") ) effectScale = motorNeuronData.data("EffectScale");
            
            base::String type = motorNeuronData.data("Type");
            
            if( type == base::String("DirMotor") )
            {
                vis2::Array<float> minDir = motorNeuronData.data("MinDirection");
                vis2::Array<float> maxDir = motorNeuronData.data("MaxDirection");
                
                DirMotor* dirMotor = new DirMotor(name, neuronName, bodySegmentName, springIndex);
                dirMotor->setMinDirection( vis2::Vector3f( minDir[0], minDir[1], minDir[2] ) );
                dirMotor->setMaxDirection( vis2::Vector3f( maxDir[0], maxDir[1], maxDir[2] ) );
                dirMotor->setMinNeuralActivity(minActivity);
                dirMotor->setMaxNeuralActivity(maxActivity);
                dirMotor->setEffectScale(effectScale);
            }
            else if( type == base::String("LengthMotor") )
            {
                float minLength = motorNeuronData.data("MinLength");
                float maxLength = motorNeuronData.data("MaxLength");
                
                LengthMotor* lenghMotor = new LengthMotor(name, neuronName, bodySegmentName, springIndex);
                lenghMotor->setMinLength( minLength );
                lenghMotor->setMaxLength( maxLength );
                lenghMotor->setMinNeuralActivity(minActivity);
                lenghMotor->setMaxNeuralActivity(maxActivity);
                lenghMotor->setEffectScale(effectScale);
            }
        }
        
        ////////////////////
        // sensor neurons //
        ////////////////////
        
        vis2::Array<SerializeData> sensorNeuronsData = pData.data("SensorNeurons");
        int sensorNeuronCount = sensorNeuronsData.size();
        
        for(int snI=0; snI<sensorNeuronCount; ++snI)
        {
            SerializeData sensorNeuronData = sensorNeuronsData[snI].data("SensorNeuron");
            
            base::String name = sensorNeuronData.data("Name");
            if( name.startsWith("Skeleton") == false )
            {
                if(pCreatureName.isEmpty() == false) name = base::String("%1_%2").arg(pCreatureName).arg(name);
            }
            
            base::String neuronName = sensorNeuronData.data("Neuron");
            if( neuronName.startsWith("Skeleton") == false )
            {
                if(pCreatureName.isEmpty() == false) neuronName = base::String("%1_%2").arg(pCreatureName).arg(neuronName);
            }
            
            base::String bodySegmentName = sensorNeuronData.data("BodySegment");
            if(pCreatureName.isEmpty() == false) bodySegmentName = base::String("%1_%2").arg(pCreatureName).arg(bodySegmentName);
            
            int springIndex = sensorNeuronData.data("Spring");
            
            if( bodySegmentName.isEmpty() ) continue;
            
            //std::cout << "deserialize sensor neuron " << name.toStdString() << " seg " << bodySegmentName.toStdString() << "\n";
            
            base::String type = sensorNeuronData.data("Type");
            
            if( type == base::String("DirSensor") )
            {
                vis2::Array<float> minDir = sensorNeuronData.data("MinDirection");
                vis2::Array<float> maxDir = sensorNeuronData.data("MaxDirection");
                
                DirSensor* dirSensor = new DirSensor(name, neuronName, bodySegmentName, springIndex);
                dirSensor->setMinDirection( vis2::Vector3f( minDir[0], minDir[1], minDir[2] ) );
                dirSensor->setMaxDirection( vis2::Vector3f( maxDir[0], maxDir[1], maxDir[2] ) );
            }
            else if( type == base::String("LengthSensor") )
            {
                float minLength = sensorNeuronData.data("MinLength");
                float maxLength = sensorNeuronData.data("MaxLength");
                
                LengthSensor* lenghSensor = new LengthSensor(name, neuronName, bodySegmentName, springIndex);
                lenghSensor->setMinLength( minLength );
                lenghSensor->setMaxLength( maxLength );
            }
        }
        
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}






SerializeData
SerializeTools::serializeVisualization()
{
    SerializeData visualizationData;
    
    //////////////////////
    // GLPanel Settings //
    //////////////////////
    
    SerializeData glPanelSettings;
    visualizationData.add("GLPanelSettings", glPanelSettings);
    
    GLPanel* glPanel = GLWindow::get().panel();

    const vis2::Vector3f& viewScale = glPanel->mViewScale;
    const vis2::Vector3f& viewTranslation = glPanel->mViewTranslation;
    const vis2::Vector4f& backgroundColor = glPanel->mBackgroundColor;
    const vis2::Vector1f& hrSurfaceScale = *(glPanel->mHrSurfaceScale);
    const vis2::Vector1f& lrSurfaceScale = *(glPanel->mLrSurfaceScale);
    const vis2::Vector1f& hrTransWireScale = *(glPanel->mHrTransWireScale);
    const vis2::Vector1f& lrTransWireScale = *(glPanel->mLrTransWireScale);
    const vis2::Vector1f& hrLongWireScale = *(glPanel->mHrLongWireScale);
    const vis2::Vector1f& lrLongWireScale = *(glPanel->mLrLongWireScale);
    const vis2::Vector1f& blurHrSurfaceScale = *(glPanel->mBlurHrSurfaceScale);
    const vis2::Vector1f& blurLrSurfaceScale = *(glPanel->mBlurLrSurfaceScale);
    const vis2::Vector1f& blurHrTransWireScale = *(glPanel->mBlurHrTransWireScale);
    const vis2::Vector1f& blurLrTransWireScale = *(glPanel->mBlurLrTransWireScale);
    const vis2::Vector1f& blurHrLongWireScale = *(glPanel->mBlurHrLongWireScale);
    const vis2::Vector1f& blurLrLongWireScale = *(glPanel->mBlurLrLongWireScale);
    const vis2::Vector1f& finalScale = *(glPanel->mFinalScale);
    const vis2::Vector4f& bgColor = *(glPanel->mBGColor);
    float hrLineWidthScale = glPanel->mHRLineWidthScale;
    float lrLineWidthScale = glPanel->mLRLineWidthScale;
    bool renderSkeletons = glPanel->mRenderSkeletons;
    bool renderCollisionContours = glPanel->mRenderCollisionContours;

    glPanelSettings.add( "ViewScale", vis2::Arrayf( viewScale[0], viewScale[1], viewScale[2] ) );
    glPanelSettings.add( "ViewTranslation", vis2::Arrayf( viewTranslation[0], viewTranslation[1], viewTranslation[2] ) );
    glPanelSettings.add( "BackgroundColor", vis2::Arrayf( backgroundColor[0], backgroundColor[1], backgroundColor[2], backgroundColor[3] ) );
    glPanelSettings.add( "HRSurfaceScale", hrSurfaceScale[0] );
    glPanelSettings.add( "LRSurfaceScale", lrSurfaceScale[0] );
    glPanelSettings.add( "HRTransWireScale", hrTransWireScale[0] ); 
    glPanelSettings.add( "LRTransWireScale", lrTransWireScale[0] ); 
    glPanelSettings.add( "HRLongWireScale", hrLongWireScale[0] );
    glPanelSettings.add( "LRLongWireScale", lrLongWireScale[0] ); 
    glPanelSettings.add( "BlurHrSurfaceScale", blurHrSurfaceScale[0] ); 
    glPanelSettings.add( "BlurLrSurfaceScale", blurLrSurfaceScale[0] ); 
    glPanelSettings.add( "BlurHrTransWireScale", blurHrTransWireScale[0] );
    glPanelSettings.add( "BlurLrTransWireScale", blurLrTransWireScale[0] ); 
    glPanelSettings.add( "BlurHrLongWireScale", blurHrLongWireScale[0] ); 
    glPanelSettings.add( "BlurLrLongWireScale", blurLrLongWireScale[0] );
    glPanelSettings.add( "FinalScale", finalScale[0] );
    glPanelSettings.add( "BGColor", vis2::Arrayf( bgColor[0], bgColor[1], bgColor[2], bgColor[3] ) );
    glPanelSettings.add( "HRLineWidthScale", hrLineWidthScale );
    glPanelSettings.add( "LRLineWidthScale", lrLineWidthScale );
    glPanelSettings.add( "RenderSkeletons", renderSkeletons );
    glPanelSettings.add( "RenderCollisionContours", renderCollisionContours );
    
    /////////////////////////////////
    // Body Visualization Settings //
    /////////////////////////////////
    
    BodyVisualization& bodyVisualization = BodyVisualization::get();
    
    SerializeData bodyVisSettings;
    visualizationData.add("BodyVisualizationSettings", bodyVisSettings);
    
    // segment images
    SerializeData segmentImagesData;
    bodyVisSettings.add("SegmentImages", segmentImagesData);
    
    const QVector< base::String >& segmentImageFileNames = bodyVisualization.mSegmentImages.imageFileNames();
    int segmentImageCount = segmentImageFileNames.size();
    
    vis2::Array< base::String > segmentImageFileNamesArray( segmentImageCount );
    for(int iI=0; iI<segmentImageCount; ++iI) segmentImageFileNamesArray[iI] = segmentImageFileNames[iI];
    int segmentImageIndex = bodyVisualization.mSegmentImageIndex;
    
    segmentImagesData.add("ImageFileNames", segmentImageFileNamesArray );
    segmentImagesData.add("ImageIndex", segmentImageIndex );
    
    // wing images
    SerializeData wingImagesData;
    bodyVisSettings.add("WingImages", wingImagesData);
    
    const QVector< base::String >& wingImageFileNames = bodyVisualization.mWingImages.imageFileNames();
    int wingImageCount = wingImageFileNames.size();
    
    vis2::Array< base::String > wingImageFileNamesArray( wingImageCount );
    for(int iI=0; iI<wingImageCount; ++iI) wingImageFileNamesArray[iI] = wingImageFileNames[iI];
    int wingImageIndex = bodyVisualization.mWingImageIndex;
    
    wingImagesData.add("ImageFileNames", wingImageFileNamesArray );
    wingImagesData.add("ImageIndex", wingImageIndex );
    
    //////////////////////////
    // visual body segments //
    //////////////////////////
    
    // visual body segment cross section
    int bodySegmentCrossSectionSize = bodyVisualization.mBodySegmentCrossSection.size();
    vis2::Arrayf segmentCrossSection( bodySegmentCrossSectionSize * 3 );
    for(int csI=0, i=0; csI<bodySegmentCrossSectionSize; ++csI)
    {
        for(int d=0; d<3; ++d, ++i)
        {
            segmentCrossSection[i] = bodyVisualization.mBodySegmentCrossSection[csI][d];
        }
    }
    bodyVisSettings.add( "BodySegmentCrossSection", segmentCrossSection);
    
    // reference visual body segment
    SerializeData refBodySegmentData;
    bodyVisSettings.add("RefBodySegment", refBodySegmentData);
    
    VisualBodySegment& refBodySegment = bodyVisualization.mRefVisualBodySegment;
    float segmentRefLineWidth = refBodySegment.sLineWidth;
    float segmentRefWidthScale = refBodySegment.mWidthScale;
    const vis2::Vector4f& segmentRefColor = refBodySegment.mColor;
    const vis2::Vector2f& segmentRefTextureOffset = refBodySegment.mTextureOffset;
    const vis2::Vector2f& segmentRefTextureScale = refBodySegment.mTextureScale;
    const vis2::Vector1f& segmentRefTextureColorScale = refBodySegment.mTextureColorScale;
    const vis2::Vector1f& segmentRefTextureAlphaScale = refBodySegment.mTextureAlphaScale;

    refBodySegmentData.add( "LineWidth", segmentRefLineWidth );
    refBodySegmentData.add( "WidthScale", segmentRefWidthScale );
    refBodySegmentData.add( "Color", vis2::Arrayf( segmentRefColor[0], segmentRefColor[1], segmentRefColor[2], segmentRefColor[3] ) );
    refBodySegmentData.add( "TextureOffset", vis2::Arrayf( segmentRefTextureOffset[0], segmentRefTextureOffset[1] ) );
    refBodySegmentData.add( "TextureScale", vis2::Arrayf( segmentRefTextureScale[0], segmentRefTextureScale[1] ) );
    refBodySegmentData.add( "TextureColorScale", segmentRefTextureColorScale[0] );
    refBodySegmentData.add( "TextureAlphaScale", segmentRefTextureAlphaScale[0] );
    
    // visual body segments
    int bodySegmentsCount = bodyVisualization.mVisualBodySegments.size();
    vis2::Array< SerializeData > bodySegmentsData( bodySegmentsCount );
    bodyVisSettings.add("BodySegments", bodySegmentsData);
    VisualBodySegment* visBodySegment;
    
    for(int sI=0; sI<bodySegmentsCount; ++sI)
    {
        SerializeData bodySegmentData;
        
        bodySegmentsData[sI].add("BodySegment", bodySegmentData);
        
        visBodySegment = bodyVisualization.mVisualBodySegments[sI];
        
        const base::String& segmentName = visBodySegment->mBodyNode->bodySegment()->name();
        float segmentWidthScale = visBodySegment->mWidthScale;
        const vis2::Vector4f& segmentColor = visBodySegment->mColor;
        const vis2::Vector2f& segmentTextureOffset = visBodySegment->mTextureOffset;
        const vis2::Vector2f& segmentTextureScale = visBodySegment->mTextureScale;
        const vis2::Vector1f& segmentTextureColorScale = visBodySegment->mTextureColorScale;
        const vis2::Vector1f& segmentTextureAlphaScale = visBodySegment->mTextureAlphaScale;
        
        bodySegmentData.add( "BodySegment", segmentName );
        bodySegmentData.add( "WidthScale", segmentWidthScale );
        bodySegmentData.add( "Color", vis2::Arrayf( segmentColor[0], segmentColor[1], segmentColor[2], segmentColor[3] ) );
        bodySegmentData.add( "TextureOffset", vis2::Arrayf( segmentTextureOffset[0], segmentTextureOffset[1] ) );
        bodySegmentData.add( "TextureScale", vis2::Arrayf( segmentTextureScale[0], segmentTextureScale[1] ) );
        bodySegmentData.add( "TextureColorScale", segmentTextureColorScale[0] );
        bodySegmentData.add( "TextureAlphaScale", segmentTextureAlphaScale[0] );
    }
    
    ///////////////////////
    // visual body wings //
    ///////////////////////
        
    // reference visual body wing
    SerializeData refBodyWingData;
    bodyVisSettings.add("RefBodyWing", refBodyWingData);
    
    VisualBodyWing& refBodyWing = bodyVisualization.mRefVisualBodyWing;
    float wingRefLineWidth = refBodyWing.sLineWidth;
    const vis2::Vector4f& wingRefColor = refBodyWing.mColor;
    const vis2::Vector2f& wingRefTextureOffset = refBodyWing.mTextureOffset;
    const vis2::Vector2f& wingRefTextureScale = refBodyWing.mTextureScale;
    const vis2::Vector1f& wingRefTextureColorScale = refBodyWing.mTextureColorScale;
    const vis2::Vector1f& wingRefTextureAlphaScale = refBodyWing.mTextureAlphaScale;
    
    refBodyWingData.add( "LineWidth", wingRefLineWidth );
    refBodyWingData.add( "Color", vis2::Arrayf( wingRefColor[0], wingRefColor[1], wingRefColor[2], wingRefColor[3] ) );
    refBodyWingData.add( "TextureOffset", vis2::Arrayf( wingRefTextureOffset[0], wingRefTextureOffset[1] ) );
    refBodyWingData.add( "TextureScale", vis2::Arrayf( wingRefTextureScale[0], wingRefTextureScale[1] ) );
    refBodyWingData.add( "TextureColorScale", wingRefTextureColorScale[0] );
    refBodyWingData.add( "TextureAlphaScale", wingRefTextureAlphaScale[0] );
    
    // visual body wings
    int bodyWingCount = bodyVisualization.mVisualBodyWings.size();
    vis2::Array< SerializeData > bodyWingsData( bodyWingCount );
    bodyVisSettings.add("BodyWings", bodyWingsData);
    VisualBodyWing* visBodyWing;
    
    for(int wI=0; wI<bodyWingCount; ++wI)
    {
        SerializeData bodyWingData;
        
        bodyWingsData[wI].add("BodyWing", bodyWingData);
        
        visBodyWing = bodyVisualization.mVisualBodyWings[wI];
        
        vis2::Array< BodySegment* > wingSegments = visBodyWing->mSegments;
        int wingSegmentCount = wingSegments.size();
        vis2::Array< base::String > wingSegmentNames(wingSegmentCount);
        for(int wsI=0; wsI<wingSegmentCount; ++wsI) wingSegmentNames[wsI] = wingSegments[wsI]->name();
        const vis2::Vector4f& wingColor = visBodyWing->mColor;
        const vis2::Vector2f& wingTextureOffset = visBodyWing->mTextureOffset;
        const vis2::Vector2f& wingTextureScale = visBodyWing->mTextureScale;
        const vis2::Vector1f& wingTextureColorScale = visBodyWing->mTextureColorScale;
        const vis2::Vector1f& wingTextureAlphaScale = visBodyWing->mTextureAlphaScale;
        
        bodyWingData.add( "BodySegments", wingSegmentNames );
        bodyWingData.add( "Color", vis2::Arrayf( wingColor[0], wingColor[1], wingColor[2], wingColor[3] ) );
        bodyWingData.add( "TextureOffset", vis2::Arrayf( wingTextureOffset[0], wingTextureOffset[1] ) );
        bodyWingData.add( "TextureScale", vis2::Arrayf( wingTextureScale[0], wingTextureScale[1] ) );
        bodyWingData.add( "TextureColorScale", wingTextureColorScale[0] );
        bodyWingData.add( "TextureAlphaScale", wingTextureAlphaScale[0] );
    }
    
    return visualizationData;
}

void
SerializeTools::deserializeVisualization( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        //////////////////////
        // GLPanel Settings //
        //////////////////////
        
        SerializeData glPanelSettings = pData.data("GLPanelSettings");
        
        GLPanel* glPanel = GLWindow::get().panel();
        
        vis2::Arrayf viewScale = glPanelSettings.data("ViewScale");
        vis2::Arrayf viewTranslation = glPanelSettings.data("ViewTranslation");
        vis2::Arrayf backgroundColor = glPanelSettings.data("BackgroundColor");
        float hrSurfaceScale = glPanelSettings.data("HRSurfaceScale");
        float lrSurfaceScale = glPanelSettings.data("LRSurfaceScale");
        float hrTransWireScale = glPanelSettings.data("HRTransWireScale");
        float lrTransWireScale = glPanelSettings.data("LRTransWireScale");
        float hrLongWireScale = glPanelSettings.data("HRLongWireScale");
        float lrLongWireScale = glPanelSettings.data("LRLongWireScale");
        float blurHrSurfaceScale = glPanelSettings.data("BlurHrSurfaceScale");
        float blurLrSurfaceScale = glPanelSettings.data("BlurLrSurfaceScale");
        float blurHrTransWireScale = glPanelSettings.data("BlurHrTransWireScale");
        float blurLrTransWireScale = glPanelSettings.data("BlurLrTransWireScale");
        float blurHrLongWireScale = glPanelSettings.data("BlurHrLongWireScale");
        float blurLrLongWireScale = glPanelSettings.data("BlurLrLongWireScale");
        float finalScale = glPanelSettings.data("FinalScale");
        vis2::Arrayf bgColor = glPanelSettings.data("BGColor");
        float hrLineWidthScale = glPanelSettings.data("HRLineWidthScale");
        float lrLineWidthScale = glPanelSettings.data("LRLineWidthScale");
        bool renderSkeletons = glPanelSettings.data("RenderSkeletons");
        bool renderCollisionContours = glPanelSettings.data("RenderCollisionContours");
        
        glPanel->mViewScale = vis2::Vector3f( viewScale[0], viewScale[1], viewScale[2] );
        glPanel->mViewTranslation = vis2::Vector3f( viewTranslation[0], viewTranslation[1], viewTranslation[2] );
        glPanel->mBackgroundColor = vis2::Vector3f( backgroundColor[0], backgroundColor[1], backgroundColor[2], backgroundColor[3] );
        *(glPanel->mHrSurfaceScale) = vis2::Vector1f( hrSurfaceScale );
        *(glPanel->mLrSurfaceScale) = vis2::Vector1f( lrSurfaceScale );
        *(glPanel->mHrTransWireScale) = vis2::Vector1f( hrTransWireScale );
        *(glPanel->mLrTransWireScale) = vis2::Vector1f( lrTransWireScale );
        *(glPanel->mHrLongWireScale) = vis2::Vector1f( hrLongWireScale );
        *(glPanel->mLrLongWireScale) = vis2::Vector1f( lrLongWireScale );
        *(glPanel->mBlurHrSurfaceScale) = vis2::Vector1f( blurHrSurfaceScale );
        *(glPanel->mBlurLrSurfaceScale) = vis2::Vector1f( blurLrSurfaceScale );
        *(glPanel->mBlurHrTransWireScale) = vis2::Vector1f( blurHrTransWireScale );
        *(glPanel->mBlurLrTransWireScale) = vis2::Vector1f( blurLrTransWireScale );
        *(glPanel->mBlurHrLongWireScale) = vis2::Vector1f( blurHrLongWireScale );
        *(glPanel->mBlurLrLongWireScale) = vis2::Vector1f( blurLrLongWireScale );
        *(glPanel->mFinalScale) = vis2::Vector1f( finalScale );
        *(glPanel->mBGColor) = vis2::Vector4f( bgColor[0], bgColor[1], bgColor[2], bgColor[3] );
        glPanel->mHRLineWidthScale = hrLineWidthScale;
        glPanel->mLRLineWidthScale = lrLineWidthScale;
        glPanel->mRenderSkeletons = renderSkeletons;
        glPanel->mRenderCollisionContours = renderCollisionContours;
        
        /////////////////////////////////
        // Body Visualization Settings //
        /////////////////////////////////
        
        BodyVisualization& bodyVisualization = BodyVisualization::get();
        BodySimulation& bodySimulation = BodySimulation::get();
        
        SerializeData bodyVisSettings = pData.data("BodyVisualizationSettings");
        
        // segment images
        SerializeData segmentImagesData = bodyVisSettings.data("SegmentImages");
        vis2::Array< base::String > segmentImageFileNamesArray = segmentImagesData.data( "ImageFileNames" );
        int segmentImageCount = segmentImageFileNamesArray.size();
        int segmentImageIndex = segmentImagesData.data( "ImageIndex" );

        bodyVisualization.mSegmentImages.reset();
        for(int iI=0; iI<segmentImageCount; ++iI) bodyVisualization.addSegmentImage( segmentImageFileNamesArray[iI] );
        bodyVisualization.selectSegmentImage(segmentImageIndex);
        
        // wing images
        SerializeData wingImagesData = bodyVisSettings.data("WingImages");
        vis2::Array< base::String > wingImageFileNamesArray = wingImagesData.data( "ImageFileNames" );
        int wingImageCount = wingImageFileNamesArray.size();
        int wingImageIndex = wingImagesData.data( "ImageIndex" );
        
        bodyVisualization.mWingImages.reset();
        for(int iI=0; iI<wingImageCount; ++iI) bodyVisualization.addWingImage( wingImageFileNamesArray[iI] );
        bodyVisualization.selectWingImage(wingImageIndex);
        
        //////////////////////////
        // visual body segments //
        //////////////////////////
        
        // visual body segment cross section
        vis2::Arrayf segmentCrossSection = bodyVisSettings.data("BodySegmentCrossSection");
        int segmentCrossSectionSize = segmentCrossSection.size() / 3;
        
        if( segmentCrossSectionSize != bodyVisualization.mBodySegmentCrossSection.size() )
        {
            VisualBodySegment* visBodySegment;
            
            BodyNode* bodyNode;
            float segmentWidthScale;
            vis2::Vector4f segmentColor;
            vis2::Vector2f segmentTextureOffset;
            vis2::Vector2f segmentTextureScale;
            float segmentTextureColorScale;
            float segmentTextureAlphaScale;
            
            int existingVisSegmentCount = bodyVisualization.mVisualBodySegments.size();
            for(int vsI=0; vsI<existingVisSegmentCount; ++vsI)
            {
                visBodySegment = bodyVisualization.mVisualBodySegments[vsI];
                
                bodyNode = visBodySegment->mBodyNode;
                segmentWidthScale = visBodySegment->mWidthScale;
                segmentColor = visBodySegment->mColor;
                segmentTextureOffset = visBodySegment->mTextureOffset;
                segmentTextureScale = visBodySegment->mTextureScale;
                segmentTextureColorScale = visBodySegment->mTextureColorScale[0];
                segmentTextureAlphaScale = visBodySegment->mTextureAlphaScale[0];

                delete visBodySegment;
                
                visBodySegment = new VisualBodySegment( bodyNode );
                visBodySegment->mWidthScale = segmentWidthScale;
                visBodySegment->mColor = segmentColor;
                visBodySegment->mTextureOffset = segmentTextureOffset;
                visBodySegment->mTextureScale = segmentTextureScale;
                visBodySegment->mTextureColorScale[0] = segmentTextureColorScale;
                visBodySegment->mTextureAlphaScale[0] = segmentTextureAlphaScale;
                visBodySegment->mTextureCoordChange = true;
                
                bodyVisualization.mVisualBodySegments[vsI] = visBodySegment;
            }
            
            //bodyVisualization.mBodySegmentCrossSection.setSize( segmentCrossSectionSize );
        }
        
        vis2::Array< vis2::Vector3f > bodySegmentCrossSection( segmentCrossSectionSize );
        
        for(int csI=0, i=0; csI<segmentCrossSectionSize; ++csI)
        {
            for(int d=0; d<3; ++d, ++i)
            {
                bodySegmentCrossSection[csI][d] = segmentCrossSection[i];
            }
        }
        
        bodyVisualization.setCrossSection(bodySegmentCrossSection);

        // reference visual body segment
        SerializeData refBodySegmentData = bodyVisSettings.data("RefBodySegment");
        
        float segmentRefLineWidth = refBodySegmentData.data("LineWidth");
        float segmentRefWidthScale = refBodySegmentData.data("WidthScale");
        vis2::Arrayf segmentRefColor = refBodySegmentData.data("Color");
        vis2::Arrayf segmentRefTextureOffset = refBodySegmentData.data("TextureOffset");
        vis2::Arrayf segmentRefTextureScale = refBodySegmentData.data("TextureScale");
        float segmentRefTextureColorScale = refBodySegmentData.data("TextureColorScale");
        float segmentRefTextureAlphaScale = refBodySegmentData.data("TextureAlphaScale");
        
        VisualBodySegment& refBodySegment = bodyVisualization.mRefVisualBodySegment;
        refBodySegment.sLineWidth = segmentRefLineWidth;
        refBodySegment.mWidthScale = segmentRefWidthScale;
        refBodySegment.mColor = vis2::Vector4f( segmentRefColor[0], segmentRefColor[1], segmentRefColor[2], segmentRefColor[3] );
        refBodySegment.mTextureOffset = vis2::Vector2f( segmentRefTextureOffset[0], segmentRefTextureOffset[1] );
        refBodySegment.mTextureScale = vis2::Vector2f( segmentRefTextureScale[0], segmentRefTextureScale[1] );
        refBodySegment.mTextureColorScale[0] = segmentRefTextureColorScale;
        refBodySegment.mTextureAlphaScale[0] = segmentRefTextureAlphaScale;
        
        // visual body segment
        vis2::Array< SerializeData > bodySegmentsData = bodyVisSettings.data("BodySegments");
        int bodySegmentsCount = bodySegmentsData.size();
        BodySegment* bodySegment;
        BodyNode* bodyNode;
        VisualBodySegment* visBodySegment;
        bool visBodySegmentExists;
        
        for(int sI=0; sI<bodySegmentsCount; ++sI)
        {
            SerializeData bodySegmentData = bodySegmentsData[sI].data("BodySegment");
            
            base::String segmentName = bodySegmentData.data("BodySegment");
            float segmentWidthScale = bodySegmentData.data("WidthScale");
            vis2::Arrayf segmentColor = bodySegmentData.data("Color");
            vis2::Arrayf segmentTextureOffset = bodySegmentData.data("TextureOffset");
            vis2::Arrayf segmentTextureScale = bodySegmentData.data("TextureScale");
            float segmentTextureColorScale = bodySegmentData.data("TextureColorScale");
            float segmentTextureAlphaScale = bodySegmentData.data("TextureAlphaScale");
            
            bodySegment = bodySimulation.bodySegment(segmentName);
            if( bodySegment == NULL ) continue;
            
            bodyNode = bodySegment->node();
        
            int visualSegmentCount = bodyVisualization.mVisualBodySegments.size();
            visBodySegmentExists = false;
            for(int vsI=0; vsI<visualSegmentCount; ++vsI)
            {
                visBodySegment = bodyVisualization.mVisualBodySegments[vsI];
                if( visBodySegment->mBodyNode == bodyNode )
                {
                    visBodySegmentExists = true;
                    break;
                }
            }
            
            if( visBodySegmentExists == false )
            {
                visBodySegment = new VisualBodySegment( bodyNode );
                bodyVisualization.mVisualBodySegments.append( visBodySegment );
                //visBodySegment->initialize();
            }
            
            visBodySegment->mWidthScale = segmentWidthScale;
            visBodySegment->mColor = vis2::Vector4f( segmentColor[0], segmentColor[1], segmentColor[2], segmentColor[3] );
            visBodySegment->mTextureOffset = vis2::Vector2f( segmentTextureOffset[0], segmentTextureOffset[1] );
            visBodySegment->mTextureScale = vis2::Vector2f( segmentTextureScale[0], segmentTextureScale[1] );
            visBodySegment->mTextureColorScale[0] = segmentTextureColorScale;
            visBodySegment->mTextureAlphaScale[0] = segmentTextureAlphaScale;
            visBodySegment->mTextureCoordChange = true;
        }
        
        ///////////////////////
        // visual body wings //
        ///////////////////////
        
        // reference visual body wing
        SerializeData refBodyWingData = bodyVisSettings.data("RefBodyWing");
        
        VisualBodyWing& refBodyWing = bodyVisualization.mRefVisualBodyWing;
        
        float wingRefLineWidth = refBodyWingData.data("LineWidth");
        vis2::Arrayf wingRefColor = refBodyWingData.data("Color");
        vis2::Arrayf wingRefTextureOffset = refBodyWingData.data("TextureOffset");
        vis2::Arrayf wingRefTextureScale = refBodyWingData.data("TextureScale");
        float wingRefTextureColorScale = refBodyWingData.data("TextureColorScale");
        float wingRefTextureAlphaScale = refBodyWingData.data("TextureAlphaScale");
        
        refBodyWing.sLineWidth = wingRefLineWidth;
        refBodyWing.mColor = vis2::Vector4f( wingRefColor[0], wingRefColor[1], wingRefColor[2], wingRefColor[3] );
        refBodyWing.mTextureOffset = vis2::Vector2f( wingRefTextureOffset[0], wingRefTextureOffset[1] );
        refBodyWing.mTextureScale = vis2::Vector2f( wingRefTextureScale[0], wingRefTextureScale[1] );
        refBodyWing.mTextureColorScale[0] = wingRefTextureColorScale;
        refBodyWing.mTextureAlphaScale[0] = wingRefTextureAlphaScale;
               
        // visual body wings
        vis2::Array< SerializeData > bodyWingsData = bodyVisSettings.data("BodyWings");
        int bodyWingCount = bodyWingsData.size();
        VisualBodyWing* visBodyWing;
        bool visBodyWingExists;
        
        for(int wI=0; wI<bodyWingCount; ++wI)
        {
            SerializeData bodyWingData = bodyWingsData[wI].data("BodyWing");
            
            vis2::Array< base::String > wingSegmentNames = bodyWingData.data("BodySegments");
            int wingSegmentCount = wingSegmentNames.size();
            vis2::Array< BodySegment* > wingSegments(wingSegmentCount);
            for(int wsI=0; wsI<wingSegmentCount; ++wsI)
            {
                bodySegment = bodySimulation.bodySegment(wingSegmentNames[wsI]);
                if(bodySegment == NULL) break;
                wingSegments[wsI] = bodySegment;
            }
            vis2::Arrayf wingColor = bodyWingData.data("Color");
            vis2::Arrayf wingTextureOffset = bodyWingData.data("TextureOffset");
            vis2::Arrayf wingTextureScale = bodyWingData.data("TextureScale");
            float wingTextureColorScale = bodyWingData.data("TextureColorScale");
            float wingTextureAlphaScale = bodyWingData.data("TextureAlphaScale");
            
            int visualWingCount = bodyVisualization.mVisualBodyWings.size();
            visBodyWingExists = false;
            
            for(int vwI=0; vwI<visualWingCount; ++vwI)
            {
                visBodyWing = bodyVisualization.mVisualBodyWings[vwI];
                
                if( visBodyWing->mSegments.size() == wingSegmentCount )
                {
                    visBodyWingExists = true;
                    
                    for(int wsI=0; wsI<wingSegmentCount; ++wsI)
                    {
                        if( visBodyWing->mSegments.contains( wingSegments[wsI] ) == false )
                        {
                            visBodyWingExists = false;
                            break;
                        }
                    }
                }
                
                if( visBodyWingExists == true ) break;
            }
            
            if( visBodyWingExists == false )
            {
                visBodyWing = new VisualBodyWing( wingSegments );
                bodyVisualization.mVisualBodyWings.append( visBodyWing );
                //visBodyWing->initialize();
            }

            visBodyWing->mColor = vis2::Vector4f( wingColor[0], wingColor[1], wingColor[2], wingColor[3] );
            visBodyWing->mTextureOffset = vis2::Vector2f( wingTextureOffset[0], wingTextureOffset[1] );
            visBodyWing->mTextureScale = vis2::Vector2f( wingTextureScale[0], wingTextureScale[1] );
            visBodyWing->mTextureColorScale[0] = wingTextureColorScale;
            visBodyWing->mTextureAlphaScale[0] = wingTextureColorScale;
            visBodyWing->mTextureCoordChange = true;
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

SerializeData
SerializeTools::serializeEvolution()
{
    //std::cout << "SerializeTools::serializeEvolution() begin\n";
    
    SerializeData evolutionData;
    
    try
    {
    
        EvolutionManager& evolutionManager = EvolutionManager::get();
        const vis2::Array< Genotype* >& genotypes = evolutionManager.genotypes();
        int genotypeCount = genotypes.size();
        
        if( genotypeCount == 0 ) return evolutionData;
        
        // serialize evolution settings
        SerializeData evolutionSettings;
        evolutionData.add("EvolutionSettings", evolutionSettings);
        evolutionSettings.add("PopulationSize", genotypeCount);
        evolutionSettings.add("TournamentSize", evolutionManager.tournamentSize() );
        evolutionSettings.add("FitnessEvaluationDuration", evolutionManager.fitnessEvaluationDuration() );
        evolutionSettings.add("FitnessEvaluationOffset", evolutionManager.fitnessEvaluationOffset() );
        
        Genotype* genotype0 = genotypes[0];
        Chromosome< NeuronGene >* neuronChromosome0 = genotype0->neuronChromosome();
        Chromosome< NeuralConnectionGene >* neuralConnectionChromosome0 = genotype0->neuralConnectionChromosome();
        Chromosome< SensorGene >* sensorChromosome0 = genotype0->sensorChromosome();
        Chromosome< MotorGene >* motorChromosome0 = genotype0->motorChromosome();
        
        if( neuronChromosome0->genes().size() == 0 ) return evolutionData;
        if( neuralConnectionChromosome0->genes().size() == 0 ) return evolutionData;
        if( sensorChromosome0->genes().size() == 0 ) return evolutionData;
        if( motorChromosome0->genes().size() == 0 ) return evolutionData;
        
        NeuronGene* neuronGene0 = neuronChromosome0->genes()[0];
        NeuralConnectionGene* neuralConnectionGene0 = neuralConnectionChromosome0->genes()[0];
        SensorGene* sensorGene0 = sensorChromosome0->genes()[0];
        MotorGene* motorGene0 = motorChromosome0->genes()[0];
        
        // serialize chromosome and gene settings
        SerializeData neuronChromosomeSettings;
        evolutionSettings.add( "NeuronChromosomeSettings", neuronChromosomeSettings);
        neuronChromosomeSettings.add("RecombinationProbability", neuronChromosome0->recombinationProbability());
        neuronChromosomeSettings.add("AssymRecomProbability", neuronChromosome0->assymRecomProbability());
        evolutionSettings.add( "NeuronGeneSettings", serializeGeneSettings( neuronGene0 ) );
        
        SerializeData neuralConnectionChromosomeSettings;
        evolutionSettings.add( "NeuralConnectionChromosomeSettings", neuralConnectionChromosomeSettings);
        neuralConnectionChromosomeSettings.add("RecombinationProbability", neuralConnectionChromosome0->recombinationProbability());
        neuralConnectionChromosomeSettings.add("AssymRecomProbability", neuralConnectionChromosome0->assymRecomProbability());
        evolutionSettings.add( "NeuralConnectionGeneSettings", serializeGeneSettings( neuralConnectionGene0 ) );
        
        SerializeData sensorChromosomeSettings;
        evolutionSettings.add( "SensorChromosomeSettings", sensorChromosomeSettings);
        sensorChromosomeSettings.add("RecombinationProbability", sensorChromosome0->recombinationProbability());
        sensorChromosomeSettings.add("AssymRecomProbability", sensorChromosome0->assymRecomProbability());
        evolutionSettings.add( "SensorGeneSettings", serializeGeneSettings( sensorGene0 ) );
        
        SerializeData motorChromosomeSettings;
        evolutionSettings.add( "MotorChromosomeSettings", motorChromosomeSettings);
        motorChromosomeSettings.add("RecombinationProbability", motorChromosome0->recombinationProbability());
        motorChromosomeSettings.add("AssymRecomProbability", motorChromosome0->assymRecomProbability());
        evolutionSettings.add( "MotorGeneSettings", serializeGeneSettings( motorGene0 ) );
        
        // serialize genotypes
        vis2::Array<SerializeData> genotypesData(genotypeCount);
        evolutionData.add("Genotypes", genotypesData);
        
        for(int gtI=0; gtI<genotypeCount; ++gtI)
        {
            Genotype* genotype = genotypes[gtI];
            
            SerializeData genotypeData;
            genotypesData[gtI].add( "Genotype", genotypeData );
            genotypeData.add("Index", gtI);
            
            // neuron chromosome
            Chromosome< NeuronGene >* neuronChromosome = genotype->neuronChromosome();
            const QVector< NeuronGene* >& neuronGenes = neuronChromosome->genes();
            int neuronGeneCount = neuronGenes.size();
            vis2::Array<SerializeData> neuronGenesData(neuronGeneCount);
            genotypeData.add("NeuronGeneValues", neuronGenesData);
            for(int gI=0; gI<neuronGeneCount; ++gI) neuronGenesData[gI].add( "Gene", serializeGeneValues( gI, neuronGenes[gI] ) );
            
            // neural connections chromosome
            Chromosome< NeuralConnectionGene >* neuralConnectionChromosome = genotype->neuralConnectionChromosome();
            const QVector< NeuralConnectionGene* >& neuralConnectionGenes = neuralConnectionChromosome->genes();
            int neuralConnectionGeneCount = neuralConnectionGenes.size();
            vis2::Array<SerializeData> neuralConnectionGenesData(neuralConnectionGeneCount);
            genotypeData.add("NeuralConnectionGeneValues", neuralConnectionGenesData);
            for(int gI=0; gI<neuralConnectionGeneCount; ++gI) neuralConnectionGenesData[gI].add( "Gene", serializeGeneValues( gI, neuralConnectionGenes[gI] ) );
            
            // sensor chromosome
            Chromosome< SensorGene >* sensorChromosome = genotype->sensorChromosome();
            const QVector< SensorGene* >& sensorGenes = sensorChromosome->genes();
            int sensorGeneCount = sensorGenes.size();
            vis2::Array<SerializeData> sensorGenesData(sensorGeneCount);
            genotypeData.add("SensorGeneValues", sensorGenesData);
            for(int gI=0; gI<sensorGeneCount; ++gI) sensorGenesData[gI].add( "Gene", serializeGeneValues( gI, sensorGenes[gI] ) );
           
            // motor chromosome
            Chromosome< MotorGene >* motorChromosome = genotype->motorChromosome();
            const QVector< MotorGene* >& motorGenes = motorChromosome->genes();
            int motorGeneCount = motorGenes.size();
            vis2::Array<SerializeData> motorGenesData(motorGeneCount);
            genotypeData.add("MotorGeneValues", motorGenesData);
            for(int gI=0; gI<motorGeneCount; ++gI) motorGenesData[gI].add( "Gene", serializeGeneValues( gI, motorGenes[gI] ) );
        }
    
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( base::Exception& e)
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "SerializeTools::serializeEvolution() end\n";
    
    return evolutionData;
}

SerializeData
SerializeTools::serializeGeneSettings( NeuronGene* pGene )
{
    SerializeData geneSettingsData;
    
    TypedGeneValue<float>* activityGeneValue = pGene->fullGeneValue<float>("activity" );
    SerializeData activityGeneSettingsData;
    geneSettingsData.add( "ActivityGeneSettings", activityGeneSettingsData );
    activityGeneSettingsData.add( "MinValue", activityGeneValue->minValue() );
    activityGeneSettingsData.add( "MaxValue", activityGeneValue->maxValue() );
    activityGeneSettingsData.add( "MutationProbability", activityGeneValue->mutationProbability() );
    activityGeneSettingsData.add( "MutationRange", activityGeneValue->mutationRange() );
    
    TypedGeneValue<float>* minActivityGeneValue = pGene->fullGeneValue<float>("minActivity" );
    SerializeData minActivityGeneSettingsData;
    geneSettingsData.add( "MinActivityGeneSettings", minActivityGeneSettingsData );
    minActivityGeneSettingsData.add( "MinValue", minActivityGeneValue->minValue() );
    minActivityGeneSettingsData.add( "MaxValue", minActivityGeneValue->maxValue() );
    minActivityGeneSettingsData.add( "MutationProbability", minActivityGeneValue->mutationProbability() );
    minActivityGeneSettingsData.add( "MutationRange", minActivityGeneValue->mutationRange() );
    
    TypedGeneValue<float>* maxActivityGeneValue = pGene->fullGeneValue<float>("maxActivity" );
    SerializeData maxActivityGeneSettingData;
    geneSettingsData.add( "MaxActivityGeneSettings", maxActivityGeneSettingData );
    maxActivityGeneSettingData.add( "MinValue", maxActivityGeneValue->minValue() );
    maxActivityGeneSettingData.add( "MaxValue", maxActivityGeneValue->maxValue() );
    maxActivityGeneSettingData.add( "MutationProbability", maxActivityGeneValue->mutationProbability() );
    maxActivityGeneSettingData.add( "MutationRange", maxActivityGeneValue->mutationRange() );
    
    TypedGeneValue<float>* gainGeneValue = pGene->fullGeneValue<float>("gain" );
    SerializeData gainGeneSettingsData;
    geneSettingsData.add( "GainGeneSettings", gainGeneSettingsData );
    gainGeneSettingsData.add( "MinValue", gainGeneValue->minValue() );
    gainGeneSettingsData.add( "MaxValue", gainGeneValue->maxValue() );
    gainGeneSettingsData.add( "MutationProbability", gainGeneValue->mutationProbability() );
    gainGeneSettingsData.add( "MutationRange", gainGeneValue->mutationRange() );
    
    TypedGeneValue<float>* decayGeneValue = pGene->fullGeneValue<float>("decay" );
    SerializeData decayGeneSettingsData;
    geneSettingsData.add( "DecayGeneValue", decayGeneSettingsData );
    decayGeneSettingsData.add( "MinValue", decayGeneValue->minValue() );
    decayGeneSettingsData.add( "MaxValue", decayGeneValue->maxValue() );
    decayGeneSettingsData.add( "MutationProbability", decayGeneValue->mutationProbability() );
    decayGeneSettingsData.add( "MutationRange", decayGeneValue->mutationRange() );
    
    TypedGeneValue<float>* fireThresholdGeneValue = pGene->fullGeneValue<float>("fireThreshold" );
    SerializeData fireThresholdGeneSettingsData;
    geneSettingsData.add( "FireThresholdGeneSettings", fireThresholdGeneSettingsData );    
    fireThresholdGeneSettingsData.add( "MinValue", fireThresholdGeneValue->minValue() );
    fireThresholdGeneSettingsData.add( "MaxValue", fireThresholdGeneValue->maxValue() );
    fireThresholdGeneSettingsData.add( "MutationProbability", fireThresholdGeneValue->mutationProbability() );
    fireThresholdGeneSettingsData.add( "MutationRange", fireThresholdGeneValue->mutationRange() );
    
    TypedGeneValue<float>* fireDecayGeneValue = pGene->fullGeneValue<float>("fireDecay" );
    SerializeData fireDecayGeneSettingsData;
    geneSettingsData.add( "FireDecayGeneSettings", fireDecayGeneSettingsData );
    fireDecayGeneSettingsData.add( "MinValue", fireDecayGeneValue->minValue() );
    fireDecayGeneSettingsData.add( "MaxValue", fireDecayGeneValue->maxValue() );
    fireDecayGeneSettingsData.add( "MutationProbability", fireDecayGeneValue->mutationProbability() );
    fireDecayGeneSettingsData.add( "MutationRange", fireDecayGeneValue->mutationRange() );
    
    TypedGeneValue<int>* refractoryPeriodGeneValue = pGene->fullGeneValue<int>("refractoryPeriod" );
    SerializeData refractoryPeriodGeneSettingsData;
    geneSettingsData.add( "RefractoryPeriodGeneSettings", refractoryPeriodGeneSettingsData );
    refractoryPeriodGeneSettingsData.add( "MinValue", refractoryPeriodGeneValue->minValue() );
    refractoryPeriodGeneSettingsData.add( "MaxValue", refractoryPeriodGeneValue->maxValue() );
    refractoryPeriodGeneSettingsData.add( "MutationProbability", refractoryPeriodGeneValue->mutationProbability() );
    refractoryPeriodGeneSettingsData.add( "MutationRange", refractoryPeriodGeneValue->mutationRange() );

    return geneSettingsData;
}

SerializeData
SerializeTools::serializeGeneSettings( NeuralConnectionGene* pGene )
{
    SerializeData geneSettingsData;
    
    TypedGeneValue<int>* neuron1GeneValue = pGene->fullGeneValue<int>("neuron1" );
    SerializeData neuron1GeneSettingsData;
    geneSettingsData.add( "Neuron1GeneSettings", neuron1GeneSettingsData );
    
    neuron1GeneSettingsData.add( "MinValue", neuron1GeneValue->minValue() );
    neuron1GeneSettingsData.add( "MaxValue", neuron1GeneValue->maxValue() );
    neuron1GeneSettingsData.add( "MutationProbability", neuron1GeneValue->mutationProbability() );
    neuron1GeneSettingsData.add( "MutationRange", neuron1GeneValue->mutationRange() );
    
    TypedGeneValue<int>* neuron2GeneValue = pGene->fullGeneValue<int>("neuron2" );
    SerializeData neuron2GeneSettingsData;
    geneSettingsData.add( "Neuron2GeneSettings", neuron2GeneSettingsData );
    
    neuron2GeneSettingsData.add( "MinValue", neuron2GeneValue->minValue() );
    neuron2GeneSettingsData.add( "MaxValue", neuron2GeneValue->maxValue() );
    neuron2GeneSettingsData.add( "MutationProbability", neuron2GeneValue->mutationProbability() );
    neuron2GeneSettingsData.add( "MutationRange", neuron2GeneValue->mutationRange() );
    
    TypedGeneValue<float>* scaleGeneValue = pGene->fullGeneValue<float>("scale" );
    SerializeData scaleGeneSettingsData;
    geneSettingsData.add( "ScaleGeneSettings", scaleGeneSettingsData );
    
    scaleGeneSettingsData.add( "MinValue", scaleGeneValue->minValue() );
    scaleGeneSettingsData.add( "MaxValue", scaleGeneValue->maxValue() );
    scaleGeneSettingsData.add( "MutationProbability", scaleGeneValue->mutationProbability() );
    scaleGeneSettingsData.add( "MutationRange", scaleGeneValue->mutationRange() );
    
    TypedGeneValue<int>* delayGeneValue = pGene->fullGeneValue<int>("delay" );
    SerializeData delayGeneSettingsData;
    geneSettingsData.add( "DelayGeneSettings", delayGeneSettingsData );
    
    delayGeneSettingsData.add( "MinValue", delayGeneValue->minValue() );
    delayGeneSettingsData.add( "MaxValue", delayGeneValue->maxValue() );
    delayGeneSettingsData.add( "MutationProbability", delayGeneValue->mutationProbability() );
    delayGeneSettingsData.add( "MutationRange", delayGeneValue->mutationRange() );
    
    return geneSettingsData;
}

SerializeData
SerializeTools::serializeGeneSettings( SensorGene* pGene )
{
    SerializeData geneSettingsData;
    
    TypedGeneValue<int>* sensorTypeGeneValue = pGene->fullGeneValue<int>("sensorType" );
    SerializeData sensorTypeGeneSettingsData;
    geneSettingsData.add( "SensorTypeGeneSettings", sensorTypeGeneSettingsData );
    sensorTypeGeneSettingsData.add( "MinValue", sensorTypeGeneValue->minValue() );
    sensorTypeGeneSettingsData.add( "MaxValue", sensorTypeGeneValue->maxValue() );
    sensorTypeGeneSettingsData.add( "MutationProbability", sensorTypeGeneValue->mutationProbability() );
    sensorTypeGeneSettingsData.add( "MutationRange", sensorTypeGeneValue->mutationRange() );
    
    TypedGeneValue<int>* neuronGeneValue = pGene->fullGeneValue<int>("neuron" );
    SerializeData neuronGeneSettingsData;
    geneSettingsData.add( "NeuronGeneSettings", neuronGeneSettingsData );
    neuronGeneSettingsData.add( "MinValue", neuronGeneValue->minValue() );
    neuronGeneSettingsData.add( "MaxValue", neuronGeneValue->maxValue() );
    neuronGeneSettingsData.add( "MutationProbability", neuronGeneValue->mutationProbability() );
    neuronGeneSettingsData.add( "MutationRange", neuronGeneValue->mutationRange() );
    
    TypedGeneValue<int>* segmentGeneValue = pGene->fullGeneValue<int>("segment" );
    SerializeData segmentGeneSettingsData;
    geneSettingsData.add( "SegmentGeneSettings", segmentGeneSettingsData );
    segmentGeneSettingsData.add( "MinValue", segmentGeneValue->minValue() );
    segmentGeneSettingsData.add( "MaxValue", segmentGeneValue->maxValue() );
    segmentGeneSettingsData.add( "MutationProbability", segmentGeneValue->mutationProbability() );
    segmentGeneSettingsData.add( "MutationRange", segmentGeneValue->mutationRange() );
    
    TypedGeneValue<int>* springGeneValue = pGene->fullGeneValue<int>("spring" );
    SerializeData springGeneSettingsData;
    geneSettingsData.add( "SpringGeneSettings", springGeneSettingsData );
    springGeneSettingsData.add( "MinValue", springGeneValue->minValue() );
    springGeneSettingsData.add( "MaxValue", springGeneValue->maxValue() );
    springGeneSettingsData.add( "MutationProbability", springGeneValue->mutationProbability() );
    springGeneSettingsData.add( "MutationRange", springGeneValue->mutationRange() );
    
    TypedGeneValue<vis2::Vector3f>* minValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("minValue" );
    SerializeData minValueGeneSettingsData;
    geneSettingsData.add( "MinValueGeneSettings", minValueGeneSettingsData );
    minValueGeneSettingsData.add( "MinValue", vis2::Array<float>( minValueGeneValue->minValue().x, minValueGeneValue->minValue().y, minValueGeneValue->minValue().z ) );
    minValueGeneSettingsData.add( "MaxValue", vis2::Array<float>( minValueGeneValue->maxValue().x, minValueGeneValue->maxValue().y, minValueGeneValue->maxValue().z ) );
    minValueGeneSettingsData.add( "MutationProbability", minValueGeneValue->mutationProbability() );
    minValueGeneSettingsData.add( "MutationRange", vis2::Array<float>( minValueGeneValue->mutationRange().x, minValueGeneValue->mutationRange().y, minValueGeneValue->mutationRange().z ) );
    
    TypedGeneValue<vis2::Vector3f>* maxValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("maxValue" );
    SerializeData maxValueGeneSettingsData;
    geneSettingsData.add( "MaxValueGeneSettings", maxValueGeneSettingsData );
    maxValueGeneSettingsData.add( "MinValue", vis2::Array<float>( maxValueGeneValue->minValue().x, maxValueGeneValue->minValue().y, maxValueGeneValue->minValue().z ) );
    maxValueGeneSettingsData.add( "MaxValue", vis2::Array<float>( maxValueGeneValue->maxValue().x, maxValueGeneValue->maxValue().y, maxValueGeneValue->maxValue().z ) );
    maxValueGeneSettingsData.add( "MutationProbability", maxValueGeneValue->mutationProbability() );
    maxValueGeneSettingsData.add( "MutationRange", vis2::Array<float>( maxValueGeneValue->mutationRange().x, maxValueGeneValue->mutationRange().y, maxValueGeneValue->mutationRange().z ) );

    return geneSettingsData;
}

SerializeData
SerializeTools::serializeGeneSettings( MotorGene* pGene )
{
    SerializeData geneSettingsData;
    
    TypedGeneValue<int>* motorTypeGeneValue = pGene->fullGeneValue<int>("motorType" );
    SerializeData motorTypeGeneSettingsData;
    geneSettingsData.add( "MotorTypeGeneSettings", motorTypeGeneSettingsData );
    motorTypeGeneSettingsData.add( "MinValue", motorTypeGeneValue->minValue() );
    motorTypeGeneSettingsData.add( "MaxValue", motorTypeGeneValue->maxValue() );
    motorTypeGeneSettingsData.add( "MutationProbability", motorTypeGeneValue->mutationProbability() );
    motorTypeGeneSettingsData.add( "MutationRange", motorTypeGeneValue->mutationRange() );
    
    TypedGeneValue<int>* neuronGeneValue = pGene->fullGeneValue<int>("neuron" );
    SerializeData neuronGeneSettingsData;
    geneSettingsData.add( "NeuronGeneSettings", neuronGeneSettingsData );
    neuronGeneSettingsData.add( "MinValue", neuronGeneValue->minValue() );
    neuronGeneSettingsData.add( "MaxValue", neuronGeneValue->maxValue() );
    neuronGeneSettingsData.add( "MutationProbability", neuronGeneValue->mutationProbability() );
    neuronGeneSettingsData.add( "MutationRange", neuronGeneValue->mutationRange() );
    
    TypedGeneValue<int>* segmentGeneValue = pGene->fullGeneValue<int>("segment" );
    SerializeData segmentGeneSettingsData;
    geneSettingsData.add( "SegmentGeneSettings", segmentGeneSettingsData );
    segmentGeneSettingsData.add( "MinValue", segmentGeneValue->minValue() );
    segmentGeneSettingsData.add( "MaxValue", segmentGeneValue->maxValue() );
    segmentGeneSettingsData.add( "MutationProbability", segmentGeneValue->mutationProbability() );
    segmentGeneSettingsData.add( "MutationRange", segmentGeneValue->mutationRange() );
    
    TypedGeneValue<int>* springGeneValue = pGene->fullGeneValue<int>("spring" );
    SerializeData springGeneSettingsData;
    geneSettingsData.add( "SpringGeneSettings", springGeneSettingsData );
    springGeneSettingsData.add( "MinValue", springGeneValue->minValue() );
    springGeneSettingsData.add( "MaxValue", springGeneValue->maxValue() );
    springGeneSettingsData.add( "MutationProbability", springGeneValue->mutationProbability() );
    springGeneSettingsData.add( "MutationRange", springGeneValue->mutationRange() );
    
    TypedGeneValue<vis2::Vector3f>* minValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("minValue" );
    SerializeData minValueGeneSettingsData;
    geneSettingsData.add( "MinValueGeneSettings", minValueGeneSettingsData );
    minValueGeneSettingsData.add( "MinValue", vis2::Array<float>( minValueGeneValue->minValue().x, minValueGeneValue->minValue().y, minValueGeneValue->minValue().z ) );
    minValueGeneSettingsData.add( "MaxValue", vis2::Array<float>( minValueGeneValue->maxValue().x, minValueGeneValue->maxValue().y, minValueGeneValue->maxValue().z ) );
    minValueGeneSettingsData.add( "MutationProbability", minValueGeneValue->mutationProbability() );
    minValueGeneSettingsData.add( "MutationRange", vis2::Array<float>( minValueGeneValue->mutationRange().x, minValueGeneValue->mutationRange().y, minValueGeneValue->mutationRange().z ) );
    
    TypedGeneValue<vis2::Vector3f>* maxValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("maxValue" );
    SerializeData maxValueGeneSettingsData;
    geneSettingsData.add( "MaxValueGeneSettings", maxValueGeneSettingsData );
    maxValueGeneSettingsData.add( "MinValue", vis2::Array<float>( maxValueGeneValue->minValue().x, maxValueGeneValue->minValue().y, maxValueGeneValue->minValue().z ) );
    maxValueGeneSettingsData.add( "MaxValue", vis2::Array<float>( maxValueGeneValue->maxValue().x, maxValueGeneValue->maxValue().y, maxValueGeneValue->maxValue().z ) );
    maxValueGeneSettingsData.add( "MutationProbability", maxValueGeneValue->mutationProbability() );
    maxValueGeneSettingsData.add( "MutationRange", vis2::Array<float>( maxValueGeneValue->mutationRange().x, maxValueGeneValue->mutationRange().y, maxValueGeneValue->mutationRange().z ) );    
    
    return geneSettingsData;
}

SerializeData
SerializeTools::serializeGeneValues( int pGeneIndex, NeuronGene* pGene )
{
    SerializeData geneValuesData;
    
    geneValuesData.add("Index", pGeneIndex );
    geneValuesData.add("Activity", pGene->geneValue<float>("activity" ) );
    geneValuesData.add("MinActivity", pGene->geneValue<float>("minActivity" ) );
    geneValuesData.add("MaxActivity", pGene->geneValue<float>("maxActivity" ) );
    geneValuesData.add("Gain", pGene->geneValue<float>("gain" ) );
    geneValuesData.add("Decay", pGene->geneValue<float>("decay" ) );
    geneValuesData.add("FireThreshold", pGene->geneValue<float>("fireThreshold" ) );
    geneValuesData.add("FireDecay", pGene->geneValue<float>("fireDecay" ) );
    geneValuesData.add("RefractoryPeriod", pGene->geneValue<int>("refractoryPeriod" ) );
    
    return geneValuesData;
}

SerializeData
SerializeTools::serializeGeneValues( int pGeneIndex, NeuralConnectionGene* pGene )
{
    SerializeData geneValuesData;
    
    geneValuesData.add("Index", pGeneIndex );
    geneValuesData.add("Neuron1", pGene->geneValue<int>("neuron1" ) );
    geneValuesData.add("Neuron2", pGene->geneValue<int>("neuron2" ) );
    geneValuesData.add("Scale", pGene->geneValue<float>("scale" ) );
    geneValuesData.add("Delay", pGene->geneValue<int>("delay" ) );
    
    return geneValuesData;
}

SerializeData
SerializeTools::serializeGeneValues( int pGeneIndex, SensorGene* pGene )
{
    SerializeData geneValuesData;
    
    geneValuesData.add("Index", pGeneIndex );
    geneValuesData.add("SensorType", pGene->geneValue<int>("sensorType" ) );
    geneValuesData.add("Neuron", pGene->geneValue<int>("neuron" ) );
    geneValuesData.add("Segment", pGene->geneValue<int>("segment" ) );
    geneValuesData.add("Spring", pGene->geneValue<int>("spring" ) );
    const vis2::Vector3f& minValue = pGene->geneValue<vis2::Vector3f>("minValue");
    geneValuesData.add("MinValue", vis2::Array<float>( minValue.x, minValue.y, minValue.z ) );
    const vis2::Vector3f& maxValue = pGene->geneValue<vis2::Vector3f>("maxValue");
    geneValuesData.add("MaxValue", vis2::Array<float>( maxValue.x, maxValue.y, maxValue.z ) );
    
    return geneValuesData;
}

SerializeData
SerializeTools::serializeGeneValues( int pGeneIndex, MotorGene* pGene )
{
    SerializeData geneValuesData;
    
    geneValuesData.add("Index", pGeneIndex );
    geneValuesData.add("MotorType", pGene->geneValue<int>("motorType" ) );
    geneValuesData.add("Neuron", pGene->geneValue<int>("neuron" ) );
    geneValuesData.add("Segment", pGene->geneValue<int>("segment" ) );
    geneValuesData.add("Spring", pGene->geneValue<int>("spring" ) );
    const vis2::Vector3f& minValue = pGene->geneValue<vis2::Vector3f>("minValue");
    geneValuesData.add("MinValue", vis2::Array<float>( minValue.x, minValue.y, minValue.z ) );
    const vis2::Vector3f& maxValue = pGene->geneValue<vis2::Vector3f>("maxValue");
    geneValuesData.add("MaxValue", vis2::Array<float>( maxValue.x, maxValue.y, maxValue.z ) );
    
    return geneValuesData;
}

void
SerializeTools::deserializeEvolution( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        EvolutionManager& evolutionManager = EvolutionManager::get();
        evolutionManager.clear();
        
        // deserialize evolution settings
        SerializeData evolutionSettings = pData.data( "EvolutionSettings" );
        int populationSize = evolutionSettings.data("PopulationSize");
        int tournamentSize = evolutionSettings.data("TournamentSize");
        int fitnessEvaluationDuration = evolutionSettings.data("FitnessEvaluationDuration");
        int fitnessEvaluationOffset = evolutionSettings.data("FitnessEvaluationOffset");
                
        evolutionManager.init( populationSize );
        evolutionManager.setTournamentSize(tournamentSize);
        evolutionManager.setFitnessEvaluationDuration(fitnessEvaluationDuration);
        evolutionManager.setFitnessEvaluationOffset(fitnessEvaluationOffset);
        
        // deserialize chromosome and gene settings
        SerializeData neuronChromosomeSettings = evolutionSettings.data("NeuronChromosomeSettings");
        float neuronChromosomeRecombinationProbability = neuronChromosomeSettings.data("RecombinationProbability");
        float neuronChromosomeAssymRecomProbability = neuronChromosomeSettings.data("AssymRecomProbability");
        
        SerializeData neuralConnectionChromosomeSettings = evolutionSettings.data("NeuralConnectionChromosomeSettings");
        float neuralConnectionChromosomeRecombinationProbability = neuralConnectionChromosomeSettings.data("RecombinationProbability");
        float neuralConnectionChromosomeAssymRecomProbability = neuralConnectionChromosomeSettings.data("AssymRecomProbability");
 
        SerializeData sensorChromosomeSettings = evolutionSettings.data("SensorChromosomeSettings");
        float sensorChromosomeRecombinationProbability = sensorChromosomeSettings.data("RecombinationProbability");
        float sensorChromosomeAssymRecomProbability = sensorChromosomeSettings.data("AssymRecomProbability");
 
        SerializeData motorChromosomeSettings = evolutionSettings.data("MotorChromosomeSettings");
        float motorChromosomeRecombinationProbability = motorChromosomeSettings.data("RecombinationProbability");
        float motorChromosomeAssymRecomProbability = motorChromosomeSettings.data("AssymRecomProbability");
        
        NeuronGene* neuronSettingsGene = new NeuronGene();
        NeuralConnectionGene* neuralConnectionSettingsGene = new NeuralConnectionGene();
        SensorGene* sensorSettingsGene = new SensorGene();
        MotorGene* motorSettingsGene = new MotorGene();
        
        deserializeGeneSettings( neuronSettingsGene, evolutionSettings.data( "NeuronGeneSettings" ) );
        deserializeGeneSettings( neuralConnectionSettingsGene, evolutionSettings.data( "NeuralConnectionGeneSettings" ) );
        deserializeGeneSettings( sensorSettingsGene, evolutionSettings.data( "SensorGeneSettings" ) );
        deserializeGeneSettings( motorSettingsGene, evolutionSettings.data( "MotorGeneSettings" ) );
        
        // deserialize genotypes
        vis2::Array<SerializeData> genotypesData = pData.data("Genotypes");
        const vis2::Array< Genotype* >& genotypes = evolutionManager.genotypes();
        int genotypeCount = genotypesData.size();
        
        for(int gtI=0; gtI<genotypeCount; ++gtI)
        {
            SerializeData genotypeData = genotypesData[gtI].data("Genotype");
            int genotypeIndex = genotypeData.data("Index");
            Genotype* genotype = genotypes[genotypeIndex];
            
            vis2::Array<SerializeData> neuronGeneValuesData = genotypeData.data("NeuronGeneValues");
            int neuronGeneCount = neuronGeneValuesData.size();
            Chromosome< NeuronGene >* neuronChromosome = genotype->neuronChromosome();
            neuronChromosome->reset( neuronGeneCount, neuronChromosomeRecombinationProbability, neuronChromosomeAssymRecomProbability );
            const QVector< NeuronGene* >& neuronGenes = neuronChromosome->genes();
            for(int gI=0; gI<neuronGeneCount; ++gI)
            {
                SerializeData neuronGeneValueData = neuronGeneValuesData[gI].data("Gene");
                int geneIndex = neuronGeneValueData.data("Index");
                NeuronGene* neuronGene = neuronGenes[geneIndex];
                deserializeGeneValues( neuronGene, neuronSettingsGene, neuronGeneValueData );
            }
            
            vis2::Array<SerializeData> neuralConnectionGeneValuesData = genotypeData.data("NeuralConnectionGeneValues");
            int neuralConnectionGeneCount = neuralConnectionGeneValuesData.size();
            Chromosome< NeuralConnectionGene >* neuralConnectionChromosome = genotype->neuralConnectionChromosome();
            neuralConnectionChromosome->reset( neuralConnectionGeneCount, neuralConnectionChromosomeRecombinationProbability, neuralConnectionChromosomeAssymRecomProbability );
            const QVector< NeuralConnectionGene* >& neuralConnectionGenes = neuralConnectionChromosome->genes();
            for(int gI=0; gI<neuralConnectionGeneCount; ++gI)
            {
                SerializeData neuralConnectionGeneValueData = neuralConnectionGeneValuesData[gI].data("Gene");
                int geneIndex = neuralConnectionGeneValueData.data("Index");
                NeuralConnectionGene* neuralConnectionGene = neuralConnectionGenes[geneIndex];
                deserializeGeneValues( neuralConnectionGene, neuralConnectionSettingsGene, neuralConnectionGeneValueData );
            }
            
            vis2::Array<SerializeData> sensorGeneValuesData = genotypeData.data("SensorGeneValues");
            int sensorGeneCount = sensorGeneValuesData.size();
            Chromosome< SensorGene >* sensorChromosome = genotype->sensorChromosome();
            sensorChromosome->reset( sensorGeneCount, sensorChromosomeRecombinationProbability, sensorChromosomeAssymRecomProbability );
            const QVector< SensorGene* >& sensorGenes = sensorChromosome->genes();
            for(int gI=0; gI<sensorGeneCount; ++gI)
            {
                SerializeData sensorGeneValueData = sensorGeneValuesData[gI].data("Gene");
                int geneIndex = sensorGeneValueData.data("Index");
                SensorGene* sensorGene = sensorGenes[geneIndex];
                deserializeGeneValues( sensorGene, sensorSettingsGene, sensorGeneValueData );
            }
            
            vis2::Array<SerializeData> motorGeneValuesData = genotypeData.data("MotorGeneValues");
            int motorGeneCount = motorGeneValuesData.size();
            Chromosome< MotorGene >* motorChromosome = genotype->motorChromosome();
            motorChromosome->reset( motorGeneCount, motorChromosomeRecombinationProbability, motorChromosomeAssymRecomProbability );
            const QVector< MotorGene* >& motorGenes = motorChromosome->genes();
            for(int gI=0; gI<motorGeneCount; ++gI)
            {
                SerializeData motorGeneValueData = motorGeneValuesData[gI].data("Gene");
                int geneIndex = motorGeneValueData.data("Index");
                MotorGene* motorGene = motorGenes[geneIndex];
                deserializeGeneValues( motorGene, motorSettingsGene, motorGeneValueData );
            }
            
            std::cout << "genotype " << gtI << " neuronGeneCount " << genotype->neuronChromosome()->genes().size() << " connectionGeneCount " << genotype->neuralConnectionChromosome()->genes().size() << " sensorCount " << genotype->sensorChromosome()->genes().size() << " motorCount " << genotype->motorChromosome()->genes().size() << "\n";
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneSettings( NeuronGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            SerializeData geneSettingsData = pData.data("ActivityGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* activityGeneValue = pGene->fullGeneValue<float>("activity" );
            activityGeneValue->setMinValue( minValue );
            activityGeneValue->setMaxValue( maxValue );
            activityGeneValue->setMutationProbability( mutationProbability );
            activityGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("MinActivityGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* minActivityGeneValue = pGene->fullGeneValue<float>("minActivity" );
            minActivityGeneValue->setMinValue( minValue );
            minActivityGeneValue->setMaxValue( maxValue );
            minActivityGeneValue->setMutationProbability( mutationProbability );
            minActivityGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("MaxActivityGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* maxActivityGeneValue = pGene->fullGeneValue<float>("maxActivity" );
            maxActivityGeneValue->setMinValue( minValue );
            maxActivityGeneValue->setMaxValue( maxValue );
            maxActivityGeneValue->setMutationProbability( mutationProbability );
            maxActivityGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("GainGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* gainGeneValue = pGene->fullGeneValue<float>("gain" );
            gainGeneValue->setMinValue( minValue );
            gainGeneValue->setMaxValue( maxValue );
            gainGeneValue->setMutationProbability( mutationProbability );
            gainGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("DecayGeneValue");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* decayGeneValue = pGene->fullGeneValue<float>("decay" );
            decayGeneValue->setMinValue( minValue );
            decayGeneValue->setMaxValue( maxValue );
            decayGeneValue->setMutationProbability( mutationProbability );
            decayGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("FireThresholdGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* fireThresholdGeneValue = pGene->fullGeneValue<float>("fireThreshold" );
            fireThresholdGeneValue->setMinValue( minValue );
            fireThresholdGeneValue->setMaxValue( maxValue );
            fireThresholdGeneValue->setMutationProbability( mutationProbability );
            fireThresholdGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("FireDecayGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* fireDecayGeneValue = pGene->fullGeneValue<float>("fireDecay" );
            fireDecayGeneValue->setMinValue( minValue );
            fireDecayGeneValue->setMaxValue( maxValue );
            fireDecayGeneValue->setMutationProbability( mutationProbability );
            fireDecayGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("RefractoryPeriodGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* refractoryPeriodGeneValue = pGene->fullGeneValue<int>("refractoryPeriod" );
            refractoryPeriodGeneValue->setMinValue( minValue );
            refractoryPeriodGeneValue->setMaxValue( maxValue );
            refractoryPeriodGeneValue->setMutationProbability( mutationProbability );
            refractoryPeriodGeneValue->setMutationRange( mutationRange );
        }
        
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
    
}

void
SerializeTools::deserializeGeneSettings( NeuralConnectionGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            SerializeData geneSettingsData = pData.data("Neuron1GeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* neuron1GeneValue = pGene->fullGeneValue<int>("neuron1" );
            neuron1GeneValue->setMinValue( minValue );
            neuron1GeneValue->setMaxValue( maxValue );
            neuron1GeneValue->setMutationProbability( mutationProbability );
            neuron1GeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("Neuron2GeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* neuron2GeneValue = pGene->fullGeneValue<int>("neuron2" );
            neuron2GeneValue->setMinValue( minValue );
            neuron2GeneValue->setMaxValue( maxValue );
            neuron2GeneValue->setMutationProbability( mutationProbability );
            neuron2GeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("ScaleGeneSettings");
            float minValue = geneSettingsData.data("MinValue");
            float maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            float mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<float>* scaleGeneValue = pGene->fullGeneValue<float>("scale" );
            scaleGeneValue->setMinValue( minValue );
            scaleGeneValue->setMaxValue( maxValue );
            scaleGeneValue->setMutationProbability( mutationProbability );
            scaleGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("DelayGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* delayGeneValue = pGene->fullGeneValue<int>("delay" );
            delayGeneValue->setMinValue( minValue );
            delayGeneValue->setMaxValue( maxValue );
            delayGeneValue->setMutationProbability( mutationProbability );
            delayGeneValue->setMutationRange( mutationRange );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneSettings( SensorGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            SerializeData geneSettingsData = pData.data("SensorTypeGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* sensorTypeGeneValue = pGene->fullGeneValue<int>("sensorType" );
            sensorTypeGeneValue->setMinValue( minValue );
            sensorTypeGeneValue->setMaxValue( maxValue );
            sensorTypeGeneValue->setMutationProbability( mutationProbability );
            sensorTypeGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("NeuronGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* neuronGeneValue = pGene->fullGeneValue<int>("neuron" );
            neuronGeneValue->setMinValue( minValue );
            neuronGeneValue->setMaxValue( maxValue );
            neuronGeneValue->setMutationProbability( mutationProbability );
            neuronGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("SegmentGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* segmentGeneValue = pGene->fullGeneValue<int>("segment" );
            segmentGeneValue->setMinValue( minValue );
            segmentGeneValue->setMaxValue( maxValue );
            segmentGeneValue->setMutationProbability( mutationProbability );
            segmentGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("SpringGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* springGeneValue = pGene->fullGeneValue<int>("spring" );
            springGeneValue->setMinValue( minValue );
            springGeneValue->setMaxValue( maxValue );
            springGeneValue->setMutationProbability( mutationProbability );
            springGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("MinValueGeneSettings");
            vis2::Array<float> minValue = geneSettingsData.data("MinValue");
            vis2::Array<float> maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            vis2::Array<float> mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<vis2::Vector3f>* minValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("minValue" );
            minValueGeneValue->setMinValue( vis2::Vector3f( minValue[0], minValue[1], minValue[2] ) );
            minValueGeneValue->setMaxValue( vis2::Vector3f( maxValue[0], maxValue[1], maxValue[2] ) );
            minValueGeneValue->setMutationProbability( mutationProbability );
            minValueGeneValue->setMutationRange( vis2::Vector3f( mutationRange[0], mutationRange[1], mutationRange[2] ) );
        }
        
        {
            SerializeData geneSettingsData = pData.data("MaxValueGeneSettings");
            vis2::Array<float> minValue = geneSettingsData.data("MinValue");
            vis2::Array<float> maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            vis2::Array<float> mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<vis2::Vector3f>* maxValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("maxValue" );
            maxValueGeneValue->setMinValue( vis2::Vector3f( minValue[0], minValue[1], minValue[2] ) );
            maxValueGeneValue->setMaxValue( vis2::Vector3f( maxValue[0], maxValue[1], maxValue[2] ) );
            maxValueGeneValue->setMutationProbability( mutationProbability );
            maxValueGeneValue->setMutationRange( vis2::Vector3f( mutationRange[0], mutationRange[1], mutationRange[2] ) );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneSettings( MotorGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            SerializeData geneSettingsData = pData.data("MotorTypeGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* motorTypeGeneValue = pGene->fullGeneValue<int>("motorType" );
            motorTypeGeneValue->setMinValue( minValue );
            motorTypeGeneValue->setMaxValue( maxValue );
            motorTypeGeneValue->setMutationProbability( mutationProbability );
            motorTypeGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("NeuronGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* neuronGeneValue = pGene->fullGeneValue<int>("neuron" );
            neuronGeneValue->setMinValue( minValue );
            neuronGeneValue->setMaxValue( maxValue );
            neuronGeneValue->setMutationProbability( mutationProbability );
            neuronGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("SegmentGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* segmentGeneValue = pGene->fullGeneValue<int>("segment" );
            segmentGeneValue->setMinValue( minValue );
            segmentGeneValue->setMaxValue( maxValue );
            segmentGeneValue->setMutationProbability( mutationProbability );
            segmentGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("SpringGeneSettings");
            int minValue = geneSettingsData.data("MinValue");
            int maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            int mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<int>* springGeneValue = pGene->fullGeneValue<int>("spring" );
            springGeneValue->setMinValue( minValue );
            springGeneValue->setMaxValue( maxValue );
            springGeneValue->setMutationProbability( mutationProbability );
            springGeneValue->setMutationRange( mutationRange );
        }
        
        {
            SerializeData geneSettingsData = pData.data("MinValueGeneSettings");
            vis2::Array<float> minValue = geneSettingsData.data("MinValue");
            vis2::Array<float> maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            vis2::Array<float> mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<vis2::Vector3f>* minValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("minValue" );
            minValueGeneValue->setMinValue( vis2::Vector3f( minValue[0], minValue[1], minValue[2] ) );
            minValueGeneValue->setMaxValue( vis2::Vector3f( maxValue[0], maxValue[1], maxValue[2] ) );
            minValueGeneValue->setMutationProbability( mutationProbability );
            minValueGeneValue->setMutationRange( vis2::Vector3f( mutationRange[0], mutationRange[1], mutationRange[2] ) );
        }
        
        {
            SerializeData geneSettingsData = pData.data("MaxValueGeneSettings");
            vis2::Array<float> minValue = geneSettingsData.data("MinValue");
            vis2::Array<float> maxValue = geneSettingsData.data("MaxValue");
            float mutationProbability = geneSettingsData.data("MutationProbability");
            vis2::Array<float> mutationRange = geneSettingsData.data("MutationRange");
            
            TypedGeneValue<vis2::Vector3f>* maxValueGeneValue = pGene->fullGeneValue<vis2::Vector3f>("maxValue" );
            maxValueGeneValue->setMinValue( vis2::Vector3f( minValue[0], minValue[1], minValue[2] ) );
            maxValueGeneValue->setMaxValue( vis2::Vector3f( maxValue[0], maxValue[1], maxValue[2] ) );
            maxValueGeneValue->setMutationProbability( mutationProbability );
            maxValueGeneValue->setMutationRange( vis2::Vector3f( mutationRange[0], mutationRange[1], mutationRange[2] ) );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneValues( NeuronGene* pGene, NeuronGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            float value = pData.data("Activity");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("activity" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("activity" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            float value = pData.data("MinActivity");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("minActivity" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("minActivity" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            float value = pData.data("MaxActivity");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("maxActivity" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("maxActivity" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }

        
        {
            float value = pData.data("Gain");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("gain" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("gain" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            float value = pData.data("Decay");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("decay" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("decay" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            float value = pData.data("FireThreshold");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("fireThreshold" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("fireThreshold" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            float value = pData.data("FireDecay");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("fireDecay" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("fireDecay" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("RefractoryPeriod");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("refractoryPeriod" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("refractoryPeriod" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneValues( NeuralConnectionGene* pGene, NeuralConnectionGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            int value = pData.data("Neuron1");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("neuron1" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("neuron1" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Neuron2");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("neuron2" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("neuron2" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            float value = pData.data("Scale");
            TypedGeneValue<float>* geneValue = pGene->fullGeneValue<float>("scale" );
            TypedGeneValue<float>* geneSettings = pSettingsGene->fullGeneValue<float>("scale" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
                
        {
            int value = pData.data("Delay");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("delay" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("delay" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneValues( SensorGene* pGene, SensorGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            int value = pData.data("SensorType");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("sensorType" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("sensorType" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Neuron");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("neuron" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("neuron" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Segment");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("segment" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("segment" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Spring");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("spring" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("spring" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            vis2::Array<float> value = pData.data("MinValue");
            TypedGeneValue< vis2::Vector3f >* geneValue = pGene->fullGeneValue< vis2::Vector3f >("minValue" );
            TypedGeneValue< vis2::Vector3f >* geneSettings = pSettingsGene->fullGeneValue< vis2::Vector3f >("minValue" );
            geneValue->setValue( vis2::Vector3f( value[0], value[1], value[2] ) );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            vis2::Array<float> value = pData.data("MaxValue");
            TypedGeneValue< vis2::Vector3f >* geneValue = pGene->fullGeneValue< vis2::Vector3f >("maxValue" );
            TypedGeneValue< vis2::Vector3f >* geneSettings = pSettingsGene->fullGeneValue< vis2::Vector3f >("maxValue" );
            geneValue->setValue( vis2::Vector3f( value[0], value[1], value[2] ) );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

void
SerializeTools::deserializeGeneValues( MotorGene* pGene, MotorGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        {
            int value = pData.data("MotorType");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("motorType" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("motorType" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Neuron");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("neuron" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("neuron" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Segment");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("segment" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("segment" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            int value = pData.data("Spring");
            TypedGeneValue<int>* geneValue = pGene->fullGeneValue<int>("spring" );
            TypedGeneValue<int>* geneSettings = pSettingsGene->fullGeneValue<int>("spring" );
            geneValue->setValue( value );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            vis2::Array<float> value = pData.data("MinValue");
            TypedGeneValue< vis2::Vector3f >* geneValue = pGene->fullGeneValue< vis2::Vector3f >("minValue" );
            TypedGeneValue< vis2::Vector3f >* geneSettings = pSettingsGene->fullGeneValue< vis2::Vector3f >("minValue" );
            geneValue->setValue( vis2::Vector3f( value[0], value[1], value[2] ) );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
        
        {
            vis2::Array<float> value = pData.data("MaxValue");
            TypedGeneValue< vis2::Vector3f >* geneValue = pGene->fullGeneValue< vis2::Vector3f >("maxValue" );
            TypedGeneValue< vis2::Vector3f >* geneSettings = pSettingsGene->fullGeneValue< vis2::Vector3f >("maxValue" );
            geneValue->setValue( vis2::Vector3f( value[0], value[1], value[2] ) );
            geneValue->setMinValue( geneSettings->minValue() );
            geneValue->setMaxValue( geneSettings->maxValue() );
            geneValue->setMutationProbability( geneSettings->mutationProbability() );
            geneValue->setMutationRange( geneSettings->mutationRange() );
        }
    }
    catch (serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    catch( vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

SerializeData
SerializeTools::serializeSkeletons()
{
    SkeletonRecorder& skeletonRecorder = SkeletonRecorder::get();
    
    SerializeData skeletonRecorderData;
    
    int skeletonCount = 1;
    vis2::Array<SerializeData> skeletonsData(skeletonCount);
    skeletonRecorderData.add("Skeletons", skeletonsData);
    
    for(int sI=0; sI<skeletonCount; ++sI)
    {
        SerializeData skeletonData;
        
        skeletonsData[sI].add("Skeleton", skeletonData);
        
        int skeletonId = skeletonRecorder.skeletonId();
        int trackIndexCount = skeletonRecorder.trackIndexCount();
        
        skeletonData.add("SkeletonId", skeletonId);
        
        vis2::Array<SerializeData> trackDatas(trackIndexCount);
        skeletonData.add("TrackDatas", trackDatas);
        
        for(int tI=0; tI<trackIndexCount; ++tI)
        {
            const SkeletonTrackData& skeletonTrackData = skeletonRecorder.mSkeletonTrackSequence[tI];
            SerializeData trackData;

            trackDatas[tI].add( "TrackData", trackData );
            
            trackData.add("Index", tI);
            trackData.add("Id", skeletonTrackData.mId);
            trackData.add("Valid", skeletonTrackData.mValid);
            trackData.add("Torso", vis2::Array<float>( skeletonTrackData.mTorso.x, skeletonTrackData.mTorso.y, skeletonTrackData.mTorso.z ) );
            trackData.add("Head", vis2::Array<float>( skeletonTrackData.mHead.x, skeletonTrackData.mHead.y, skeletonTrackData.mHead.z ) );
            trackData.add("LeftShoulder", vis2::Array<float>( skeletonTrackData.mLeftShoulder.x, skeletonTrackData.mLeftShoulder.y, skeletonTrackData.mLeftShoulder.z ) );
            trackData.add("RightShoulder", vis2::Array<float>( skeletonTrackData.mRightShoulder.x, skeletonTrackData.mRightShoulder.y, skeletonTrackData.mRightShoulder.z ) );
            trackData.add("LeftElbow", vis2::Array<float>( skeletonTrackData.mLeftElbow.x, skeletonTrackData.mLeftElbow.y, skeletonTrackData.mLeftElbow.z ) );
            trackData.add("RightElbow", vis2::Array<float>( skeletonTrackData.mRightElbow.x, skeletonTrackData.mRightElbow.y, skeletonTrackData.mRightElbow.z ) );
            trackData.add("Neck", vis2::Array<float>( skeletonTrackData.mNeck.x, skeletonTrackData.mNeck.y, skeletonTrackData.mNeck.z ) );
            trackData.add("LeftHand", vis2::Array<float>( skeletonTrackData.mLeftHand.x, skeletonTrackData.mLeftHand.y, skeletonTrackData.mLeftHand.z ) );
            trackData.add("RightHand", vis2::Array<float>( skeletonTrackData.mRightHand.x, skeletonTrackData.mRightHand.y, skeletonTrackData.mRightHand.z ) );
            trackData.add("LeftHip", vis2::Array<float>( skeletonTrackData.mLeftHip.x, skeletonTrackData.mLeftHip.y, skeletonTrackData.mLeftHip.z ) );
            trackData.add("RightHip", vis2::Array<float>( skeletonTrackData.mRightHip.x, skeletonTrackData.mRightHip.y, skeletonTrackData.mRightHip.z ) );
            trackData.add("LeftKnee", vis2::Array<float>( skeletonTrackData.mLeftKnee.x, skeletonTrackData.mLeftKnee.y, skeletonTrackData.mLeftKnee.z ) );
            trackData.add("RightKnee", vis2::Array<float>( skeletonTrackData.mRightKnee.x, skeletonTrackData.mRightKnee.y, skeletonTrackData.mRightKnee.z ) );
            trackData.add("LeftFoot", vis2::Array<float>( skeletonTrackData.mLeftFoot.x, skeletonTrackData.mLeftFoot.y, skeletonTrackData.mLeftFoot.z ) );
            trackData.add("RightFoot", vis2::Array<float>( skeletonTrackData.mRightFoot.x, skeletonTrackData.mRightFoot.y, skeletonTrackData.mRightFoot.z ) );
        }
    }
    
    return skeletonRecorderData;
}

void
SerializeTools::deserializeSkeletons( const SerializeData& pData ) throw (serialize::SerializeException)
{
    SkeletonRecorder& skeletonRecorder = SkeletonRecorder::get();
    
    try
    {
        vis2::Array<SerializeData> skeletonsData = pData.data( "Skeletons" );
        int skeletonCount = skeletonsData.size();

        skeletonCount = 1; // current single skeleton only
        
        for(int sI=0; sI<skeletonCount; ++sI)
        {
            SerializeData skeletonData = skeletonsData[sI].data("Skeleton");
            
            int skeletonId = skeletonData.data("SkeletonId");
            
            vis2::Array<SerializeData> trackDatas = skeletonData.data( "TrackDatas" );
            int trackIndexCount = trackDatas.size();
            
            skeletonRecorder.mSkeletonId = skeletonId;
            skeletonRecorder.mTrackIndexCount = trackIndexCount;
            skeletonRecorder.mSkeletonTrackSequence.setSize(trackIndexCount);
            
            for(int tI=0; tI<trackIndexCount; ++tI)
            {
                SerializeData trackData = trackDatas[tI].data("TrackData");
                
                int trackIndex = trackData.data("Index");
                
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mId = trackData.data("Id");
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mValid = trackData.data("Valid");
                
                vis2::Arrayf torso = trackData.data("Torso");
                vis2::Arrayf head = trackData.data("Head");
                vis2::Arrayf leftShoulder = trackData.data("LeftShoulder");
                vis2::Arrayf rightShoulder = trackData.data("RightShoulder");
                vis2::Arrayf leftElbow = trackData.data("LeftElbow");
                vis2::Arrayf rightElbow = trackData.data("RightElbow");
                vis2::Arrayf neck = trackData.data("Neck");
                vis2::Arrayf leftHand = trackData.data("LeftHand");
                vis2::Arrayf rightHand = trackData.data("RightHand");
                vis2::Arrayf leftHip = trackData.data("LeftHip");
                vis2::Arrayf rightHip = trackData.data("RightHip");
                vis2::Arrayf leftKnee = trackData.data("LeftKnee");
                vis2::Arrayf rightKnee = trackData.data("RightKnee");
                vis2::Arrayf leftFoot = trackData.data("LeftFoot");
                vis2::Arrayf rightFoot = trackData.data("RightFoot");
                
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mTorso = vis2::Vector3f( torso[0], torso[1], torso[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mHead = vis2::Vector3f( head[0], head[1], head[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mLeftShoulder = vis2::Vector3f( leftShoulder[0], leftShoulder[1], leftShoulder[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mRightShoulder = vis2::Vector3f( rightShoulder[0], rightShoulder[1], rightShoulder[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mLeftElbow = vis2::Vector3f( leftElbow[0], leftElbow[1], leftElbow[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mRightElbow = vis2::Vector3f( rightElbow[0], rightElbow[1], rightElbow[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mNeck = vis2::Vector3f( neck[0], neck[1], neck[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mLeftHand = vis2::Vector3f( leftHand[0], leftHand[1], leftHand[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mRightHand = vis2::Vector3f( rightHand[0], rightHand[1], rightHand[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mLeftHip = vis2::Vector3f( leftHip[0], leftHip[1], leftHip[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mRightHip = vis2::Vector3f( rightHip[0], rightHip[1], rightHip[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mLeftKnee = vis2::Vector3f( leftKnee[0], leftKnee[1], leftKnee[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mRightKnee = vis2::Vector3f( rightKnee[0], rightKnee[1], rightKnee[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mLeftFoot = vis2::Vector3f( leftFoot[0], leftFoot[1], leftFoot[2] );
                skeletonRecorder.mSkeletonTrackSequence[trackIndex].mRightFoot = vis2::Vector3f( rightFoot[0], rightFoot[1], rightFoot[2] );
            }
        }
        
        skeletonRecorder.mIsRecording = false;
        skeletonRecorder.mIsActive = true;
        
    }
    catch(serialize::SerializeException& e)
    {
        throw e;
    }
}

NeuronSetting
SerializeTools::createNeuronSetting( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        base::String name = pData.data("Name");
        float activity = pData.data("Activity");
        float minActivity = pData.data("MinActivity");
        float maxActivity = pData.data("MaxActivity");
        float gain = pData.data("Gain");
        float decay = pData.data("Decay");
        float fireThreshold = pData.data("FireThreshold");
        float fireDecay = pData.data("FireDecay");
        int refractoryPeriod = pData.data("RefractoryPeriod");

        NeuronSetting setting;
        setting.mName = name;
        setting.mActivity = activity;
        setting.mMinActivity = minActivity;
        setting.mMaxActivity = maxActivity;
        setting.mFireThreshold = gain;
        setting.mFireDecay = decay;
        setting.mGain = fireThreshold;
        setting.mDecay = fireDecay;
        setting.mRefractoryPeriod = refractoryPeriod;
        
        return setting;
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

NeuralConnectionSetting
SerializeTools::createNeuralConnectionSetting( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        base::String neuron1Name = pData.data("Neuron1");
        base::String neuron2Name = pData.data("Neuron2");
        base::String name = base::String("%1_%2").arg( neuron1Name ).arg( neuron2Name );
        float scale = pData.data("Scale");
        int delay = pData.data("Delay");
        
        NeuralConnectionSetting setting;

        setting.mActivityScale = scale;
        setting.mDelay = delay;
        setting.mNeuron1 = neuron1Name;
        setting.mNeuron2 = neuron2Name;
        
        return setting;
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

DirMotorSetting
SerializeTools::createDirMotorSetting( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        base::String name = pData.data("Name");
        base::String neuronName = pData.data("Neuron");
        base::String bodySegmentName = pData.data("BodySegment");
        int springIndex = pData.data("Spring");
        float minActivity = pData.data("MinActivity");
        float maxActivity = pData.data("MaxActivity");
        vis2::Array<float> minDir = pData.data("MinDirection");
        vis2::Array<float> maxDir = pData.data("MaxDirection");

        
        DirMotorSetting setting;
        
        setting.mName = name;
        setting.mMinNeuralActivity = minActivity;
        setting.mMaxNeuralActivity = maxActivity;
        setting.mMinDir = vis2::Vector3f( minDir[0], minDir[1], minDir[2] );
        setting.mMaxDir = vis2::Vector3f( maxDir[0], minDir[1], minDir[2] );
        
        setting.mNeuron = neuronName;
        setting.mBodySegment = bodySegmentName;
        setting.mSpring = springIndex;
        
        return setting;
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

LengthMotorSetting
SerializeTools::createLengthMotorSetting( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        base::String name = pData.data("Name");
        base::String neuronName = pData.data("Neuron");
        base::String bodySegmentName = pData.data("BodySegment");
        int springIndex = pData.data("Spring");
        float minActivity = pData.data("MinActivity");
        float maxActivity = pData.data("MaxActivity");
        float minLength = pData.data("MinLength");
        float maxLength = pData.data("MaxLength");
        
        
        LengthMotorSetting setting;
        
        setting.mName = name;
        setting.mMinNeuralActivity = minActivity;
        setting.mMaxNeuralActivity = maxActivity;
        setting.mMinLength = minLength;
        setting.mMaxLength = maxLength;
        
        setting.mNeuron = neuronName;
        setting.mBodySegment = bodySegmentName;
        setting.mSpring = springIndex;
        
        return setting;
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

DirSensorSetting
SerializeTools::createDirSensorSetting( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        base::String name = pData.data("Name");
        base::String neuronName = pData.data("Neuron");
        base::String bodySegmentName = pData.data("BodySegment");
        int springIndex = pData.data("Spring");
        vis2::Array<float> minDir = pData.data("MinDirection");
        vis2::Array<float> maxDir = pData.data("MaxDirection");
        
        
        DirSensorSetting setting;
        
        setting.mName = name;
        setting.mMinDir = vis2::Vector3f( minDir[0], minDir[1], minDir[2] );
        setting.mMaxDir = vis2::Vector3f( maxDir[0], minDir[1], minDir[2] );
        
        setting.mNeuron = neuronName;
        setting.mBodySegment = bodySegmentName;
        setting.mSpring = springIndex;
        
        return setting;
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}

LengthSensorSetting
SerializeTools::createLengthSensorSetting( const SerializeData& pData ) throw (serialize::SerializeException)
{
    try
    {
        base::String name = pData.data("Name");
        base::String neuronName = pData.data("Neuron");
        base::String bodySegmentName = pData.data("BodySegment");
        int springIndex = pData.data("Spring");
        float minLength = pData.data("MinLength");
        float maxLength = pData.data("MaxLength");
        
        
        LengthSensorSetting setting;
        
        setting.mName = name;
        setting.mMinLength = minLength;
        setting.mMaxLength = maxLength;
        
        setting.mNeuron = neuronName;
        setting.mBodySegment = bodySegmentName;
        setting.mSpring = springIndex;
        
        return setting;
    }
    catch (serialize::SerializeException& e)
    {
        throw;
    }
}