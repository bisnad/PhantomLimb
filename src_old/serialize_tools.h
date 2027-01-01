/** \file serialize_tools.h
*/

#ifndef _serialize_tools_h_
#define _serialize_tools_h_

#include <iso_data/iso_data_singleton.h>
#include <iso_serialize/iso_serialize_exception.h>
#include <iso_visual2/iso_vis_array.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iostream>
#include <jansson.h>

#include "spring_simulation.h"
#include "simulation_settings.h"

namespace iso
{

class Neuron;
class NeuralConnection;
class BodyNode;
class BodySegment;
class MotorNeuron;
class SensorNeuron;
class NeuronGene;
class NeuralConnectionGene;
class MotorGene;
class SensorGene;
    
#pragma mark CreatureData definition
    
class CreatureData
{
public:
    friend class SerializeTools;
    
    CreatureData( const base::String& pSegmentName );
    ~CreatureData();
    
protected:
    void gatherCreatureData( const BodySegment* pStartSegment );
    void gatherSegments( const BodyNode* pNode );
    void gatherSprings();
    void gatherMotorNeurons();
    void gatherSensorNeurons();
    void gatherNeurons();
    void gatherNeurons( const Neuron* pNeuron );
    
    QVector<const BodyNode*> mBodyNodes;
    QVector<const BodySegment*> mBodySegments;
    QVector<const DirSpring3D*> mSprings;
    QVector<const MassPoint3D*> mMassPoints;
    QVector<const MotorNeuron*> mMotorNeurons;
    QVector<const SensorNeuron*> mSensorNeurons;
    QVector<const Neuron*> mNeurons;
    QVector<const NeuralConnection*> mNeuralConnections;
};
    
#pragma mark SerializeData definition
    
class SerializeData
{
public:
    friend class SerializeTools;
    
    SerializeData();
    
    SerializeData( const base::String& pName );
    SerializeData( const base::String& pName, bool pData );
    SerializeData( const base::String& pName, int pData );
    SerializeData( const base::String& pName, float pData );
    SerializeData( const base::String& pName, const base::String& pData );
    SerializeData( const base::String& pName, const vis2::Array<SerializeData>& pData );
    
    SerializeData( json_t *pData );
    SerializeData( const SerializeData& pData );
    ~SerializeData();
    
    const SerializeData& operator= ( const SerializeData& pData );
    
    bool hasData(const base::String& pDataName );
    
    SerializeData data( const base::String& pDataName ) const throw (serialize::SerializeException);
    
    operator vis2::Array< SerializeData >() const throw (serialize::SerializeException);
    operator bool() const throw (serialize::SerializeException);
    operator int() const throw (serialize::SerializeException);
    operator float() const throw (serialize::SerializeException);
    operator base::String() const throw (serialize::SerializeException);
    operator vis2::Array<int>() const throw (serialize::SerializeException);
    operator vis2::Array<float>() const throw (serialize::SerializeException);
    operator vis2::Array< base::String >() const throw (serialize::SerializeException);
    
    void add( const base::String& pName, const SerializeData& pData );
    void add( const base::String& pName, bool pData );
    void add( const base::String& pName, int pData );
    void add( const base::String& pName, float pData );
    void add( const base::String& pName, const base::String& pData );
    void add( const base::String& pName, const vis2::Array<bool>& pData );
    void add( const base::String& pName, const vis2::Array<int>& pData );
    void add( const base::String& pName, const vis2::Array<float>& pData );
    void add( const base::String& pName, const vis2::Array<base::String>& pData );
    void add( const base::String& pName, const vis2::Array<SerializeData>& pData );
    
    
//protected:
    json_t *mData;
    base::String mName;
};
    
#pragma mark SerializeTools definition

class SerializeTools : public data::Singleton<SerializeTools>
{
public:
    void restoreSimulation( const base::String& pFileName ) throw (serialize::SerializeException);
    void restoreCreature( const base::String& pFileName, const base::String& pCreatureName, const vis2::Vector3f& pCreaturePosition, const vis2::Vector3f& pCreatureDirection, float pCreatureScale ) throw (serialize::SerializeException);
    void restoreVisualization( const base::String& pFileName ) throw (serialize::SerializeException);
    void restoreSkeletons( const base::String& pFileName ) throw (serialize::SerializeException);
    
    void saveSimulation( const base::String& pFileName ) throw (serialize::SerializeException);
    void saveCreature( const base::String& pSegmentName, const base::String& pFileName );
    void saveSkeletons( const base::String& pFileName ) throw (serialize::SerializeException);
    
    void save( const SerializeData& pData, const base::String& pFileName ) throw (serialize::SerializeException);
    SerializeData restore( const base::String& pFileName ) throw (serialize::SerializeException);
    
    SerializeData serializeSimulation();
    void deserializeSimulation( const SerializeData& pData ) throw (serialize::SerializeException);
    
    SerializeData serializeCreature( const base::String& pSegmentName );
    void deserializeCreature( const base::String& pCreatureName, const vis2::Vector3f& pPosition, const vis2::Vector3f& pDirection, float pScale, const SerializeData& pData ) throw (serialize::SerializeException);
    
    
    SerializeData serializeVisualization();
    void deserializeVisualization( const SerializeData& pData ) throw (serialize::SerializeException);
    
    SerializeData serializeEvolution();
    SerializeData serializeGeneSettings( NeuronGene* pGene );
    SerializeData serializeGeneSettings( NeuralConnectionGene* pGene );
    SerializeData serializeGeneSettings( SensorGene* pGene );
    SerializeData serializeGeneSettings( MotorGene* pGene );
    SerializeData serializeGeneValues( int pGeneIndex, NeuronGene* pGene );
    SerializeData serializeGeneValues( int pGeneIndex, NeuralConnectionGene* pGene );
    SerializeData serializeGeneValues( int pGeneIndex, SensorGene* pGene );
    SerializeData serializeGeneValues( int pGeneIndex, MotorGene* pGene );
    
    void deserializeEvolution( const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneSettings( NeuronGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneSettings( NeuralConnectionGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneSettings( SensorGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneSettings( MotorGene* pGene, const SerializeData& pData ) throw (serialize::SerializeException);
    
    void deserializeGeneValues( NeuronGene* pGene, NeuronGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneValues( NeuralConnectionGene* pGene, NeuralConnectionGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneValues( SensorGene* pGene, SensorGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException);
    void deserializeGeneValues( MotorGene* pGene, MotorGene* pSettingsGene, const SerializeData& pData ) throw (serialize::SerializeException);
    
    SerializeData serializeSkeletons();
    void deserializeSkeletons( const SerializeData& pData ) throw (serialize::SerializeException);
    
    NeuronSetting createNeuronSetting( const SerializeData& pData ) throw (serialize::SerializeException);
    NeuralConnectionSetting createNeuralConnectionSetting( const SerializeData& pData ) throw (serialize::SerializeException);
    DirMotorSetting createDirMotorSetting( const SerializeData& pData ) throw (serialize::SerializeException);
    LengthMotorSetting createLengthMotorSetting( const SerializeData& pData ) throw (serialize::SerializeException);
    DirSensorSetting createDirSensorSetting( const SerializeData& pData ) throw (serialize::SerializeException);
    LengthSensorSetting createLengthSensorSetting( const SerializeData& pData ) throw (serialize::SerializeException);
    
protected:
    
    
};
    
};


#endif