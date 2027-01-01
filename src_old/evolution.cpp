/** \file evolution.cpp
*/

#include "evolution.h"
#include "spring_simulation.h"
#include "body_simulation.h"
#include "save_creature_event.h"
#include "serialize_tools.h"
#include "skeleton_recorder.h"
#include "skeleton.h"
#include "memory_leak_checker.h"

using namespace iso;

#pragma mark GeneValue implementation

GeneValue::GeneValue()
{}

GeneValue::~GeneValue()
{}
    
void
GeneValue::mutate()
{}

void
GeneValue::randomize()
{}

#pragma mark TypedGeneValue implementation

template<>
void
TypedGeneValue< int >::mutate()
{
    vis2::Math& math = vis2::Math::get();
    float randValue;
    
    randValue = math.random( 0.0, 1.0 );
    
    if( randValue >= mMutationProbability ) return;
    
    int valueChange;
    int mutationRange;
    
    //std::cout << "value " << mValue << " min " << mMinValue << " max " << mMaxValue << " range " << mMutationRange << "\n";
    
    float mutationDirection;
    if( mValue == mMinValue ) mutationDirection = 1.0;
    else if( mValue == mMaxValue ) mutationDirection = -1.0;
    else mutationDirection = math.random( -1.0, 1.0 );

    if( mutationDirection < 0.0 )
    {
        mutationRange = mValue - mMinValue;
        if( mutationRange > mMutationRange ) mutationRange = mMutationRange;
        valueChange = math.random<int>( -mutationRange - 1, -1 );
        
        //std::cout << "negDir range2 " << mutationRange << " change " << valueChange << "\n";
    }
    else if( mutationDirection > 0.0 )
    {
        mutationRange = mMaxValue - mValue;
        if( mutationRange > mMutationRange ) mutationRange = mMutationRange;
        valueChange = math.random<int>( 1, mutationRange + 1 );
        
        //std::cout << "posDir range2 " << mutationRange << " change " << valueChange << "\n";
    }
    
    //std::cout << "from value " << mValue;
    
    mValue += valueChange;
    
    if( mValue < mMinValue ) mValue = mMinValue;
    else if( mValue > mMaxValue ) mValue = mMaxValue;
    
    //std::cout << " to " << mValue << "\n";
}

template<>
void
TypedGeneValue< vis2::Vector3f >::mutate()
{
    vis2::Math& math = vis2::Math::get();
    float randValue;
    
    randValue = math.random( 0.0, 1.0 );
    
    if( randValue >= mMutationProbability ) return;
    
    vis2::Vector3f valueChange;
    vis2::Vector3f mutationRange;
    float mutationDirection;
    
    //std::cout << "value " << mValue << " min " << mMinValue << " max " << mMaxValue << " range " << mMutationRange << "\n";
    
    for(int d=0; d<3; ++d)
    {
        if( mValue.m[d] == mMinValue.m[d] ) mutationDirection = 1.0;
        else if( mValue.m[d] == mMaxValue.m[d] ) mutationDirection = -1.0;
        else mutationDirection = math.random( -1.0, 1.0 );
        
        if( mutationDirection < 0.0 )
        {
            mutationRange.m[d] = mValue.m[d] - mMinValue.m[d];
            if( mutationRange.m[d] > mMutationRange.m[d] ) mutationRange.m[d] = mMutationRange.m[d];
            valueChange.m[d] = math.random<float>( -mutationRange.m[d], 0.0 );
            
            //std::cout << "negDir range2 " << mutationRange.m[d] << " change " << valueChange.m[d] << "\n";
        }
        else if( mutationDirection > 0.0 )
        {
            mutationRange.m[d] = mMaxValue.m[d] - mValue.m[d];
            if( mutationRange.m[d] > mMutationRange.m[d] ) mutationRange.m[d] = mMutationRange.m[d];
            valueChange.m[d] = math.random<float>( 0.0, mutationRange.m[d] );
            
            //std::cout << "posDir range2 " << mutationRange.m[d] << " change " << valueChange.m[d] << "\n";
        }
    }
    
    //std::cout << "from value " << mValue;
    
    mValue += valueChange;
    
    for(int d=0; d<3; ++d)
    {
        if( mValue.m[d] < mMinValue.m[d] ) mValue.m[d] = mMinValue.m[d];
        else if( mValue.m[d] > mMaxValue.m[d] ) mValue.m[d] = mMaxValue.m[d];
    }
    
    //std::cout << " to " << mValue << "\n";
}

template<> void
TypedGeneValue< vis2::Vector3f >::randomize()
{
    vis2::Math& math = vis2::Math::get();
    
    for(int d=0; d<3; ++d)
    {
        mValue.m[d] = math.random<float>( mMinValue.m[d], mMaxValue.m[d] );
    }
}

#pragma mark Gene implementation

Gene::Gene()
{}

Gene::Gene( const Gene& pGene )
{
    QHashIterator<base::String, GeneValue*> geneIter(pGene.mGeneValues);
    while (geneIter.hasNext())
    {
        geneIter.next();
        mGeneValues.insert( geneIter.key(), geneIter.value()->copy() );
    }
}

Gene::~Gene()
{
    QHashIterator<base::String, GeneValue*> geneIter(mGeneValues);
    while (geneIter.hasNext())
    {
        geneIter.next();
        GeneValue* geneValue = geneIter.value();
        delete geneValue;
    }
    
    mGeneValues.clear();
}

void
Gene::mutate()
{
    QHashIterator<base::String, GeneValue*> geneIter(mGeneValues);
    while (geneIter.hasNext())
    {
        geneIter.next();
        
        //std::cout << "GeneValue " << geneIter.key().toStdString() << " mutate\n";
        
        geneIter.value()->mutate();
    }
}

void
Gene::randomize()
{
    QHashIterator<base::String, GeneValue*> geneIter(mGeneValues);
    while (geneIter.hasNext())
    {
        geneIter.next();
        
        //std::cout << "GeneValue " << geneIter.key().toStdString() << " mutate\n";
        
        geneIter.value()->randomize();
    }
}

Gene::operator base::String() const
{
    base::String returnString;
    
    QHashIterator<base::String, GeneValue*> geneIter(mGeneValues);
    while (geneIter.hasNext())
    {
        geneIter.next();
        
        returnString.append( base::String("%1 : %2\n").arg( geneIter.key() ).arg( base::String( *( geneIter.value() ) ) ) );
    }
    
    return returnString;
}

#pragma mark NeuronGene implementation

NeuronGene::NeuronGene()
{
    mGeneValues.insert( "activity", new TypedGeneValue<float>( 0.0, 0.0, 1.0, 0.05, 0.2 ) );
    mGeneValues.insert( "minActivity", new TypedGeneValue<float>( 0.0, 0.0, 1.0, 0.05, 0.2 ) );
    mGeneValues.insert( "maxActivity", new TypedGeneValue<float>( 1.0, 0.0, 1.0, 0.05, 0.2 ) );
    mGeneValues.insert( "gain", new TypedGeneValue<float>( 0.0, 0.1, 0.05, 0.2 ) );
    mGeneValues.insert( "decay", new TypedGeneValue<float>( 0.0, 0.0, 1.0, 0.05, 0.2 ) );
    mGeneValues.insert( "fireThreshold", new TypedGeneValue<float>( 0.0, 1.0, 0.05, 0.2 ) );
    mGeneValues.insert( "fireDecay", new TypedGeneValue<float>( 0.0, 1.0, 0.05, 0.2 ) );
    mGeneValues.insert( "refractoryPeriod", new TypedGeneValue<int>( 0, 0, 10, 0.05, 1 ) );
}

NeuronGene::NeuronGene( const Neuron& pNeuron )
{
    mGeneValues.insert( "activity", new TypedGeneValue<float>( pNeuron.activity(), pNeuron.activity(), pNeuron.activity(), 0.0, 0.0 ) );
    mGeneValues.insert( "minActivity", new TypedGeneValue<float>( pNeuron.minActivity(), pNeuron.minActivity(), pNeuron.minActivity(), 0.0, 0.0 ) );
    mGeneValues.insert( "maxActivity", new TypedGeneValue<float>( pNeuron.maxActivity(), pNeuron.maxActivity(), pNeuron.maxActivity(), 0.0, 0.0 ) );
    mGeneValues.insert( "gain", new TypedGeneValue<float>( pNeuron.gain(), pNeuron.gain(), pNeuron.gain(), 0.0, 0.0 ) );
    mGeneValues.insert( "decay", new TypedGeneValue<float>( pNeuron.decay(), pNeuron.decay(), pNeuron.decay(), 0.0, 0.0 ) );
    mGeneValues.insert( "fireThreshold", new TypedGeneValue<float>( pNeuron.fireThreshold(), pNeuron.fireThreshold(), pNeuron.fireThreshold(), 0.0, 0.0 ) );
    mGeneValues.insert( "fireDecay", new TypedGeneValue<float>( pNeuron.fireDecay(), pNeuron.fireDecay(), pNeuron.fireDecay(), 0.0, 0.0 ) );
    mGeneValues.insert( "refractoryPeriod", new TypedGeneValue<int>( pNeuron.refractoryPeriod(), pNeuron.refractoryPeriod(), pNeuron.refractoryPeriod(), 0.0, 0 ) );
}

NeuronGene::NeuronGene( const NeuronGene& pGene )
: Gene( pGene )
{}

NeuronGene::~NeuronGene()
{}

#pragma mark NeuralConnectionGene implementation

int NeuralConnectionGene::sMaxNeuronIndex = 10;
int NeuralConnectionGene::sMaxNeuronDelay = 10000;

NeuralConnectionGene::NeuralConnectionGene()
{
    mGeneValues.insert( "neuron1", new TypedGeneValue<int>( -1, 25, 0.05, 10 ) );
    mGeneValues.insert( "neuron2", new TypedGeneValue<int>( -1, 10, 0.05, 10 ) );
    mGeneValues.insert( "scale", new TypedGeneValue<float>( 0.0, -2.0, 2.0, 0.05, 0.4 ) );
    mGeneValues.insert( "delay", new TypedGeneValue<int>( 0, 0, 10, 0.05, 1 ) );
}

NeuralConnectionGene::NeuralConnectionGene( const NeuralConnection& pNeuralConnection )
{
    const QVector< Neuron* >& neurons = NeuralSimulation::get().neurons();
    int neuron1Index = neurons.indexOf( const_cast<Neuron*>( pNeuralConnection.neuron1() ) );
    int neuron2Index = neurons.indexOf( const_cast<Neuron*>( pNeuralConnection.neuron2() ) );
    
    mGeneValues.insert( "neuron1", new TypedGeneValue<int>( neuron1Index, neuron1Index, neuron1Index, 0.0, 0 ) );
    mGeneValues.insert( "neuron2", new TypedGeneValue<int>( neuron2Index, neuron2Index, neuron2Index, 0.0, 0 ) );
    mGeneValues.insert( "scale", new TypedGeneValue<float>( pNeuralConnection.scale(), pNeuralConnection.scale(), pNeuralConnection.scale(), 0.0, 0.0 ) );
    mGeneValues.insert( "delay", new TypedGeneValue<int>( pNeuralConnection.delay(), pNeuralConnection.delay(), pNeuralConnection.delay(), 0.0, 0 ) );
}

NeuralConnectionGene::NeuralConnectionGene( const NeuralConnectionGene& pGene )
: Gene( pGene )
{}

NeuralConnectionGene::~NeuralConnectionGene()
{}

void
NeuralConnectionGene::changeNeuron1Range( int pNeuronCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron1"] )->setMaxValue(pNeuronCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron1"] )->setMutationRange(pNeuronCount);
}

void
NeuralConnectionGene::changeNeuron2Range( int pNeuronCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron2"] )->setMaxValue(pNeuronCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron2"] )->setMutationRange(pNeuronCount);
}

#pragma mark SensorGene implementation

SensorGene::SensorGene()
{
    mGeneValues.insert( "sensorType", new TypedGeneValue<int>( 0, 1, 0.05, 1 ) );
    mGeneValues.insert( "neuron", new TypedGeneValue<int>( -1, 10, 0.05, 10 ) );
    mGeneValues.insert( "segment", new TypedGeneValue<int>( -1, 5, 0.05, 1 ) );
    mGeneValues.insert( "spring", new TypedGeneValue<int>( -1, 2, 0.05, 1 ) );
    mGeneValues.insert( "minValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( -1.0, -1.0, 0.0 ), vis2::Vector3f( 1.0, 1.0, 0.0 ), 0.05, vis2::Vector3f( 0.1, 0.1, 0.0 ) ) );
    mGeneValues.insert( "maxValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( -1.0, -1.0, 0.0 ), vis2::Vector3f( 1.0, 1.0, 0.0 ), 0.05, vis2::Vector3f( 0.1, 0.1, 0.0 ) ) );
}

SensorGene::SensorGene( const SensorNeuron& pSensor )
{
    const QVector< Neuron* >& neurons = NeuralSimulation::get().neurons();
    int neuronIndex = neurons.indexOf( const_cast<Neuron*>( pSensor.neuron() ) );
    
    const QVector< BodySegment* >& segments = BodySimulation::get().bodySegments();
    int segmentIndex = segments.indexOf( const_cast<BodySegment*>( pSensor.segment() ) );
    
    const QVector< DirSpring3D* >& springs = SpringSimulation3D::get().dirSprings();
    int springIndex = springs.indexOf( const_cast<DirSpring3D*>( pSensor.spring() ) );
    
    const LengthSensor* lengthSensor = dynamic_cast<const LengthSensor*>( &pSensor );
    const DirSensor* dirSensor = dynamic_cast<const DirSensor*>( &pSensor );
    
    if( lengthSensor != NULL )
    {
        mGeneValues.insert( "sensorType", new TypedGeneValue<int>( 0, 0, 0, 0.0, 0 ) );
        mGeneValues.insert( "neuron", new TypedGeneValue<int>( neuronIndex, neuronIndex, neuronIndex, 0.0, 0 ) );
        mGeneValues.insert( "segment", new TypedGeneValue<int>( segmentIndex, segmentIndex, segmentIndex, 0.0, 0 ) );
        mGeneValues.insert( "spring", new TypedGeneValue<int>( springIndex, springIndex, springIndex, 0.0, 0 ) );
        mGeneValues.insert( "minValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( lengthSensor->minLength(), 0.0, 0.0 ), vis2::Vector3f( lengthSensor->minLength(), 0.0, 0.0 ), vis2::Vector3f( lengthSensor->minLength(), 0.0, 0.0 ), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
        mGeneValues.insert( "maxValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( lengthSensor->maxLength(), 0.0, 0.0 ), vis2::Vector3f( lengthSensor->maxLength(), 0.0, 0.0 ), vis2::Vector3f( lengthSensor->maxLength(), 0.0, 0.0 ), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
        
    }
    else if( dirSensor != NULL )
    {
        mGeneValues.insert( "sensorType", new TypedGeneValue<int>( 1, 1, 1, 0.0, 0 ) );
        mGeneValues.insert( "neuron", new TypedGeneValue<int>( neuronIndex, neuronIndex, neuronIndex, 0.0, 0 ) );
        mGeneValues.insert( "segment", new TypedGeneValue<int>( segmentIndex, segmentIndex, segmentIndex, 0.0, 0 ) );
        mGeneValues.insert( "spring", new TypedGeneValue<int>( springIndex, springIndex, springIndex, 0.0, 0 ) );
        mGeneValues.insert( "minValue", new TypedGeneValue< vis2::Vector3f >( dirSensor->minDirection(), dirSensor->minDirection(), dirSensor->minDirection(), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
        mGeneValues.insert( "maxValue", new TypedGeneValue< vis2::Vector3f >( dirSensor->maxDirection(), dirSensor->maxDirection(), dirSensor->maxDirection(), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
    }
}

SensorGene::SensorGene( const SensorGene& pGene )
: Gene( pGene )
{}


SensorGene::~SensorGene()
{}

void
SensorGene::changeNeuronRange( int pNeuronCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron"] )->setMaxValue(pNeuronCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron"] )->setMutationRange(pNeuronCount);
}

void
SensorGene::changeSegmentRange( int pSegmentCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["segment"] )->setMaxValue(pSegmentCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["segment"] )->setMutationRange(pSegmentCount);
}

void
SensorGene::changeSpringRange( int pSpringCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["spring"] )->setMaxValue(pSpringCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["spring"] )->setMutationRange(pSpringCount);
}

#pragma mark MotorGene implementation

MotorGene::MotorGene()
{
    //mGeneValues.insert( "motorType", new TypedGeneValue<int>( 0, 1, 0.03, 1 ) );
    mGeneValues.insert( "motorType", new TypedGeneValue<int>( 1, 1, 0.05, 1 ) );
    mGeneValues.insert( "neuron", new TypedGeneValue<int>( -1, 25, 0.05, 10 ) );
    mGeneValues.insert( "segment", new TypedGeneValue<int>( -1, 5, 0.05, 1 ) );
    mGeneValues.insert( "spring", new TypedGeneValue<int>( -1, 2, 0.05, 1 ) );
    mGeneValues.insert( "minValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( -1.0, -1.0, 0.0 ), vis2::Vector3f( 1.0, 1.0, 0.0 ), 0.05, vis2::Vector3f( 0.1, 0.1, 0.0 ) ) );
    mGeneValues.insert( "maxValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( -1.0, -1.0, 0.0 ), vis2::Vector3f( 1.0, 1.0, 0.0 ), 0.05, vis2::Vector3f( 0.1, 0.1, 0.0 ) ) );
}

MotorGene::MotorGene( const MotorNeuron& pMotor )
{
    const QVector< Neuron* >& neurons = NeuralSimulation::get().neurons();
    int neuronIndex = neurons.indexOf( const_cast<Neuron*>( pMotor.neuron() ) );
    
    const QVector< BodySegment* >& segments = BodySimulation::get().bodySegments();
    int segmentIndex = segments.indexOf( const_cast<BodySegment*>( pMotor.segment() ) );
    
    const QVector< DirSpring3D* >& springs = SpringSimulation3D::get().dirSprings();
    int springIndex = springs.indexOf( const_cast<DirSpring3D*>( pMotor.spring() ) );
    
    const LengthMotor* lengthMotor = dynamic_cast<const LengthMotor*>( &pMotor );
    const DirMotor* dirMotor = dynamic_cast<const DirMotor*>( &pMotor );
    
    if( lengthMotor != NULL )
    {
        mGeneValues.insert( "motorType", new TypedGeneValue<int>( 0, 0, 0, 0.0, 0 ) );
        mGeneValues.insert( "neuron", new TypedGeneValue<int>( neuronIndex, neuronIndex, neuronIndex, 0.0, 0 ) );
        mGeneValues.insert( "segment", new TypedGeneValue<int>( segmentIndex, segmentIndex, segmentIndex, 0.0, 0 ) );
        mGeneValues.insert( "spring", new TypedGeneValue<int>( springIndex, springIndex, springIndex, 0.0, 0 ) );
        mGeneValues.insert( "minValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( lengthMotor->minLength(), 0.0, 0.0 ), vis2::Vector3f( lengthMotor->minLength(), 0.0, 0.0 ), vis2::Vector3f( lengthMotor->minLength(), 0.0, 0.0 ), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
        mGeneValues.insert( "maxValue", new TypedGeneValue< vis2::Vector3f >( vis2::Vector3f( lengthMotor->maxLength(), 0.0, 0.0 ), vis2::Vector3f( lengthMotor->maxLength(), 0.0, 0.0 ), vis2::Vector3f( lengthMotor->maxLength(), 0.0, 0.0 ), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
        
    }
    else if( dirMotor != NULL )
    {
        mGeneValues.insert( "motorType", new TypedGeneValue<int>( 1, 1, 1, 0.0, 0 ) );
        mGeneValues.insert( "neuron", new TypedGeneValue<int>( neuronIndex, neuronIndex, neuronIndex, 0.0, 0 ) );
        mGeneValues.insert( "segment", new TypedGeneValue<int>( segmentIndex, segmentIndex, segmentIndex, 0.0, 0 ) );
        mGeneValues.insert( "spring", new TypedGeneValue<int>( springIndex, springIndex, springIndex, 0.0, 0 ) );
        mGeneValues.insert( "minValue", new TypedGeneValue< vis2::Vector3f >( dirMotor->minDirection(), dirMotor->minDirection(), dirMotor->minDirection(), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
        mGeneValues.insert( "maxValue", new TypedGeneValue< vis2::Vector3f >( dirMotor->maxDirection(), dirMotor->maxDirection(), dirMotor->maxDirection(), 0.0, vis2::Vector3f( 0.0, 0.0, 0.0 ) ) );
    }
}

MotorGene::MotorGene( const MotorGene& pGene )
: Gene( pGene )
{}


MotorGene::~MotorGene()
{}

void
MotorGene::changeNeuronRange( int pNeuronCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron"] )->setMaxValue(pNeuronCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["neuron"] )->setMutationRange(pNeuronCount);
}

void
MotorGene::changeSegmentRange( int pSegmentCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["segment"] )->setMaxValue(pSegmentCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["segment"] )->setMutationRange(pSegmentCount);
}

void
MotorGene::changeSpringRange( int pSpringCount )
{
    static_cast< TypedGeneValue<int>* >( mGeneValues["spring"] )->setMaxValue(pSpringCount);
    static_cast< TypedGeneValue<int>* >( mGeneValues["spring"] )->setMutationRange(pSpringCount);
}

#pragma mark Genotype implementation

Genotype::Genotype()
{
    int totalSpringCount = 0;
    const QVector< BodySegment* >& segments = BodySimulation::get().bodySegments();
    int segmentCount = segments.size();
    for(int bsI=0; bsI<segmentCount; ++bsI)
    {
        totalSpringCount += segments[bsI]->springs().size();
    }
    
    mNeuronChromosome = new Chromosome< NeuronGene >( totalSpringCount * 2, 0.6, 0.1 );
    mNeuralConnectionChromosome = new Chromosome< NeuralConnectionGene >( totalSpringCount * 4, 0.6, 0.1 );
    mSensorChromosome = new Chromosome< SensorGene >( totalSpringCount, 0.6, 0.1 );
    mMotorChromosome = new Chromosome< MotorGene >( totalSpringCount, 0.6, 0.1 );
}

Genotype::Genotype( const QVector< Neuron* >& pNeurons, const QVector< NeuralConnection* >& pNeuralConnections, const QVector< SensorNeuron* >& pSensors, const QVector< MotorNeuron* >& pMotors  )
{
    mNeuronChromosome = new Chromosome< NeuronGene >( 0, 0.6, 0.0 );
    
    int neuronCount = pNeurons.size();
    for(int nI=0; nI<neuronCount; ++nI)
    {
        Neuron* neuron = pNeurons[nI];
        mNeuronChromosome->addGene( NeuronGene( *neuron ) );
    }
    
    mNeuralConnectionChromosome = new Chromosome< NeuralConnectionGene >( 0, 0.6, 0.0 );
    
    int neuralConnectionCount = pNeuralConnections.size();
    for(int nI=0; nI<neuralConnectionCount; ++nI)
    {
        NeuralConnection* neuralConnection = pNeuralConnections[nI];
        mNeuralConnectionChromosome->addGene( NeuralConnectionGene( *neuralConnection ) );
    }
    
    mSensorChromosome = new Chromosome< SensorGene >( 0, 0.6, 0.0 );

    int sensorCount = pSensors.size();
    for(int sI=0; sI<sensorCount; ++sI)
    {
        SensorNeuron* sensor = pSensors[sI];
        mSensorChromosome->addGene( SensorGene( *sensor ) );
    }
    
    mMotorChromosome = new Chromosome< MotorGene >( 0, 0.6, 0.0 );
    
    int motorCount = pMotors.size();
    for(int mI=0; mI<motorCount; ++mI)
    {
        MotorNeuron* motor = pMotors[mI];
        mMotorChromosome->addGene( MotorGene( *motor ) );
    }
}

Genotype::Genotype( const Genotype& pGenotype )
{
    mNeuronChromosome = new Chromosome< NeuronGene >( *( pGenotype.mNeuronChromosome ) );
    mNeuralConnectionChromosome = new Chromosome< NeuralConnectionGene >( *( pGenotype.mNeuralConnectionChromosome ) );
    mSensorChromosome = new Chromosome< SensorGene >( *( pGenotype.mSensorChromosome ) );
    mMotorChromosome = new Chromosome< MotorGene >( *( pGenotype.mMotorChromosome ) );
}

Genotype::~Genotype()
{
    delete mNeuronChromosome;
    delete mNeuralConnectionChromosome;
    delete mSensorChromosome;
    delete mMotorChromosome;
}

Chromosome< NeuronGene >*
Genotype::neuronChromosome()
{
    return mNeuronChromosome;
}

Chromosome< NeuralConnectionGene >*
Genotype::neuralConnectionChromosome()
{
    return mNeuralConnectionChromosome;
}

Chromosome< SensorGene >*
Genotype::sensorChromosome()
{
    return mSensorChromosome;
}

Chromosome< MotorGene >*
Genotype::motorChromosome()
{
    return mMotorChromosome;
}

void
Genotype::recombine( const Genotype& pParent2Genotype, Genotype& pChildGenotype )
{
//    std::cout << "Genotype recombine begin\n";
//    
//    std::cout << "parent1 geneCounts neuron " << mNeuronChromosome->genes().size() << " connections " << mNeuralConnectionChromosome->genes().size() << " sensors " << mSensorChromosome->genes().size() << " motors " << mMotorChromosome->genes().size() << "\n";
//    std::cout << "parent2 geneCounts neuron " << pParent2Genotype.mNeuronChromosome->genes().size() << " connections " << pParent2Genotype.mNeuralConnectionChromosome->genes().size() << " sensors " << pParent2Genotype.mSensorChromosome->genes().size() << " motors " << pParent2Genotype.mMotorChromosome->genes().size() << "\n";
//    
//    std::cout << "Chromosome: parent1 " << mNeuronChromosome << " parent2 " << pParent2Genotype.mNeuronChromosome << " child " << pChildGenotype.mNeuronChromosome << "\n";
//    
    mNeuronChromosome->recombine( *(pParent2Genotype.mNeuronChromosome), *(pChildGenotype.mNeuronChromosome) );
    mNeuralConnectionChromosome->recombine( *(pParent2Genotype.mNeuralConnectionChromosome), *(pChildGenotype.mNeuralConnectionChromosome) );    
    mSensorChromosome->recombine( *(pParent2Genotype.mSensorChromosome), *(pChildGenotype.mSensorChromosome) );
    mMotorChromosome->recombine( *(pParent2Genotype.mMotorChromosome), *(pChildGenotype.mMotorChromosome) );
//
//    std::cout << "child geneCounts neuron " << pChildGenotype.mNeuronChromosome->genes().size() << " connections " << pChildGenotype.mNeuralConnectionChromosome->genes().size() << " sensors " << pChildGenotype.mSensorChromosome->genes().size() << " motors " << pChildGenotype.mMotorChromosome->genes().size() << "\n";
//
//    std::cout << "Genotype recombine end\n";
};

void
Genotype::mutate()
{
    mNeuronChromosome->mutate();
    mNeuralConnectionChromosome->mutate();
    mSensorChromosome->mutate();
    mMotorChromosome->mutate();
}

void
Genotype::randomize()
{
    mNeuronChromosome->randomize();
    mNeuralConnectionChromosome->randomize();
    mSensorChromosome->randomize();
    mMotorChromosome->randomize();
}

void
Genotype::clear()
{
    mNeuronChromosome->clear();
    mNeuralConnectionChromosome->clear();
    mSensorChromosome->clear();
    mMotorChromosome->clear();
}

Genotype::operator base::String() const
{
    base::String returnString;
    
    returnString.append( base::String("NeuronChromosome %1").arg( *mNeuronChromosome ) );
    returnString.append( base::String("NeuralConnectionChromosome %1").arg( *mNeuralConnectionChromosome ) );
    returnString.append( base::String("SensorChromosome %1").arg( *mSensorChromosome ) );
    returnString.append( base::String("MotorChromosome %1").arg( *mMotorChromosome ) );
    
    return returnString;
}

#pragma mark MotorExclusion implementation

MotorExclusion::MotorExclusion()
: mMotorType( -1 )
, mSegmentIndex( 1 )
, mSpringIndex( 1 )
{}

MotorExclusion::MotorExclusion( int pMotorType, int pSegmentIndex, int pSpringIndex )
: mMotorType( pMotorType )
, mSegmentIndex( 1 )
, mSpringIndex( 1 )
{
    mSegmentIndex.m[0] = pSegmentIndex;
    mSpringIndex.m[0] = pSpringIndex;
}

MotorExclusion::MotorExclusion( int pMotorType, const vis2::Arrayi& pSegmentIndex, const vis2::Arrayi& pSpringIndex )
: mMotorType( pMotorType )
, mSegmentIndex( pSegmentIndex )
, mSpringIndex( pSpringIndex )
{}

MotorExclusion::MotorExclusion( const MotorExclusion& pExclusion )
: mMotorType( pExclusion.mMotorType )
, mSegmentIndex( pExclusion.mSegmentIndex )
, mSpringIndex( pExclusion.mSpringIndex )
{}

MotorExclusion::~MotorExclusion()
{}
    
const MotorExclusion&
MotorExclusion::operator=( const MotorExclusion& pExclusion )
{
    mMotorType = pExclusion.mMotorType;
    mSegmentIndex = pExclusion.mSegmentIndex;
    mSpringIndex = pExclusion.mSpringIndex;
    
    return *this;
}
    
bool
MotorExclusion::checkExclusion(int pMotorType, int pSegmentIndex, int pSpringIndex )
{
//    std::cout << "MotorExclusion::checkExclusion type " << pMotorType << " seg " << pSegmentIndex << " spring " << pSpringIndex << "\n";
//    std::cout << "Exclusion type " << mMotorType << " seg " << mSegmentIndex << " spring " << mSpringIndex << "\n";
    
    
    if( mMotorType != pMotorType ) return false;
    if( mSegmentIndex.size() == 1 && mSegmentIndex.m[0] != pSegmentIndex ) return false;
    if( mSegmentIndex.m[0] >= 0 && pSegmentIndex < mSegmentIndex.m[0] ) return false;
    if( mSegmentIndex.m[1] >= 0 && pSegmentIndex > mSegmentIndex.m[1] ) return false;
    if( mSpringIndex.size() == 1 && mSpringIndex.m[0] != pSpringIndex ) return false;
    if( mSpringIndex.m[0] >= 0 && pSpringIndex < mSpringIndex.m[0] ) return false;
    if( mSpringIndex.m[1] >= 0 && pSpringIndex > mSpringIndex.m[1] ) return false;
    
//    std::cout << "true\n";
    
    return true;
}

#pragma mark Phenotype implementation

Phenotype::Phenotype( Genotype* pGenotype, bool pCreateBodyParts )
: mResetPosition( 0.7, 0.4, 0.0)
, mTravelDistance( 0.0 )
, mFitness( 0.0 )
, mSkelJointDir(0.0, 0.0, 0.0)
, mCreateBodyParts( pCreateBodyParts )
{
    init( pGenotype );
}

Phenotype::Phenotype( Genotype* pGenotype, const QVector<MotorExclusion>& pMotorExclusions, bool pCreateBodyParts )
: mResetPosition( 0.7, 0.4, 0.0)
, mTravelDistance( 0.0 )
, mFitness( 0.0 )
, mSkelJointDir(0.0, 0.0, 0.0)
, mCreateBodyParts( pCreateBodyParts )
{
    init( pMotorExclusions );
    init( pGenotype );
}

Phenotype::~Phenotype()
{
    if( mCreateBodyParts == true )
    {
        int motorCount = mMotors.size();
        for(int mI=0; mI<motorCount; ++mI) delete mMotors[mI];
//        mMotors.clear();
        
        int sensorCount = mSensors.size();
        for(int sI=0; sI<sensorCount; ++sI) delete mSensors[sI];
//        mSensors.clear();
        
        int neuronCount = mNeurons.size();
        for(int nI=0; nI<neuronCount; ++nI) delete mNeurons[nI];
//        mNeurons.clear();
//        mNeuralConnections.clear();
    }
    
    mMotors.clear();
    mSensors.clear();
    mNeurons.clear();
    mNeuralConnections.clear();
}

void
Phenotype::init( const QVector< MotorExclusion>& pMotorExclusions )
{
    int motorExcusionCount = pMotorExclusions.size();
    mMotorExclusions.resize(motorExcusionCount);
    for(int i=0; i<motorExcusionCount; ++i) mMotorExclusions[i] = pMotorExclusions[i];
}

void
Phenotype::init( Genotype* pGenotype )
{
//    std::cout << "Phenotype::init( Genotype* pGenotype ) begin\n";
    
    // debug
    int skeletonConnectionCount = 0;
    int skeletonMotorCount = 0;
    
    // debug done
    
    try
    {
        if( mCreateBodyParts == true )
        {
            // create neurons
            Chromosome< NeuronGene >* neuronChromosome = pGenotype->neuronChromosome();
            const QVector< NeuronGene* >& neuronGenes = neuronChromosome->genes();
            int phenotypeNeuronGeneCount = neuronGenes.size();
            
            //std::cout << "phenotypeNeuronGeneCount " << phenotypeNeuronGeneCount << "\n";
            
            QVector<Neuron*> skeletonNeurons = NeuralSimulation::get().neurons("Skeleton0");
            int skeletonNeuronCount = skeletonNeurons.size();
            
            int totalNeuronCount = phenotypeNeuronGeneCount + skeletonNeuronCount;
            
            NeuronGene* neuronGene;
            for(int gI=0; gI<phenotypeNeuronGeneCount; ++gI)
            {
                neuronGene = neuronGenes[gI];
                
                base::String name = base::String("neuron%1").arg(gI);
                float activity = neuronGene->geneValue<float>("activity");
                float minActivity = neuronGene->geneValue<float>("minActivity");
                float maxActivity = neuronGene->geneValue<float>("maxActivity");
                float gain = neuronGene->geneValue<float>("gain");
                float decay = neuronGene->geneValue<float>("decay");
                float fireThreshold = neuronGene->geneValue<float>("fireThreshold");
                float fireDecay = neuronGene->geneValue<float>("fireDecay");
                float refractoryPeriod = neuronGene->geneValue<int>("refractoryPeriod");
                
                mNeurons.append( new Neuron( name, activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, refractoryPeriod ) );
            }
            
            // create neural connections
            Chromosome< NeuralConnectionGene >* neuralConnectionChromosome = pGenotype->neuralConnectionChromosome();
            const QVector< NeuralConnectionGene* >& neuralConnectionGenes = neuralConnectionChromosome->genes();
            int neuralConnectionCount = neuralConnectionGenes.size();
            int neuronCount = mNeurons.size();
            
            //std::cout << "neuralConnectionCount " << neuralConnectionCount << "\n";
            
            NeuralConnectionGene* neuralConnectionGene;
            
            for(int cI=0; cI<neuralConnectionCount; ++cI)
            {
                neuralConnectionGene = neuralConnectionGenes[cI];
                
                int neuron1Index = neuralConnectionGene->geneValue<int>("neuron1");
                int neuron2Index = neuralConnectionGene->geneValue<int>("neuron2");
                float scale = neuralConnectionGene->geneValue<float>("scale");
                int delay = neuralConnectionGene->geneValue<int>("delay");
                
                //std::cout << "cI " << cI << " neuron1Index " << neuron1Index << " neuron2Index " << neuron2Index << " phenotypeNeuronGeneCount " << phenotypeNeuronGeneCount << " totalNeuronCount  " << totalNeuronCount << "\n";
                
                if( neuron1Index < 0 || neuron2Index < 0 ) continue;
                if( neuron2Index >= phenotypeNeuronGeneCount ) continue;
                if( neuron1Index >= totalNeuronCount ) continue;
                
                Neuron* neuron1, *neuron2;
                if( neuron1Index < phenotypeNeuronGeneCount ) neuron1 = mNeurons[neuron1Index];
                else
                {
                    neuron1 = skeletonNeurons[ neuron1Index - phenotypeNeuronGeneCount ];
                    skeletonConnectionCount++;
                }
                neuron2 = mNeurons[neuron2Index];
                
                //mNeuralConnections.append( new NeuralConnection( mNeurons[neuron1Index], mNeurons[neuron2Index], scale, delay ) );
                
                NeuralConnection* connection = neuron1->connect( neuron2, scale, delay );
                
                if( connection != NULL )
                {
                    mNeuralConnections.append( connection );
                }
            }
            
            // create sensor neurons
            const QVector< BodySegment* >& segments = BodySimulation::get().bodySegments();
            int segmentCount = segments.size();
            int springCount;
            
            Chromosome< SensorGene >* sensorChromosome = pGenotype->sensorChromosome();
            const QVector< SensorGene* >& sensorGenes = sensorChromosome->genes();
            int sensorCount = sensorGenes.size();
            
            SensorGene* sensorGene;
            
            for(int sI=0; sI<sensorCount; ++sI)
            {
                sensorGene = sensorGenes[sI];
                
                int sensorType = sensorGene->geneValue<int>("sensorType");
                int neuronIndex = sensorGene->geneValue<int>("neuron");
                
                if( neuronIndex < 0 || neuronIndex >= neuronCount ) continue;
                
                int segmentIndex = sensorGene->geneValue<int>("segment");
                
                if( segmentIndex < 0 || segmentIndex >= segmentCount ) continue;
                
                springCount = segments[ segmentIndex ]->springs().size();
                
                int springIndex = sensorGene->geneValue<int>("spring");
                
                if( springIndex < 0 || springIndex >= springCount ) continue;
                
                vis2::Vector3f minSensedValue = sensorGene->geneValue< vis2::Vector3f >("minValue");
                vis2::Vector3f maxSensedValue = sensorGene->geneValue< vis2::Vector3f >("maxValue");
                
                if( sensorType == 0 ) // length sensor
                {
                    LengthSensor* lengthSensor = new LengthSensor( base::String("sensor%1_l").arg(sI), mNeurons[neuronIndex]->name(), segments[segmentIndex]->name(), springIndex );
                    lengthSensor->setMinLength( fabs(minSensedValue[0]) * 0.05 );
                    lengthSensor->setMaxLength( fabs(maxSensedValue[0]) * 0.05 );
                    
                    mSensors.append( lengthSensor );
                }
                else if( sensorType == 1 ) // dir sensor
                {
                    DirSensor* dirSensor = new DirSensor( base::String("sensor%1_d").arg(sI), mNeurons[neuronIndex]->name(), segments[segmentIndex]->name(), springIndex );
                    dirSensor->setMinDirection( minSensedValue );
                    dirSensor->setMaxDirection( maxSensedValue );
                    
                    mSensors.append( dirSensor );
                }
                else
                {
                    std::cout << "ykes, unknown sensor type" << sensorType << "\n";
                }
            }
            
            // create motor neurons
            Chromosome< MotorGene >* motorChromosome = pGenotype->motorChromosome();
            const QVector< MotorGene* >& motorGenes = motorChromosome->genes();
            int motorCount = motorGenes.size();
            
            MotorGene* motorGene;
            
            for(int mI=0; mI<motorCount; ++mI)
            {
                motorGene = motorGenes[mI];
                
                int motorType = motorGene->geneValue<int>("motorType");
                int neuronIndex = motorGene->geneValue<int>("neuron");
                
                //std::cout << "motorGene neuronIndex " <<  neuronIndex << " phenoTypeNeuronCount " << phenotypeNeuronGeneCount << " skeletonNeuronCount " << skeletonNeuronCount << " total " << totalNeuronCount << "\n";
                
                if( neuronIndex < 0 || neuronIndex >= totalNeuronCount ) continue;
                
                int segmentIndex = motorGene->geneValue<int>("segment");
                
                if( segmentIndex < 0 || segmentIndex >= segmentCount ) continue;
                
                springCount = segments[ segmentIndex ]->springs().size();
                
                int springIndex = motorGene->geneValue<int>("spring");
                
                if( springIndex < 0 || springIndex >= springCount ) continue;
                
                if( checkExclusions( motorType, segmentIndex, springIndex ) == true ) continue;
                
                vis2::Vector3f minActuatedValue = motorGene->geneValue< vis2::Vector3f >("minValue");
                vis2::Vector3f maxActuatedValue = motorGene->geneValue< vis2::Vector3f >("maxValue");
                
                Neuron* neuron;
                if( neuronIndex < phenotypeNeuronGeneCount ) neuron = mNeurons[neuronIndex];
                else
                {
                    neuron = skeletonNeurons[ neuronIndex - phenotypeNeuronGeneCount ];
                    skeletonMotorCount++;
                }
                
                if( motorType == 0 ) // length motor
                {
                    LengthMotor* lengthMotor = new LengthMotor( base::String("motor%1_l").arg(mI), neuron->name(), segments[segmentIndex]->name(), springIndex );
                    lengthMotor->setMinLength( fabs(minActuatedValue[0]) * 0.05 );
                    lengthMotor->setMaxLength( fabs(maxActuatedValue[0]) * 0.05 );
                    
                    mMotors.append( lengthMotor );
                }
                else if( motorType == 1 ) // dir motor
                {
                    DirMotor* dirMotor = new DirMotor( base::String("motor%1_d").arg(mI), neuron->name(), segments[segmentIndex]->name(), springIndex );
                    dirMotor->setMinDirection( minActuatedValue );
                    dirMotor->setMaxDirection( maxActuatedValue );
                    
                    mMotors.append( dirMotor );
                }
                else
                {
                    std::cout << "ykes, unknown motor type" << motorType << "\n";
                }
            }
            
            // store phenotype spring directions
            int totalSpringCount = 0;
            for(int bsI=0; bsI<segmentCount; ++bsI)
            {
                totalSpringCount += segments[bsI]->springs().size();
            }
            
            mSpringDirs.setSize( totalSpringCount );
            
            for(int bsI=0, i=0; bsI<segmentCount; ++bsI)
            {
                const QVector< DirSpring3D* >& segmentSprings = segments[bsI]->springs();
                int springCount = segmentSprings.size();
                
                for(int sI=0; sI<springCount; ++sI, ++i)
                {
                    mSpringDirs[i] = segmentSprings[sI]->localDir().normalised();
                }
            }
            
            //std::cout << "PhenoType neuronCount " << mNeurons.size() << " connectionCount " << mNeuralConnections.size() << " sensorCount " << mSensors.size() << " motorCount " << mMotors.size() << " Skeleton Connection Count " << skeletonConnectionCount << " Motor Count " << skeletonMotorCount << "\n";
        }
        else
        {
            // configure neurons
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons("creature0");
            int neuronCount = neurons.size();
            
            Chromosome< NeuronGene >* neuronChromosome = pGenotype->neuronChromosome();
            const QVector< NeuronGene* >& neuronGenes = neuronChromosome->genes();
            int neuronGeneCount = neuronGenes.size();
            
            //std::cout << "neuronCount " << neuronCount << " neuronGeneCount " << neuronGeneCount << "\n";

            if(neuronCount != neuronGeneCount)
            {
                std::cout << "Alarm: mismatch neuronCount " << neuronCount << " neuronGeneCount " << neuronGeneCount << "\n";
                
                if( neuronCount > neuronGeneCount ) neuronCount = neuronGeneCount;
                else neuronGeneCount = neuronCount;
            }
            
            Neuron* neuron;
            NeuronGene* neuronGene;
            
            for(int gI=0; gI<neuronGeneCount; ++gI)
            {
                neuron = neurons[gI];
                neuronGene = neuronGenes[gI];
                
                //std::cout << "gene " << gI << " neuron " << neuron->name().toStdString() << "\n";

                base::String name = base::String("neuron%1").arg(gI);
                float activity = neuronGene->geneValue<float>("activity");
                float minActivity = neuronGene->geneValue<float>("minActivity");
                float maxActivity = neuronGene->geneValue<float>("maxActivity");
                float gain = neuronGene->geneValue<float>("gain");
                float decay = neuronGene->geneValue<float>("decay");
                float fireThreshold = neuronGene->geneValue<float>("fireThreshold");
                float fireDecay = neuronGene->geneValue<float>("fireDecay");
                float refractoryPeriod = neuronGene->geneValue<int>("refractoryPeriod");
                
                neuron->setActivity(activity);
                neuron->setMinActivity(minActivity);
                neuron->setMaxActivity(maxActivity);
                neuron->setGain(gain);
                neuron->setDecay(decay);
                neuron->setFireThreshold(fireThreshold);
                neuron->setFireDecay(fireDecay);
                neuron->setRefractoryPeriod(refractoryPeriod);
                neuron->resetCurrentRefractoryPeriod();

                if( mNeurons.contains(neuron) == false ) mNeurons.append( neuron );
            }
            
            // configure neural connections
            QVector< NeuralConnection* > neuralConnections = NeuralSimulation::get().connections("creature0", "");
            int neuralConnectionCount = neuralConnections.size();
            
            Chromosome< NeuralConnectionGene >* neuralConnectionChromosome = pGenotype->neuralConnectionChromosome();
            const QVector< NeuralConnectionGene* >& neuralConnectionGenes = neuralConnectionChromosome->genes();
            int neuralConnectionGeneCount = neuralConnectionGenes.size();
            
            //std::cout << "neuralConnectionCount " << neuralConnectionCount << " neuralConnectionGeneCount " << neuralConnectionGeneCount << "\n";
            
            if(neuralConnectionCount != neuralConnectionGeneCount)
            {
                std::cout << "Alarm: mismatch neuralConnectionCount " << neuralConnectionCount << " neuralConnectionGeneCount " << neuralConnectionGeneCount << "\n";
                
                if( neuralConnectionCount > neuralConnectionGeneCount ) neuralConnectionCount = neuralConnectionGeneCount;
                else neuralConnectionGeneCount = neuralConnectionCount;
            }
            
            NeuralConnection* neuralConnection;
            NeuralConnectionGene* neuralConnectionGene;
            
            for(int cI=0; cI<neuralConnectionCount; ++cI)
            {
                neuralConnection = neuralConnections[cI];
                neuralConnectionGene = neuralConnectionGenes[cI];
                
                //if( neuralConnection->name().contains("Skeleton") )  std::cout << "gene " << cI << " neuralConnection " << neuralConnection->name().toStdString() << "\n";
                
                float scale = neuralConnectionGene->geneValue<float>("scale");
                int delay = neuralConnectionGene->geneValue<int>("delay");
  
                neuralConnection->setScale(scale);
                neuralConnection->setDelay(delay);
                neuralConnection->clearQueue();
                
                if( mNeuralConnections.contains(neuralConnection) == false ) mNeuralConnections.append( neuralConnection );
            }
            
            // configure sensor neurons
            QVector< SensorNeuron* > sensors = BodySimulation::get().sensorNeurons("creature0");
            int sensorCount = sensors.size();

            Chromosome< SensorGene >* sensorChromosome = pGenotype->sensorChromosome();
            const QVector< SensorGene* >& sensorGenes = sensorChromosome->genes();
            int sensorGeneCount = sensorGenes.size();
            
            //std::cout << "sensorCount " << sensorCount << " sensorGeneCount " << sensorGeneCount << "\n";
            
            if(sensorCount != sensorGeneCount)
            {
                std::cout << "Alarm: mismatch sensorCount " << sensorCount << " sensorGeneCount " << sensorGeneCount << "\n";
                
                if( sensorCount > sensorGeneCount ) sensorCount = sensorGeneCount;
                else sensorGeneCount = sensorCount;
            }
            
            SensorNeuron* sensor;
            SensorGene* sensorGene;
            
            for(int sI=0; sI<sensorCount; ++sI)
            {
                sensor = sensors[sI];
                sensorGene = sensorGenes[sI];
                
                //std::cout << "gene " << sI << " sensor " << sensor->name().toStdString() << "\n";
                
                int sensorType = sensorGene->geneValue<int>("sensorType");                
                vis2::Vector3f minSensedValue = sensorGene->geneValue< vis2::Vector3f >("minValue");
                vis2::Vector3f maxSensedValue = sensorGene->geneValue< vis2::Vector3f >("maxValue");
                
                if( sensorType == 0 && dynamic_cast<LengthSensor*>(sensor) != NULL ) // length sensor
                {
                    LengthSensor* lengthSensor = static_cast<LengthSensor*>(sensor);
                    
                    lengthSensor->setMinLength( fabs(minSensedValue[0]) * 0.05 );
                    lengthSensor->setMaxLength( fabs(maxSensedValue[0]) * 0.05 );
                }
                else if( sensorType == 1 && dynamic_cast<DirSensor*>(sensor) != NULL ) // dir sensor
                {
                    DirSensor* dirSensor = static_cast<DirSensor*>(sensor);
                    
                    dirSensor->setMinDirection( minSensedValue );
                    dirSensor->setMaxDirection( maxSensedValue );
                }
                
                if( mSensors.contains(sensor) == false ) mSensors.append( sensor );
            }
            
            // configure motor neurons
            QVector< MotorNeuron* > motors = BodySimulation::get().motorNeurons("creature0");
            int motorCount = motors.size();
            
            Chromosome< MotorGene >* motorChromosome = pGenotype->motorChromosome();
            const QVector< MotorGene* >& motorGenes = motorChromosome->genes();
            int motorGeneCount = motorGenes.size();
            
            //std::cout << "motorCount " << motorCount << " motorGeneCount " << motorGeneCount << "\n";
            
            if(motorCount != motorGeneCount)
            {
                std::cout << "Alarm: mismatch motorCount " << motorCount << " motorGeneCount " << motorGeneCount << "\n";
                
                if( motorCount > motorGeneCount ) motorCount = motorGeneCount;
                else motorGeneCount = motorCount;
            }
            
            MotorNeuron* motor;
            MotorGene* motorGene;
            
            for(int mI=0; mI<motorCount; ++mI)
            {
                motor = motors[mI];
                motorGene = motorGenes[mI];
                
                //std::cout << "gene " << mI << " motor " << motor->name().toStdString() << "\n";
                
                int motorType = motorGene->geneValue<int>("motorType");
                int segmentIndex = motorGene->geneValue<int>("segment");
                int springIndex = motorGene->geneValue<int>("spring");
                
                if( checkExclusions( motorType, segmentIndex, springIndex ) == true ) continue;
                
                vis2::Vector3f minActuatedValue = motorGene->geneValue< vis2::Vector3f >("minValue");
                vis2::Vector3f maxActuatedValue = motorGene->geneValue< vis2::Vector3f >("maxValue");
                                
                if( motorType == 0 && dynamic_cast<LengthMotor*>(motor) != NULL ) // length motor
                {
                    LengthMotor* lengthMotor = static_cast<LengthMotor*>( motor );

                    lengthMotor->setMinLength( fabs(minActuatedValue[0]) * 0.05 );
                    lengthMotor->setMaxLength( fabs(maxActuatedValue[0]) * 0.05 );
                }
                else if( motorType == 1 && dynamic_cast<DirMotor*>(motor) != NULL ) // dir motor
                {
                    DirMotor* dirMotor = static_cast<DirMotor*>( motor );
                    
                    dirMotor->setMinDirection( minActuatedValue );
                    dirMotor->setMaxDirection( maxActuatedValue );
                }

                if( mMotors.contains(motor) == false ) mMotors.append( motor );
            }
            
            std::cout << "phenotype created with neurons " << mNeurons.size() << " neuralConnections " << mNeuralConnections.size() << " sensors " << mSensors.size() << " motors " << mMotors.size() << "\n";
            
            // store phenotype spring directions
            const QVector< BodySegment* >& segments = BodySimulation::get().bodySegments("creature0");
            int segmentCount = segments.size();
            
            int totalSpringCount = 0;
            for(int bsI=0; bsI<segmentCount; ++bsI)
            {
                totalSpringCount += segments[bsI]->springs().size();
            }
            
            mSpringDirs.setSize( totalSpringCount );
            
            for(int bsI=0, i=0; bsI<segmentCount; ++bsI)
            {
                const QVector< DirSpring3D* >& segmentSprings = segments[bsI]->springs();
                int springCount = segmentSprings.size();
                
                for(int sI=0; sI<springCount; ++sI, ++i)
                {
                    mSpringDirs[i] = segmentSprings[sI]->localDir().normalised();
                }
            }
            
            std::cout << "PhenoType neuronCount " << mNeurons.size() << " connectionCount " << mNeuralConnections.size() << " sensorCount " << mSensors.size() << " motorCount " << mMotors.size() << " Skeleton Connection Count " << skeletonConnectionCount << " Motor Count " << skeletonMotorCount << "\n";
            
        }
    }
    catch(base::Exception& e)
    {
        std::cout << e << "\n";
    }
    
    //std::cout << "Phenotype::init( Genotype* pGenotype ) end\n";
}

void
Phenotype::setDirection(const vis2::Vector3f &pDirection)
{
    QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments("creature0");
    int bodySegmentCount = bodySegments.size();
    
    // gather springs and masspoints
    QVector<DirSpring3D*> springs;
    QVector<MassPoint3D*> massPoints;
    
    for(int segI=0; segI<bodySegmentCount; ++segI)
    {
        BodySegment* segment = bodySegments[segI];
        const QVector<DirSpring3D*>& segmentSprings = segment->springs();
        int springCount = segmentSprings.size();
        
        if(springCount == 0 ) continue;
        
        if( massPoints.contains( segmentSprings[0]->massPoint1() ) == false ) massPoints.append( segmentSprings[0]->massPoint1() );
        for(int spI=0; spI<springCount; ++spI)
        {
            springs.append( segmentSprings[spI] );
            if( massPoints.contains( segmentSprings[spI]->massPoint2() ) == false ) massPoints.append( segmentSprings[spI]->massPoint2() );
        }
    }
    
    int springCount = springs.size();
    int massPointCount = massPoints.size();
    
    // calculate average spring direction
    vis2::Vector3f avgDirection( 0.0, 0.0, 0.0 );
    for(int sI=0; sI<springCount; ++sI) avgDirection += springs[sI]->direction();
    avgDirection.normalise();
    
    // calculate average masspoint position
    vis2::Vector3f avgMassPos( 0.0, 0.0, 0.0 );
    for(int mI=0; mI<massPointCount; ++mI) avgMassPos += massPoints[mI]->position();
    avgMassPos /= static_cast<float>(massPointCount);
    
    vis2::Matrix44f transMatrix;
    vis2::Matrix44f transMatrixInv;
    transMatrix.setTranslation(avgMassPos);
    transMatrixInv.setTranslation(avgMassPos * -1.0);
    
    vis2::Quaternionf rotQuat( avgDirection, pDirection );
    vis2::Matrix44f rotMatrix = rotQuat.matrix();
    
    for(int mI=0; mI<massPointCount; ++mI)
    {
        massPoints[mI]->setPosition( transMatrix * rotMatrix * transMatrixInv * massPoints[mI]->position() );
    }
}

bool
Phenotype::checkExclusions( int pMotorType, int pSegmentIndex, int pSpringIndex )
{
    int motorExclusionCount = mMotorExclusions.size();
    for(int i=0; i<motorExclusionCount; ++i)
    {
        if( mMotorExclusions[i].checkExclusion(pMotorType, pSegmentIndex, pSpringIndex) == true ) return true;
    }
    
    return false;
}

void
Phenotype::startFitnessEvaluation()
{
    // movement fitness evaluation
    // final distance
    const QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
    mStartPosition = calcCenterPos(massPoints);
    
//    // incremental distance
//    mPreviousPosition = mStartPosition;
//    mTravelDistance = 0.0;
    
    // skeleton sensor activity coordination
    
    
//
//    // skeleton coordination fitness evaluation
//    SensorNeuron* leftElbowHandSkeletonSensor = BodySimulation::get().sensorNeuron("Skeleton0_LeftElbowHandDirSensor");
//    if( leftElbowHandSkeletonSensor == NULL )
//    {
//        std::cout << "warning: skeleton sensor neuron not found\n";
//        return;
//    }
//    
//    const DirSpring3D* leftElbowHandSpring = leftElbowHandSkeletonSensor->spring();
//    mSkelJointDir = leftElbowHandSpring->localDir().normalised();
//    
//    mFitness = 1000.0;
}

void
Phenotype::update()
{
//    // skeleton sensor activity coordination
//    const QVector< SensorNeuron* >& skeletonSensors = BodySimulation::get().sensorNeurons("Skeleton0");
//    int skeletonSensorCount = skeletonSensors.size();
//    int phenotypeSensorCount = mSensors.size();
//    int sensorSimilarityCount = 0;
//    float sensorSimilarity = 0;
//    
//    //std::cout << "Phenotype::update() skeletonSensorCount " << skeletonSensorCount << " phenotypeSensorCount " << phenotypeSensorCount << "\n";
//    
//    for(int skSI=0, pSI=0; skSI<skeletonSensorCount && pSI<phenotypeSensorCount; ++skSI)
//    {        
//        while( pSI < phenotypeSensorCount && dynamic_cast<DirSensor*>(mSensors[pSI]) == NULL ) ++pSI;
//        
//        if( pSI >= phenotypeSensorCount ) break;
//        
//        //std::cout << "skel sensor " << skSI << " act " << skeletonSensors[skSI]->activity() << " phen sensor " << pSI << " act " << mSensors[pSI]->activity() << "\n";
//        
//        sensorSimilarity += 1.0 - fabs( mSensors[pSI]->activity() - skeletonSensors[skSI]->activity() );
//        sensorSimilarityCount++;
//    }
//    
//    if( sensorSimilarityCount > 0 ) sensorSimilarity /= static_cast<float>( sensorSimilarityCount );
//    
//    mFitness += sensorSimilarity;
    
    // std::cout << "Phenotype::update()\n";
    
//    // skeleton movement coordination
//    const QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
//    vis2::Vector3f newPosition = calcCenterPos(massPoints);
//    
//    mTravelDistance += ( newPosition - mPreviousPosition ).length();
//    mPreviousPosition = newPosition;
//    
//    // skeleton coordination fitness evaluation
//    try
//    {
//    
//        //std::cout << "update fitness begin\n";
//            
//        //std::cout << "mSpringDirs " << mSpringDirs.size() << "\n";
//        
//        Skeleton* skeleton = BodySimulation::get().skeleton(0);
//        if( skeleton == NULL )
//        {
//            std::cout << "warning: skeleton not found\n";
//            return;
//        }
//        
//        // calculate standard deviation in skeleton directions
//        vis2::Vector3f avgSkelDir(0.0, 0.0, 0.0);
//        //avgSkelDir += skeleton->mNeckHead.direction();
//        //avgSkelDir += skeleton->mTorsoNeck.direction();
//        //avgSkelDir += skeleton->mTorsoLeftShoulder.direction();
//        //avgSkelDir += skeleton->mTorsoRightShoulder.direction();
//        avgSkelDir += skeleton->mLeftShoulderElbow.direction();
//        avgSkelDir += skeleton->mRightShoulderElbow.direction();
//        avgSkelDir += skeleton->mLeftElbowHand.direction();
//        avgSkelDir += skeleton->mRightElbowHand.direction();
//        //avgSkelDir += skeleton->mTorsoLeftHip.direction();
//        //avgSkelDir += skeleton->mTorsoRightHip.direction();
//        avgSkelDir += skeleton->mLeftHipKnee.direction();
//        avgSkelDir += skeleton->mRightHipKnee.direction();
//        avgSkelDir += skeleton->mLeftKneeFoot.direction();
//        avgSkelDir += skeleton->mRightKneeFoot.direction();
//        avgSkelDir.normalise();
//        
//        float skelDirStdDev = 0.0;
//        //skelDirStdDev += powf( avgSkelDir.dot( skeleton->mNeckHead.direction().normalised() ), 2.0 );
//        //skelDirStdDev += powf( avgSkelDir.dot( skeleton->mTorsoNeck.direction().normalised() ), 2.0 );
//        //skelDirStdDev += powf( avgSkelDir.dot( skeleton->mTorsoLeftShoulder.direction().normalised() ), 2.0 );
//        //skelDirStdDev += powf( avgSkelDir.dot( skeleton->mTorsoRightShoulder.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mLeftShoulderElbow.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mRightShoulderElbow.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mLeftElbowHand.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mRightElbowHand.direction().normalised() ), 2.0 );
//        //skelDirStdDev += powf( avgSkelDir.dot( skeleton->mTorsoLeftHip.direction().normalised() ), 2.0 );
//        //skelDirStdDev += powf( avgSkelDir.dot( skeleton->mTorsoRightHip.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mLeftHipKnee.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mRightHipKnee.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mLeftKneeFoot.direction().normalised() ), 2.0 );
//        skelDirStdDev += powf( avgSkelDir.dot( skeleton->mRightKneeFoot.direction().normalised() ), 2.0 );
//        skelDirStdDev = sqrt( skelDirStdDev / 7.0 );
//        
//        
//        // calculate standard deviation in creature directions
//        QVector<BodySegment*>& bodySegments = BodySimulation::get().bodySegments();
//        int bodySegmentCount = bodySegments.size();
//        
//        vis2::Vector3f avgSegmentSpringDir(0.0, 0.0, 0.0);
//        
//        for(int bsI=0, i=0; bsI<bodySegmentCount; ++bsI)
//        {
//            const QVector<DirSpring3D*>& springs = bodySegments[bsI]->springs();
//            int springCount = springs.size();
//            
//            for(int sI=0; sI<springCount; ++sI, ++i)
//            {
//                avgSegmentSpringDir += springs[sI]->direction();
//             }
//        }
//        avgSegmentSpringDir.normalise();
//        
//        float segmentSpringDirStdDev = 0.0;
//        int totalSpringCount = 0;
//        for(int bsI=0, i=0; bsI<bodySegmentCount; ++bsI)
//        {
//            const QVector<DirSpring3D*>& springs = bodySegments[bsI]->springs();
//            int springCount = springs.size();
//            
//            for(int sI=0; sI<springCount; ++sI, ++i, ++totalSpringCount)
//            {
//                segmentSpringDirStdDev += powf( avgSegmentSpringDir.dot( springs[sI]->direction().normalised() ), 2.0 );
//            }
//        }
//        segmentSpringDirStdDev = sqrt( segmentSpringDirStdDev / ( totalSpringCount - 1 ) );
//        
//        mFitness -= fabs( segmentSpringDirStdDev - skelDirStdDev );
//        
//        //std::cout << "skelDirStdDev " << skelDirStdDev << " segmentSpringDirStdDev " << segmentSpringDirStdDev << " fabs " << fabs( segmentSpringDirStdDev - skelDirStdDev ) << "\n";
//        
//        //std::cout << "update fitness end\n";
//        
//    }
//    catch (base::Exception& e)
//    {
//        std::cout << "Exception " << e << "\n";
//    }
    
    //std::cout << "mFitness change " << velSimSum / static_cast<float>( mSpringDirs.size() ) << "\n";
}

float
Phenotype::fitness()
{
////    // distance between start and end position
    const QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
    return ( calcCenterPos(massPoints) - mStartPosition ).length();
    
//    // pos x between start and end position
//    const QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
//    vis2::Vector3f travelledDirection = calcCenterPos(massPoints) - mStartPosition;
//    return 1.0 * travelledDirection.x - fabs(travelledDirection.y) * 0.5 - fabs( travelledDirection.z ) * 0.5;
    
//    // pos y between start and end position
//    const QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
//    vis2::Vector3f travelledDirection = calcCenterPos(massPoints) - mStartPosition;
//    return 1.0 * travelledDirection.y - fabs(travelledDirection.x) * 0.5 - fabs( travelledDirection.z ) * 0.5;
    
    // cumulative travel distance
    // return mTravelDistance;
    
    // normal fitness such as for skeleton synchronization
    // return mFitness;
}

vis2::Vector3f
Phenotype::calcCenterPos(const QVector< MassPoint3D* >& pMassPoints )
{
//    vis2::Vector3f avgMassPos(0.0, 0.0, 0.0 );
//    vis2::Vector3d avgMassPosD( 0.0, 0.0, 0.0 );
//    vis2::Vector3f minPos( 1000.0, 1000.0, 1000.0 );
//    vis2::Vector3f maxPos( -1000.0, -1000.0, -1000.0 );
//    vis2::Vector3f centerPos;
//    
//    int massPointCount = pMassPoints.size();
//    
//    for(int mI=0; mI<massPointCount; ++mI)
//    {
//        avgMassPos += pMassPoints[mI]->position();
//        avgMassPosD += pMassPoints[mI]->position();
//        
//        for(int d=0; d<3; ++d)
//        {
//            if( pMassPoints[mI]->position()[d] < minPos[d] ) minPos[d] = pMassPoints[mI]->position()[d];
//            if( pMassPoints[mI]->position()[d] > maxPos[d] ) maxPos[d] = pMassPoints[mI]->position()[d];
//        }
//    }
//    avgMassPos /= static_cast<float>(massPointCount);
//    avgMassPosD /= static_cast<double>(massPointCount);
//    centerPos = (minPos + maxPos) / 2.0;
//    
//    return centerPos;
    
    
    
    // debug
    vis2::Vector3f avgMassPos(0.0, 0.0, 0.0);
    int massPointCount = 0;
    
    const QVector< BodySegment* >& bodySegments = BodySimulation::get().bodySegments();
    int bodySegmentCount = bodySegments.size();
    
    for(int bI=0; bI<bodySegmentCount; ++bI)
    {
        const QVector< DirSpring3D* >& springs = bodySegments[bI]->springs();
        int springCount = springs.size();
        
        //bodySegmentSpringCount += springCount;
        
        if( springCount == 0) continue;
        
        for(int sI=0; sI<springCount; ++sI)
        {
            MassPoint3D* mass = springs[sI]->massPoint2();
            vis2::Vector3f massPos = mass->position();
            avgMassPos += massPos;
            massPointCount += 1;
        }
    }
    
    avgMassPos /= static_cast<float>( massPointCount );
    
    return avgMassPos;
    
    // debug done
}

#pragma mark EvolutionManager implementation


EvolutionManager::EvolutionManager()
: mParentGenotypes(1)
, mChildGenotypes(1)
, mFitnessValues(1)
, mFitnessEvaluationDuration( 8 )
, mFitnessEvaluationOffset( 4 )
, mFitnessEvaluationStarted( false )
, mEvaluatedGenotypeIndex( -1 )
, mCreatureStartPos( 0.5, 0.5, 0.0 )
, mPhenotype( NULL )
, mGeneration( 0 )
, mTournamentSize( 0 )
, mSkeletonTrackUpdateInterval(0)
, mSkeletonTrackUpdateStep(0)
, mIsActive(false)
{}

EvolutionManager::~EvolutionManager()
{
    int populationSize = mParentGenotypes.size();
    
    for(int i=0; i<populationSize; ++i)
    {
        delete mParentGenotypes[i];
        delete mChildGenotypes[i];
    }
    
    if( mPhenotype != NULL ) delete mPhenotype;
}

bool
EvolutionManager::isActive() const
{
    return mIsActive;
}

int
EvolutionManager::populationSize() const
{
    return mPopulationSize;
}

int
EvolutionManager::tournamentSize() const
{
    return mTournamentSize;
}

int
EvolutionManager::fitnessEvaluationOffset() const
{
    return mFitnessEvaluationOffset;
}

int
EvolutionManager::fitnessEvaluationDuration() const
{
    return mFitnessEvaluationDuration;
}

void
EvolutionManager::setCreateBodyParts( bool pCreateBodyParts )
{
    mCreateBodyParts = pCreateBodyParts;
}

void
EvolutionManager::setGeneration( unsigned int pGeneration )
{
    mGeneration = pGeneration;
}

void
EvolutionManager::setTournamentSize( int pTournamentSize )
{
    mTournamentSize = pTournamentSize;
}

void
EvolutionManager::setFitnessEvaluationOffset( int pFitnessEvaluationOffset )
{
    mFitnessEvaluationOffset = pFitnessEvaluationOffset;
}

void
EvolutionManager::setFitnessEvaluationDuration( int pFitnessEvaluationDuration )
{
    mFitnessEvaluationDuration = pFitnessEvaluationDuration;
}

void
EvolutionManager::addMotorExclusion( int pMotorType, const base::String& pSegmentName, int pSpringIndex, int pSpringIndex2 )
{
    int segmentIndex = BodySimulation::get().bodySegmentIndex(pSegmentName);
    if( pSpringIndex2 == 0 ) mMotorExclusions.append( MotorExclusion( pMotorType, segmentIndex, pSpringIndex ) );
    else
    {
        vis2::Arrayi segmentIndices(1);
        vis2::Arrayi springIndices(2);
        
        segmentIndices.m[0] = segmentIndex;
        springIndices.m[0] = pSpringIndex;
        springIndices.m[1] = pSpringIndex2;
        
        mMotorExclusions.append( MotorExclusion( pMotorType, segmentIndices, springIndices ) );
    }
}

const vis2::Array< Genotype* >&
EvolutionManager::genotypes()
{
    return mParentGenotypes;
}

void
EvolutionManager::init( int pPopulationSize )
{
    mPopulationSize = pPopulationSize;
    mTournamentSize = pPopulationSize / 5;
    mParentGenotypes.setSize(pPopulationSize);
    mChildGenotypes.setSize(pPopulationSize);
    mFitnessValues.setSize(pPopulationSize);
    
    for(int i=0; i<pPopulationSize; ++i)
    {
        mParentGenotypes[i] = new Genotype();
        mChildGenotypes[i] = new Genotype();
        
        updateGenotype(mParentGenotypes[i]);
        mParentGenotypes[i]->randomize();
        
        mFitnessValues[i] = 0.0;
        
        //std::cout << "start parent " << i << " " << *(mParentGenotypes[i]) << "\n";
    }
    
    mIsActive = true;
    mCreateBodyParts = true;
}

void
EvolutionManager::init( int pPopulationSize, const Genotype& pGenotype )
{
    //std::cout << "EvolutionManager::init( int pPopulationSize, const Genotype& pGenotype ) begin\n";
    
    mPopulationSize = pPopulationSize;
    mTournamentSize = pPopulationSize / 5;
    mParentGenotypes.setSize(pPopulationSize);
    mChildGenotypes.setSize(pPopulationSize);
    mFitnessValues.setSize(pPopulationSize);
    
    for(int i=0; i<pPopulationSize; ++i)
    {
        mParentGenotypes[i] = new Genotype( pGenotype );
        mChildGenotypes[i] = new Genotype( pGenotype );
        
        updateGenotype(mParentGenotypes[i]);
        mParentGenotypes[i]->randomize();
        
        mFitnessValues[i] = 0.0;
        
        //std::cout << "start parent " << i << " " << *(mParentGenotypes[i]) << "\n";
    }
    
    mIsActive = true;
    mCreateBodyParts = false;
    
    //std::cout << "EvolutionManager::init( int pPopulationSize, const Genotype& pGenotype ) end\n";
}

void
EvolutionManager::clear()
{
    int populationSize = mParentGenotypes.size();
    
    for(int i=0; i<populationSize; ++i)
    {
        delete mParentGenotypes[i];
        delete mChildGenotypes[i];
    }
    
    if( mPhenotype != NULL ) delete mPhenotype;
}

void
EvolutionManager::randomizeGenotypes()
{
    int populationSize = mParentGenotypes.size();
    
    for(int i=0; i<populationSize; ++i)
    {
        mParentGenotypes[i]->randomize();
    }
}

void
EvolutionManager::savePhenotype()
{
    BodySimulation::get().event().addEvent( new SaveCreatureEvent( "segment0", base::String("Generation%1_Phenotype%2_Handpicked.json").arg( mGeneration ).arg(  mEvaluatedGenotypeIndex ) ) );
    
//    // debug
//    
//    std::cout << "neural connections chromosome\n" << *( mParentGenotypes[ mEvaluatedGenotypeIndex ]->neuralConnectionChromosome() ) << "\n";
//    
//    // debug done
}

void
EvolutionManager::saveGenotypes( const base::String& pFileName )
{
    SerializeTools& serializeTools = SerializeTools::get();
    
    try
    {
        SerializeData genotypesData = serializeTools.serializeEvolution();
        serializeTools.save(genotypesData, pFileName );
    }
    catch ( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
}

void
EvolutionManager::restoreGenotypes( const base::String& pFileName )
{
    SerializeTools& serializeTools = SerializeTools::get();
    
//    std::cout << "EvolutionManager::restoreGenotypes begin\n";
//    std::cout << "mCreateBodyParts " << mCreateBodyParts << "\n";
    
    try
    {
        SerializeData genotypesData = serializeTools.restore(pFileName);
        serializeTools.deserializeEvolution(genotypesData);
    }
    catch ( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
    
//    std::cout << "mCreateBodyParts " << mCreateBodyParts << "\n";
//    std::cout << "EvolutionManager::restoreGenotypes end\n";
}

void
EvolutionManager::update()
{
    //std::cout << "EvolutionManager::update() begin\n";
    
    if( SkeletonRecorder::get().isRecording() == true ) return;
    
    if( mEvaluatedGenotypeIndex < 0 )
    {
        saveGenotypes( base::String("genotypes_generation%1.json").arg( mGeneration ) );
        
        mEvaluatedGenotypeIndex = 0;
        
        //MemoryLeakChecker::get().startChecking();
        
        createPhenotype();
        
        recoverSimulation();

        mTime.start();
        mFitnessEvaluationStarted = false;
        
        return;
    }
    
    int elapsedTime = mTime.elapsed() / 1000;
    
    //std::cout << "evolution time " << elapsedTime << " remaining " << mFitnessEvaluationDuration - elapsedTime << "\n";
    
    if( mFitnessEvaluationStarted == false && elapsedTime > mFitnessEvaluationOffset && elapsedTime < mFitnessEvaluationDuration )
    {
        //if( SkeletonRecorder::get().isActive() == true ) SkeletonRecorder::get().resetTrackIndexPos();
        
        mPhenotype->startFitnessEvaluation();
        mFitnessEvaluationStarted = true;
        
        return;
    }
    
    if( elapsedTime <= mFitnessEvaluationDuration )
    {
        if( SkeletonRecorder::get().isActive() == true )
        {
            BodySimulation::get().updateSkeleton( SkeletonRecorder::get().skeletonTrackData() );
            
            if( mSkeletonTrackUpdateStep == mSkeletonTrackUpdateInterval )
            {
                SkeletonRecorder::get().incrementTrackIndexPos();
                mSkeletonTrackUpdateStep = 0;
            }
            else mSkeletonTrackUpdateStep++;
        }
        
        mPhenotype->update();
    }
    
    if( elapsedTime > mFitnessEvaluationDuration )
    {
        evaluateFitness();
        
        mEvaluatedGenotypeIndex += 1;
        
        if( mEvaluatedGenotypeIndex < mParentGenotypes.size() )
        {
            createPhenotype();
            
            mTime.start();
            mFitnessEvaluationStarted = false;
            
            return;
        }
        else
        {
            createNewGeneration();
            mEvaluatedGenotypeIndex = -1;
        }
    }
    
    //std::cout << "EvolutionManager::update() end\n";
}

void
EvolutionManager::skipPhenotype()
{
    //evaluateFitness();
    
    mFitnessValues[ mEvaluatedGenotypeIndex ] = 0.0;
    
    mEvaluatedGenotypeIndex += 1;
    
    if( mEvaluatedGenotypeIndex < mParentGenotypes.size() )
    {
        createPhenotype();
        
        mTime.start();
        mFitnessEvaluationStarted = false;
        
        return;
    }
    else
    {
        createNewGeneration();
        mEvaluatedGenotypeIndex = -1;
    }
}

void
EvolutionManager::createPhenotype()
{
    //std::cout << "EvolutionManager::createPhenotype() begin\n";
    
    // create phenotype
    if( mPhenotype != NULL ) delete mPhenotype;
    
//    // debug
//    std::cout << "after phenotype deletion\n";
//    MemoryLeakChecker::get().reportAddresses();
//    // debug done
    
    recoverSimulation();
    
    std::cout << "create generation " << mGeneration << " phenotype " << mEvaluatedGenotypeIndex << " mCreateBodyParts " << mCreateBodyParts << "\n";
    
    if( mMotorExclusions.size() == 0 ) mPhenotype = new Phenotype( mParentGenotypes[mEvaluatedGenotypeIndex], mCreateBodyParts );
    else mPhenotype = new Phenotype( mParentGenotypes[mEvaluatedGenotypeIndex], mMotorExclusions, mCreateBodyParts );
    
    // randomize phenotype direction
    vis2::Math& math = vis2::Math::get();
    vis2::Vector3f randDirection(math.random(-1.0, 1.0), math.random(-1.0, 1.0), 0.0);
    randDirection.normalise();
    mPhenotype->setDirection(randDirection);
    
    if( SkeletonRecorder::get().isActive() == true )
    {
        SkeletonRecorder::get().resetTrackIndexPos();
    }
    
    
    //std::cout << "EvolutionManager::createPhenotype() end\n";
}

void
EvolutionManager::evaluateFitness()
{
    //std::cout << "EvolutionManager::evaluateFitness() begin\n";
    
    std::cout << "generation " << mGeneration << " phenotype " << mEvaluatedGenotypeIndex << " fitness " << mPhenotype->fitness() << "\n";
    
    float fitness = mPhenotype->fitness();
    
    if( isnan( fitness ) == true )
    {
        fitness = 0.0;
        std::cout << "ALARM: phenotype " << mEvaluatedGenotypeIndex << " exploded the simulation, resetting positions\n";
        
        recoverSimulation();
    }
    
    mFitnessValues[ mEvaluatedGenotypeIndex ] = fitness;
    
    //std::cout << "EvolutionManager::evaluateFitness() end\n";
}

void
EvolutionManager::createNewGeneration()
{
//    std::cout << "EvolutionManager::createNewGeneration() begin\n";
    
//    std::cout << "generation: " << mGeneration << "\n";
//    std::cout << "fitness: ";
//    for(int i=0; i<mParentGenotypes.size(); ++i) std::cout << mFitnessValues[i] << " ";
//    std::cout << "\n";
    
    // look for highest ranking parent genotype
    int populationSize = mParentGenotypes.size();
    Genotype* tmpGenotype;
    
    // look for highest fitness parent
    float maxFitness = FLT_MIN;
    int maxParentIndex = 0;
    for(int i=0; i<populationSize; ++i)
    {
        if( mFitnessValues[i] > maxFitness )
        {
            maxFitness = mFitnessValues[i];
            maxParentIndex = i;
        }
    }
    
//    if( maxFitness == 0.0 ) // lost generation -> randomize all parent genotypes
//    {
//        std::cout << "lost generation -> randomize all parent genotypes\n";
//        
//        for(int i=0; i<populationSize; ++i)
//        {
//            mParentGenotypes[i]->randomize();
//            updateGenotype(mParentGenotypes[i]);
//        }
//    }
//    else // useful generation, do proper reproduction stuff
//    {
        // save highest ranking parent
        {
            mEvaluatedGenotypeIndex = maxParentIndex;
            createPhenotype();
            
            try
            {
                SerializeTools& serializeTools = SerializeTools::get();
                
                SerializeData creatureData = serializeTools.serializeCreature("segment0");
                serializeTools.save(creatureData, base::String("Generation%1_Phenotype%2.json").arg( mGeneration ).arg( mEvaluatedGenotypeIndex ) );
            }
            catch( serialize::SerializeException& e)
            {
                std::cout << e << "\n";
            }
            
            mEvaluatedGenotypeIndex = -1;
        }
        
        // move highest fitness parent to beginning of child array
        tmpGenotype = mParentGenotypes[0];
        mParentGenotypes[0] = mParentGenotypes[maxParentIndex];
        mParentGenotypes[maxParentIndex] = tmpGenotype;
        
        tournamentSelection();
        
        for(int i=1; i<populationSize; ++i)
        {
            tmpGenotype = mParentGenotypes[i];
            mParentGenotypes[i] = mChildGenotypes[i];
            mChildGenotypes[i] = tmpGenotype;
        }
        
        for(int i=0; i<populationSize; ++i) mChildGenotypes[i]->clear();
//    }

    mGeneration++;
    
    //std::cout << "EvolutionManager::createNewGeneration() end\n";
}

void
EvolutionManager::tournamentSelection()
{
    std::cout << "EvolutionManager::tournamentSelection() begin\n";
    
    // debug
    vis2::Arrayi startNeuronGeneCounts(mPopulationSize);
    vis2::Arrayi startNeuralConnectionGeneCounts(mPopulationSize);
    vis2::Arrayi startSensorGeneCounts(mPopulationSize);
    vis2::Arrayi startMotorGeneCounts(mPopulationSize);
    
    for(int pI=0; pI<mPopulationSize; ++pI)
    {
        startNeuronGeneCounts[pI] = mParentGenotypes[pI]->neuronChromosome()->genes().size();
        startNeuralConnectionGeneCounts[pI] = mParentGenotypes[pI]->neuralConnectionChromosome()->genes().size();
        startSensorGeneCounts[pI] = mParentGenotypes[pI]->sensorChromosome()->genes().size();
        startMotorGeneCounts[pI] = mParentGenotypes[pI]->motorChromosome()->genes().size();
    }
    // debug
    
    vis2::Math& math = vis2::Math::get();
    
    vis2::Array< Genotype* > tournamentGenotypes( mTournamentSize );
    QVector< Genotype* > totalParentGenotypePool( mPopulationSize);
    QVector< Genotype* > remainingParentGenotypePool;
    
    for(int i=0; i<mPopulationSize; ++i) totalParentGenotypePool[i] = mParentGenotypes[i];
    
    for(int cI=0; cI<mPopulationSize; ++cI)
    {
        //std::cout << "create child genotype " << cI << "\n";
        
        // add all parent genotypes to remaining genotype pool
        remainingParentGenotypePool.resize(mPopulationSize);
        for(int i=0; i<mPopulationSize; ++i) remainingParentGenotypePool[i] = totalParentGenotypePool[i];
        
        // randomly select parent genotypes for tournament group
        for(int i=0; i<mTournamentSize; ++i)
        {
            int genotypeIndex = math.random( 0, remainingParentGenotypePool.size() );
            tournamentGenotypes[i] =  remainingParentGenotypePool[genotypeIndex];
            remainingParentGenotypePool.remove( genotypeIndex );
        }
        
        // chose top two genotypes from tournament group
        float maxFitnessValue = FLT_MIN;
        float max2FitnessValue = FLT_MIN;
        int parent1GenotypeIndex = 0;
        int parent2GenotypeIndex = 1;
        
        for(int i=0;i<mTournamentSize; ++i)
        {
            int genotypeIndex = totalParentGenotypePool.indexOf( tournamentGenotypes[i] );
            
            if( mFitnessValues[ genotypeIndex ] > maxFitnessValue )
            {
                parent2GenotypeIndex = parent1GenotypeIndex;
                parent1GenotypeIndex = genotypeIndex;
                
                max2FitnessValue = maxFitnessValue;
                maxFitnessValue = mFitnessValues[ genotypeIndex ];
            }
        }
                
        mParentGenotypes[ parent1GenotypeIndex ]->recombine( *(mParentGenotypes[ parent2GenotypeIndex ]), *(mChildGenotypes[cI]) );
        
        if( mChildGenotypes[cI]->neuronChromosome()->genes().size() != startNeuronGeneCounts[cI] )
        {
            std::cout << "post recombine neuron gene count mismatch: before " << startNeuronGeneCounts[cI] << " after " << mChildGenotypes[cI]->neuronChromosome()->genes().size() << "\n";
        }
        if( mChildGenotypes[cI]->neuralConnectionChromosome()->genes().size() != startNeuralConnectionGeneCounts[cI] )
        {
            std::cout << "post recombine neural connection gene count mismatch: before " << startNeuralConnectionGeneCounts[cI] << " after " << mChildGenotypes[cI]->neuralConnectionChromosome()->genes().size() << "\n";
        }
        if( mChildGenotypes[cI]->sensorChromosome()->genes().size() != startSensorGeneCounts[cI] )
        {
            std::cout << "post recombine sensor gene count mismatch: before " << startSensorGeneCounts[cI] << " after " << mChildGenotypes[cI]->sensorChromosome()->genes().size() << "\n";
        }
        if( mChildGenotypes[cI]->motorChromosome()->genes().size() != startMotorGeneCounts[cI] )
        {
            std::cout << "post recombine motor gene count mismatch: before " << startMotorGeneCounts[cI] << " after " << mChildGenotypes[cI]->motorChromosome()->genes().size() << "\n";
        }
              
        mChildGenotypes[cI]->mutate();
        
        if( mChildGenotypes[cI]->neuronChromosome()->genes().size() != startNeuronGeneCounts[cI] )
        {
            std::cout << "post mutate neuron gene count mismatch: before " << startNeuronGeneCounts[cI] << " after " << mChildGenotypes[cI]->neuronChromosome()->genes().size() << "\n";
        }
        if( mChildGenotypes[cI]->neuralConnectionChromosome()->genes().size() != startNeuralConnectionGeneCounts[cI] )
        {
            std::cout << "post mutate neural connection gene count mismatch: before " << startNeuralConnectionGeneCounts[cI] << " after " << mChildGenotypes[cI]->neuralConnectionChromosome()->genes().size() << "\n";
        }
        if( mChildGenotypes[cI]->sensorChromosome()->genes().size() != startSensorGeneCounts[cI] )
        {
            std::cout << "post mutate sensor gene count mismatch: before " << startSensorGeneCounts[cI] << " after " << mChildGenotypes[cI]->sensorChromosome()->genes().size() << "\n";
        }
        if( mChildGenotypes[cI]->motorChromosome()->genes().size() != startMotorGeneCounts[cI] )
        {
            std::cout << "post mutate motor gene count mismatch: before " << startMotorGeneCounts[cI] << " after " << mChildGenotypes[cI]->motorChromosome()->genes().size() << "\n";
        }
    }
    
    std::cout << "EvolutionManager::tournamentSelection() end\n";
}

void
EvolutionManager::updateGenotype( Genotype* pGenotype )
{
    //std::cout << "EvolutionManager::updateGenotype( Genotype* pGenotype ) begin\n";
    
    // update neural connection chromosome
    int neuronGeneCount = pGenotype->neuronChromosome()->genes().size();
    int skeletonNeuronCount = BodySimulation::get().skeletons().size() * 15;
    
    const QVector< NeuralConnectionGene* >& neuralConnectionGenes = pGenotype->neuralConnectionChromosome()->genes();
    int neuralConnectionGeneCount = neuralConnectionGenes.size();
    for(int gI=0; gI<neuralConnectionGeneCount; ++gI)
    {
        neuralConnectionGenes[gI]->changeNeuron1Range(neuronGeneCount + skeletonNeuronCount);
        neuralConnectionGenes[gI]->changeNeuron2Range(neuronGeneCount);
    }
    
    QVector< BodySegment* >& bodySegments = BodySimulation::get().bodySegments();
    int bodySegmentCount = bodySegments.size();
    
    // update sensor chromosome
    const QVector< SensorGene* >& sensorGenes = pGenotype->sensorChromosome()->genes();
    int sensorGeneCount = sensorGenes.size();
    for(int gI=0; gI<sensorGeneCount; ++gI)
    {
        int bodySegmentIndex = sensorGenes[gI]->geneValue<int>("segment");
        if( bodySegmentIndex < 0 || bodySegmentIndex >= bodySegmentCount ) continue;
        
        int segmentSpringCount = bodySegments[ bodySegmentIndex ]->springs().size();
        
        sensorGenes[gI]->changeNeuronRange(neuronGeneCount + skeletonNeuronCount);
        sensorGenes[gI]->changeSegmentRange(bodySegmentCount);
        sensorGenes[gI]->changeSpringRange(segmentSpringCount);
    }
    
    // update motor chromosome
    const QVector< MotorGene* >& motorGenes = pGenotype->motorChromosome()->genes();
    int motorGeneCount = motorGenes.size();
    for(int gI=0; gI<motorGeneCount; ++gI)
    {
        int bodySegmentIndex = motorGenes[gI]->geneValue<int>("segment");
        if( bodySegmentIndex < 0 || bodySegmentIndex >= bodySegmentCount ) continue;
        
        int segmentSpringCount = bodySegments[ bodySegmentIndex ]->springs().size();
        
        motorGenes[gI]->changeNeuronRange(neuronGeneCount);
        motorGenes[gI]->changeSegmentRange(bodySegmentCount);
        motorGenes[gI]->changeSpringRange(segmentSpringCount);
    }
    
    //std::cout << "EvolutionManager::updateGenotype( Genotype* pGenotype ) end\n";
}

void
EvolutionManager::backupSimulation()
{
    //std::cout << "EvolutionManager::backupSimulation() begin\n";
    
    // store spring simulation settings
    QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
    QVector< Spring3D* >& springs = SpringSimulation3D::get().springs();
    
    int massPointCount = massPoints.size();
    int springCount = springs.size();
    
    mMasspointPositions.setSize(massPointCount);
    mSpringRestLengths.setSize(springCount);
    mSpringRestDirs.setSize(springCount);
    
    //std::cout << "backup sim massCount " << massPointCount << " springCount " << springCount << "\n";
    
    for(int mI=0; mI<massPointCount; ++mI) mMasspointPositions[mI] = massPoints[mI]->position();
    for(int sI=0; sI<springCount; ++sI)
    {
        mSpringRestLengths[sI] = springs[sI]->restLength();
        mSpringRestDirs[sI] = static_cast< DirSpring3D* >( springs[sI] )->restDir();
    }
    
    //std::cout << "EvolutionManager::backupSimulation() end\n";
}

void
EvolutionManager::recoverSimulation()
{
    //std::cout << "EvolutionManager::recoverSimulation() begin\n";
    
    // store spring simulation settings
    QVector< MassPoint3D* >& massPoints = SpringSimulation3D::get().massPoints();
    QVector< Spring3D* >& springs = SpringSimulation3D::get().springs();
    
    int massPointCount = massPoints.size();
    int springCount = springs.size();
    
    //std::cout << "recover sim massCount " << massPointCount << " springCount " << springCount << "\n";
    
    for(int mI=0; mI<massPointCount; ++mI)
    {
        massPoints[mI]->setPosition( mMasspointPositions[mI] );
        massPoints[mI]->setVelocity( vis2::Vector3f(0.0, 0.0, 0.0) );
        massPoints[mI]->setForce( vis2::Vector3f(0.0, 0.0, 0.0) );
    }
    for(int sI=0; sI<springCount; ++sI)
    {
        springs[sI]->setRestLength(  mSpringRestLengths[sI] );
        static_cast< DirSpring3D* >( springs[sI] )->setRestDir( mSpringRestDirs[sI] );
        springs[sI]->update();
    }
    
    SpringSimulation3D::get().resetExternalForces();
    
    //std::cout << "EvolutionManager::recoverSimulation() end\n";
}

EvolutionManager::operator base::String() const
{
    base::String returnString;
    
    returnString.append( base::String("PopulationSize %1\n").arg( mPopulationSize ) );
    returnString.append( base::String("TournamentSize %1\n").arg( mTournamentSize ) );
    
    for(int gtI=0; gtI<mPopulationSize; ++gtI)
    {
        returnString.append( base::String("GenoType %1 : \n %2\n").arg(gtI).arg( *(mParentGenotypes[gtI]) ) );
    }
    
    return returnString;
}