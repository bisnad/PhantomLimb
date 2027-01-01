/** \file evolution.h
*/

#ifndef _evolution_h_
#define _evolution_h_

#include <iostream>
#include <iso_visual2/iso_vis_math.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_array.h>
#include <iso_data/iso_data_singleton.h>
#include <QTime>

#include "spring_simulation.h"

namespace iso
{
    
class Neuron;
class NeuralConnection;
class SensorNeuron;
class MotorNeuron;
class BodySegment;
    
#pragma mark GeneValue definition

class GeneValue
{
public:
    GeneValue();
    virtual ~GeneValue();
    
    virtual GeneValue* copy() const = 0;
    
    virtual void mutate();
    virtual void randomize();
    
	virtual operator base::String() const = 0;
    
protected:

};

#pragma mark GeneValue definition
    
template<typename ValueType>
class TypedGeneValue : public GeneValue
{
public:
    TypedGeneValue( ValueType pMinValue, ValueType pMaxValue, float pMutationProbability, ValueType pMutationRange ); // randomized start value
    TypedGeneValue( ValueType pValue, ValueType pMinValue, ValueType pMaxValue, float pMutationProbability, ValueType pMutationRange ); // fixed start value
    ~TypedGeneValue();
    
    TypedGeneValue<ValueType>* copy() const;
    
    const ValueType& value() const;
    const ValueType& minValue() const;
    const ValueType& maxValue() const;
    float mutationProbability() const;
    const ValueType& mutationRange() const;
    
    void setValue( const ValueType& pValue );
    void setMinValue( const ValueType& pMinValue );
    void setMaxValue( const ValueType& pMaxValue );
    void setMutationProbability( float pMutationProbability );
    void setMutationRange( const ValueType& pMutationRange );
    
    void mutate();
    void randomize();
    
	operator base::String() const;
	
	friend std::ostream& operator << ( std::ostream& pOstream, const TypedGeneValue< ValueType >& pGeneValue )
    {
		pOstream << base::String( pGeneValue ).toStdString();
		return pOstream;
    };
    
protected:
    ValueType mValue;
    
    ValueType mMinValue;
    ValueType mMaxValue;
    
    float mMutationProbability;
    ValueType mMutationRange;
};
  
template<> void TypedGeneValue< int >::mutate();
template<> void TypedGeneValue< vis2::Vector3f >::mutate();
template<> void TypedGeneValue< vis2::Vector3f >::randomize();
    
#pragma mark Gene definition
    
class Gene
{
public:
    Gene();
    Gene( const Gene& pGene );
    virtual ~Gene();

    template <typename ValueType > ValueType geneValue( const base::String& pGeneName ) const throw (base::Exception);
    template <typename ValueType > TypedGeneValue<ValueType>* fullGeneValue( const base::String& pGeneName ) const throw (base::Exception);
    
    void mutate();
    void randomize();
    
    operator base::String() const;
	
	friend std::ostream& operator << ( std::ostream& pOstream, const Gene& pGene )
    {
		pOstream << base::String( pGene ).toStdString();
		return pOstream;
    };
    
protected:
    QHash< base::String, GeneValue* > mGeneValues;
};
    
#pragma mark NeuronGene definition
 
class NeuronGene : public Gene
{
public:
    NeuronGene();
    NeuronGene( const Neuron& pNeuron );
    NeuronGene( const NeuronGene& pGene );
    ~NeuronGene();
    
protected:
};
        
#pragma mark NeuralConnectionGene definition
        
class NeuralConnectionGene : public Gene
{
public:
    NeuralConnectionGene();
    NeuralConnectionGene( const NeuralConnection& pNeuronConnection );
    NeuralConnectionGene( const NeuralConnectionGene& pGene );
    ~NeuralConnectionGene();
    
    void changeNeuron1Range( int pNeuronCount );
    void changeNeuron2Range( int pNeuronCount );
    
protected:
    static int sMaxNeuronIndex;
    static int sMaxNeuronDelay;
};
        
#pragma mark SensorGene definition
        
class SensorGene : public Gene
{
public:
    SensorGene();
    SensorGene( const SensorNeuron& pSensor );
    SensorGene( const SensorGene& pGene );
    ~SensorGene();
    
    void changeNeuronRange( int pNeuronCount );
    void changeSegmentRange( int pSegmentCount );
    void changeSpringRange( int pSpringCount );
    
protected:
};
        
#pragma mark SensorGene definition
        
class MotorGene : public Gene
{
public:
    MotorGene();
    MotorGene( const MotorNeuron& pMotor );
    MotorGene( const MotorGene& pGene );
    ~MotorGene();
    
    void changeNeuronRange( int pNeuronCount );
    void changeSegmentRange( int pSegmentCount );
    void changeSpringRange( int pSpringCount );
    
protected:
};
        
#pragma mark Chromosome definition
    
template< typename GeneType >
class Chromosome
{
public:
    Chromosome( int pStartGeneCount, float pRecombinationProbability, float pAssymRecomProbability );
    Chromosome( const Chromosome< GeneType >& pChromosome );
    ~Chromosome();
    
    const QVector< GeneType* >& genes() const;
    float recombinationProbability() const;
    float assymRecomProbability() const;
    
    void addGene( const GeneType& pGene );
    
    void clear();
    void reset( int pStartGeneCount, float pRecombinationProbability, float pAssymRecomProbability );
    
    void recombine( const Chromosome<GeneType>& pParent2Chromosome, Chromosome<GeneType>& pChildChromosome );
    void mutate();
    void randomize();
    
    operator base::String() const;
	
	friend std::ostream& operator << ( std::ostream& pOstream, const Chromosome<GeneType>& pChromosome )
    {
		pOstream << base::String( pChromosome ).toStdString();
		return pOstream;
    };
    
protected:
    float mRecombinationProbability;
    float mAssymRecomProbability;
    QVector< GeneType* > mGenes;
};
    
#pragma mark Genotype definition
    
class Genotype
{
public:
    Genotype();
    Genotype( const QVector< Neuron* >& pNeurons, const QVector< NeuralConnection* >& pNeuralConnections, const QVector< SensorNeuron* >& pSensors, const QVector< MotorNeuron* >& pMotorNeurons  );
    Genotype( const Genotype& pGenotype );
    ~Genotype();
    
    Chromosome< NeuronGene >* neuronChromosome();
    Chromosome< NeuralConnectionGene >* neuralConnectionChromosome();
    Chromosome< SensorGene >* sensorChromosome();
    Chromosome< MotorGene >* motorChromosome();
    
    void recombine( const Genotype& pParent2Genotype, Genotype& pChildGenotype );
    void mutate();
    void randomize();
    void clear();
    
    operator base::String() const;
	
	friend std::ostream& operator << ( std::ostream& pOstream, const Genotype& pGenotype )
    {
		pOstream << base::String( pGenotype ).toStdString();
		return pOstream;
    };
    
protected:
    Chromosome< NeuronGene >* mNeuronChromosome;
    Chromosome< NeuralConnectionGene >* mNeuralConnectionChromosome;
    Chromosome< SensorGene >* mSensorChromosome;
    Chromosome< MotorGene >* mMotorChromosome;
};

#pragma mark MotorExclusion definition
        
class MotorExclusion
{
public:
    MotorExclusion();
    MotorExclusion( int pMotorType, int pSegmentIndex, int pSpringIndex );
    MotorExclusion( int pMotorType, const vis2::Arrayi& pSegmentIndex, const vis2::Arrayi& pSpringIndex );
    MotorExclusion( const MotorExclusion& pExclusion );
    ~MotorExclusion();
    
    const MotorExclusion& operator=( const MotorExclusion& pExclusion );
    
    bool checkExclusion(int pMotorType, int pSegmentIndex, int pSpringIndex );
    
protected:
    int mMotorType;
    vis2::Arrayi mSegmentIndex;
    vis2::Arrayi mSpringIndex;
};
        
#pragma mark Phenotype definition
        
class Phenotype
{
public:
    Phenotype( Genotype* pGenotype, bool pCreateBodyParts = true );
    Phenotype( Genotype* pGenotype, const QVector< MotorExclusion>& pMotorExclusion, bool pCreateBodyParts = true );
    ~Phenotype();
    
    float fitness();
    void startFitnessEvaluation();
    void update();
    void setDirection( const vis2::Vector3f& pDirection );

protected:
    void init( const QVector< MotorExclusion>& pMotorExclusion );
    void init( Genotype* pGenotype );
    bool checkExclusions( int pMotorType, int pSegmentIndex, int pSpringIndex );
    
    vis2::Vector3f mResetPosition;
    vis2::Vector3f mStartPosition;
    vis2::Vector3f mPreviousPosition;
    
    QVector< Neuron* > mNeurons;
    QVector< NeuralConnection* > mNeuralConnections;
    QVector< SensorNeuron* > mSensors;
    QVector< MotorNeuron* > mMotors;
    
    vis2::Vector3f calcCenterPos(const QVector< MassPoint3D* >& pMassPoints );
    float mTravelDistance;
    float mFitness;
    
    // debug: for skeleton joint directional velocity calculation
    vis2::Vector3f mSkelJointDir;
    vis2::Array< vis2::Vector3f > mSpringDirs;
    
    QVector< MotorExclusion > mMotorExclusions;
    
    bool mCreateBodyParts;
};
        
#pragma mark EvolutionManager definition
        
class EvolutionManager : public data::Singleton< EvolutionManager >
{
public:
    EvolutionManager();
    ~EvolutionManager();
    
    const vis2::Array< Genotype* >& genotypes();

    bool isActive() const;
    void init( int pPolulationSize );
    void init( int pPolulationSize, const Genotype& pGenotype );
    
    int populationSize() const;
    int tournamentSize() const;
    int fitnessEvaluationOffset() const;
    int fitnessEvaluationDuration() const;
    
    void setCreateBodyParts( bool pCreateBodyParts );
    void setGeneration( unsigned int pGeneration );
    void setTournamentSize( int pTournamentSize );
    void setFitnessEvaluationOffset( int pFitnessEvaluationOffset );
    void setFitnessEvaluationDuration( int pFitnessEvaluationDuration );
    void addMotorExclusion( int pMotorType, const base::String& pSegmentName, int pSpringIndex, int pSpringIndex2 = 0 );
    
    void clear();
    void randomizeGenotypes();
    void update();
    void skipPhenotype();
    void savePhenotype();
    void saveGenotypes( const base::String& pFileName );
    void restoreGenotypes( const base::String& pFileName );
    void backupSimulation();
    void recoverSimulation();
    
    operator base::String() const;
	
	friend std::ostream& operator << ( std::ostream& pOstream, const EvolutionManager& pEvolutionManager )
    {
		pOstream << base::String( pEvolutionManager ).toStdString();
		return pOstream;
    };
    
protected:
    bool mIsActive;
    int mPopulationSize;
    int mTournamentSize;
    int mFitnessEvaluationOffset; // in seconds
    int mFitnessEvaluationDuration; // in seconds
    int mEvaluatedGenotypeIndex;
    QTime mTime;
    
    Phenotype* mPhenotype;
    bool mFitnessEvaluationStarted;
    
    vis2::Vector3f mCreatureStartPos;
    vis2::Vector3f mCreatureEndPos;
    
    vis2::Array< Genotype* > mParentGenotypes;
    vis2::Array< Genotype* > mChildGenotypes;
    vis2::Array< float > mFitnessValues;
    
    vis2::Array< vis2::Vector3f > mMasspointPositions;
    vis2::Array< float > mSpringRestLengths;
    vis2::Array< vis2::Vector3f > mSpringRestDirs;
    
    int mGeneration;
    
    void createPhenotype();
    void evaluateFitness();
    void createNewGeneration();
    void tournamentSelection();
    void updateGenotype( Genotype* pGenoType );
    
    // debug
    int mSkeletonTrackUpdateInterval;
    int mSkeletonTrackUpdateStep;    
    // debug
    
    bool mCreateBodyParts;
    
    QVector<MotorExclusion> mMotorExclusions;
};
        
#pragma mark Gene implementation
        
template <typename ValueType >
ValueType
Gene::geneValue( const base::String& pGeneName ) const throw (base::Exception)
{
    if( mGeneValues.contains( pGeneName ) == false ) throw(base::Exception( "ERR_GENE", base::String("Gene value %1 not found").arg( pGeneName ), __FILE__, __FUNCTION__, __LINE__ ));
    
    TypedGeneValue< ValueType >* typedGeneValue = dynamic_cast< TypedGeneValue< ValueType >* >( mGeneValues.value( pGeneName ) );
    if( typedGeneValue == NULL ) throw(base::Exception( "ERR_GENE", base::String("Gene value %1 is of wrong type").arg( pGeneName ), __FILE__, __FUNCTION__, __LINE__ ));
    
    return typedGeneValue->value();
}

template <typename ValueType >
TypedGeneValue<ValueType>*
Gene::fullGeneValue( const base::String& pGeneName ) const throw (base::Exception)
{
    if( mGeneValues.contains( pGeneName ) == false ) throw(base::Exception( "ERR_GENE", base::String("Gene value %1 not found").arg( pGeneName ), __FILE__, __FUNCTION__, __LINE__ ));
    
    TypedGeneValue< ValueType >* typedGeneValue = dynamic_cast< TypedGeneValue< ValueType >* >( mGeneValues.value( pGeneName ) );
    if( typedGeneValue == NULL ) throw(base::Exception( "ERR_GENE", base::String("Gene value %1 is of wrong type").arg( pGeneName ), __FILE__, __FUNCTION__, __LINE__ ));
    
    return typedGeneValue;
}
    
#pragma mark GeneValue implementation

template<typename ValueType>
TypedGeneValue< ValueType >::TypedGeneValue( ValueType pMinValue, ValueType pMaxValue, float pMutationProbability, ValueType pMutationRange )
: mMinValue( pMinValue )
, mMaxValue( pMaxValue )
, mMutationProbability( pMutationProbability )
, mMutationRange( pMutationRange )
{
    randomize();
}
        
template<typename ValueType>
TypedGeneValue< ValueType >::TypedGeneValue( ValueType pValue, ValueType pMinValue, ValueType pMaxValue, float pMutationProbability, ValueType pMutationRange )
    : mValue( pValue )
    , mMinValue( pMinValue )
    , mMaxValue( pMaxValue )
    , mMutationProbability( pMutationProbability )
    , mMutationRange( pMutationRange )
{}
    
template<typename ValueType>
TypedGeneValue< ValueType >::~TypedGeneValue()
{}
    
template<typename ValueType>
TypedGeneValue<ValueType>*
TypedGeneValue< ValueType >::copy() const
{
    return new TypedGeneValue< ValueType >( mValue, mMinValue, mMaxValue, mMutationProbability, mMutationRange );
}
   
template<typename ValueType>
const ValueType&
TypedGeneValue< ValueType >::value() const
{
    return mValue;
}
        
template<typename ValueType>
const ValueType&
TypedGeneValue< ValueType >::minValue() const
{
    return mMinValue;
}
      
template<typename ValueType>
const ValueType&
TypedGeneValue< ValueType >::maxValue() const
{
    return mMaxValue;
}
        
template<typename ValueType>
float
TypedGeneValue< ValueType >::mutationProbability() const
{
    return mMutationProbability;
}
 
template<typename ValueType>
const ValueType&
TypedGeneValue< ValueType >::mutationRange() const
{
    return mMutationRange;
}
    
template< typename ValueType >
void
TypedGeneValue< ValueType >::setValue( const ValueType& pValue )
{
    mValue = pValue;
}
        
template< typename ValueType >
void
TypedGeneValue< ValueType >::setMinValue( const ValueType& pMinValue )
{
    mMinValue = pMinValue;
}
        
template< typename ValueType >
void
TypedGeneValue< ValueType >::setMaxValue( const ValueType& pMaxValue )
{
    mMaxValue = pMaxValue;
}
        
template< typename ValueType >
void
TypedGeneValue< ValueType >::setMutationProbability( float pMutationProbability )
{
    mMutationProbability = pMutationProbability;
}

template< typename ValueType >
void
TypedGeneValue< ValueType >::setMutationRange( const ValueType& pMutationRange )
{
    mMutationRange = pMutationRange;
}
        
template< typename ValueType >
void
TypedGeneValue< ValueType >::mutate()
{
    vis2::Math& math = vis2::Math::get();
    float randValue;
    
    randValue = math.random( 0.0, 1.0 );
    
    if( randValue >= mMutationProbability ) return;
    
    ValueType valueChange;
    ValueType mutationRange;
    
    //std::cout << "value " << mValue << " min " << mMinValue << " max " << mMaxValue << " range " << mMutationRange << "\n";
    
    float mutationDirection;
    if( mValue == mMinValue ) mutationDirection = 1.0;
    else if( mValue == mMaxValue ) mutationDirection = -1.0;
    else mutationDirection = math.random( -1.0, 1.0 );
    
    if( mutationDirection < 0.0 )
    {
        mutationRange = mValue - mMinValue;
        if( mutationRange > mMutationRange ) mutationRange = mMutationRange;
        valueChange = math.random<ValueType>( -mutationRange, 0 );
        
        //std::cout << "negDir range2 " << mutationRange << " change " << valueChange << "\n";
    }
    else if( mutationDirection > 0.0 )
    {
        mutationRange = mMaxValue - mValue;
        if( mutationRange > mMutationRange ) mutationRange = mMutationRange;
        valueChange = math.random<int>( 0, mutationRange );
        
        //std::cout << "posDir range2 " << mutationRange << " change " << valueChange << "\n";
    }
    
    //std::cout << "from value " << mValue;
    
    mValue += valueChange;
    
    if( mValue < mMinValue ) mValue = mMinValue;
    else if( mValue > mMaxValue ) mValue = mMaxValue;
    
    //std::cout << " to " << mValue << "\n";
}

        
template<typename ValueType>
void
TypedGeneValue< ValueType >::randomize()
{
    mValue = vis2::Math::get().random<ValueType>( mMinValue, mMaxValue );
}

template<typename ValueType>
TypedGeneValue< ValueType >::operator base::String() const
{
    return base::String( "%1" ).arg( mValue );
}
    
#pragma mark Chromosome implementation
    
template< typename GeneType >
Chromosome< GeneType >::Chromosome( int pStartGeneCount, float pRecombinationProbability, float pAssymRecomProbability )
    : mRecombinationProbability( pRecombinationProbability )
    , mAssymRecomProbability( pAssymRecomProbability )
{
    std::cout << "Chromosome< GeneType >::Chromosome( int pStartGeneCount, float pRecombinationProbability, float pAssymRecomProbability )\n";
    std::cout << "mAssymRecomProbability " << mAssymRecomProbability << "\n";
    
    for(int gI=0; gI<pStartGeneCount; ++gI)
    {
        mGenes.append( new GeneType() );
    }
}
        
template< typename GeneType >
Chromosome< GeneType >::Chromosome( const Chromosome< GeneType >& pChromosome )
    : mRecombinationProbability( pChromosome.mRecombinationProbability )
    , mAssymRecomProbability( pChromosome.mAssymRecomProbability )
{
    std::cout << "Chromosome< GeneType >::Chromosome( const Chromosome< GeneType >& pChromosome )\n";
    std::cout << "mAssymRecomProbability " << mAssymRecomProbability << "\n";
    
    int geneCount = pChromosome.mGenes.size();
    for(int gI=0; gI<geneCount; ++gI)
    {
        mGenes.append( new GeneType( *( pChromosome.mGenes[gI] ) ) );
    }
}
  
template< typename GeneType >
Chromosome< GeneType >::~Chromosome()
{
    clear();
}
        
template< typename GeneType >
const QVector< GeneType* >&
Chromosome< GeneType >::genes() const
{
    return mGenes;
}
    
template< typename GeneType >
float
Chromosome< GeneType >::recombinationProbability() const
{
    return mRecombinationProbability;
}
        
template< typename GeneType >
float
Chromosome< GeneType >::assymRecomProbability() const
{
    return mAssymRecomProbability;
}

template< typename GeneType >
void
Chromosome< GeneType >::addGene( const GeneType& pGene )
{
    mGenes.append( new GeneType( pGene ) );
}
  
template< typename GeneType >
void
Chromosome< GeneType >::clear()
{
    int geneCount = mGenes.size();
    for(int gI=0; gI<geneCount; ++gI) delete mGenes[gI];
    mGenes.clear();
}
    
template< typename GeneType >
void
Chromosome< GeneType >::reset( int pStartGeneCount, float pRecombinationProbability, float pAssymRecomProbability )
{
    std::cout << "Chromosome< GeneType >::reset( int pStartGeneCount, float pRecombinationProbability, float pAssymRecomProbability )\n";
    
    clear();
    
    mRecombinationProbability = pRecombinationProbability;
    mAssymRecomProbability = pAssymRecomProbability;
    
    std::cout << "mAssymRecomProbability " << mAssymRecomProbability << "\n";
    
    
    for(int gI=0; gI<pStartGeneCount; ++gI)
    {
        mGenes.append( new GeneType() );
    }
}
        
template< typename GeneType >
void
Chromosome< GeneType >::recombine( const Chromosome<GeneType>& pParent2Chromosome, Chromosome<GeneType>& pChildChromosome )
{
//    std::cout << "Chromosome< GeneType >::recombine begin\n";
    
    pChildChromosome.clear();
    
    int parent1GeneCount = mGenes.size();
    int parent2GeneCount = pParent2Chromosome.mGenes.size();
    
//    std::cout << "Chromosome: parent1 " << this << " parent2 " << &pParent2Chromosome << " child " << &pChildChromosome << "\n";
//    std::cout << "GeneCount: parent1 " << parent1GeneCount << " parent2 " << parent2GeneCount << " child " << pChildChromosome.mGenes.size() << "\n";
    
    vis2::Math& math = vis2::Math::get();
    float randValue;
    
    randValue = math.random( 0.0, 1.0 );
    
    float recombProb1 = mRecombinationProbability;
    float recombProb2 = pParent2Chromosome.mRecombinationProbability;
    float recombProb = recombProb1 < recombProb2 ? recombProb1 : recombProb2;
    
    float assymRecombProb1 = mAssymRecomProbability;
    float assymRecombProb2 = pParent2Chromosome.mAssymRecomProbability;
    float assymRecombProb = assymRecombProb1 < assymRecombProb2 ? assymRecombProb1 : assymRecombProb2;
    
    // debug
    assymRecombProb1 = 0.0;
    assymRecombProb2 = 0.0;
    assymRecombProb = 0.0;
    // debug
    
    //std::cout << "assymRecombProb1 " << assymRecombProb1 << " assymRecombProb2 " << assymRecombProb2 << " assymRecombProb " << assymRecombProb << "\n";
    
    if( randValue >= recombProb ) // no recombination, just copy chromosomes from parent 1 to child
    {
        for(int gI=0; gI<parent1GeneCount; ++gI) pChildChromosome.mGenes.append( new GeneType( *( mGenes[gI] ) ) );
    }
    else
    {
        randValue = math.random( 0.0, 1.0 );
        
        int parent1CrossoverPos, parent2CrossoverPos;
        
        if( randValue < assymRecombProb )
        {
            parent1CrossoverPos = math.random( 1, parent1GeneCount - 1 );
            parent2CrossoverPos = math.random( 1, parent2GeneCount - 1 );
        }
        else
        {
            parent1CrossoverPos = math.random( 1, parent1GeneCount < parent2GeneCount ? parent1GeneCount : parent2GeneCount );
            parent2CrossoverPos = parent1CrossoverPos;
        }
        
        //std::cout << "parent1 cross " << parent1CrossoverPos << " parent2 cross " << parent2CrossoverPos << "\n";
        
        // create child chromosome
        for(int gI=0; gI<parent1CrossoverPos; ++gI) pChildChromosome.mGenes.append( new GeneType( *( mGenes[gI] ) ) );
        for(int gI=parent2CrossoverPos; gI<parent2GeneCount; ++gI) pChildChromosome.mGenes.append( new GeneType( *( pParent2Chromosome.mGenes[gI] ) ) );
    }
    
//    std::cout << "GeneCount: parent1 " << mGenes.size() << " parent2 " << pParent2Chromosome.mGenes.size() << " child " << pChildChromosome.mGenes.size() << "\n";
//    
//    std::cout << "Chromosome< GeneType >::recombine end\n";
};
        
template< typename GeneType >
void
Chromosome< GeneType >::mutate()
{
    int geneCount = mGenes.size();
    for(int gI=0; gI<geneCount; ++gI) mGenes[gI]->mutate();
}
        
template< typename GeneType >
void
Chromosome< GeneType >::randomize()
{
    int geneCount = mGenes.size();
    for(int gI=0; gI<geneCount; ++gI) mGenes[gI]->randomize();
}
 
//template< typename GeneType >
//Chromosome< GeneType >*
//Chromosome< GeneType >::copy( const Chromosome< GeneType >& pParent2Chromosome )
//{
//    vis2::Math& math = vis2::Math::get();
//    float randValue;
//    
//    randValue = math.random( 0.0, 1.0 );
//    
//    if( randValue >= mRecombinationProbability ) return;
//
//    int geneCount = mGenes.size();
//    int geneCount2 = pParent2Chromosome.mGenes.size();
//    
//    int 
//    
//}
        
template< typename GeneType >
Chromosome< GeneType >::operator base::String() const
{
    base::String returnString;
    
    int geneCount = mGenes.size();
    
    returnString.append( base::String("GeneCount %1\n").arg( geneCount ) );
    for(int gI=0; gI<geneCount; ++gI) returnString.append( base::String("Gene %1:\n%2").arg(gI).arg( *mGenes[gI] ) );
    
    return returnString;
}
    
};

#endif
