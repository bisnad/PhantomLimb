/** \file field_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 9/5/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _field_simulation_h_
#define _field_simulation_h_

#include <iso_data/iso_data_singleton.h>
#include "vector_field.h"

namespace iso
{
	
#pragma mark FieldSimulation Definition

template<unsigned int FieldDim, unsigned int VectorDim > 
class FieldSimulation : public data::Singleton< FieldSimulation< FieldDim, VectorDim > >
{		
public:
    FieldSimulation();
	FieldSimulation( const vis2::Vector<FieldDim, unsigned int>& pFieldSize, const vis2::Vector<FieldDim, float>& pFieldMinPos, const vis2::Vector<FieldDim, float>& pFieldMaxPos );
	~FieldSimulation();
	
    const vis2::Vector< FieldDim, unsigned int >& size() const;
    const vis2::Vector< FieldDim, float >& minPos() const;
    const vis2::Vector< FieldDim, float >& maxPos() const;
    
	VectorField< FieldDim, VectorDim >& field();
	
    void setSize( const vis2::Vector<FieldDim, unsigned int>& pFieldSize );
    void setMinMaxPos( const vis2::Vector<FieldDim, float>& pFieldMinPos, const vis2::Vector<FieldDim, float>& pFieldMaxPos );
    
    vis2::Vector< FieldDim, float > value( const vis2::Vector< FieldDim, float >& pPosition ) const throw (vis2::VisException);
	void value( const vis2::Vector< FieldDim, float >& pPosition, vis2::Vector< VectorDim, float >& pValue ) const throw (vis2::VisException);
    
    void setValues( const vis2::Vector< VectorDim, float >& pValue );
	void setValue( const vis2::Vector< FieldDim, unsigned int >& pIndex, const vis2::Vector< VectorDim, float >& pValue ) throw (vis2::VisException);
	void setValue( const vis2::Vector< FieldDim, float >& pPosition, const vis2::Vector< FieldDim, float >& pMinRange, const vis2::Vector< FieldDim, float >& pMaxRange, vis2::Vector< VectorDim, float >& pValue ) throw (vis2::VisException);
	
	void diffuse( float pDiffuseValue );
	void decay( float pDecayValue );
	void flush();
	
protected:
	vis2::Vector< FieldDim, float > mFieldMinPos;
	vis2::Vector< FieldDim, float > mFieldMaxPos;
	
	VectorField< FieldDim, VectorDim > mWindField;
	VectorField< FieldDim, VectorDim > mBackupWindField;
};
	
#pragma mark FieldSimulation Implementation

template<unsigned int FieldDim, unsigned int VectorDim >
    FieldSimulation< FieldDim, VectorDim >::FieldSimulation()
    : mFieldMinPos( 0.0 )
    , mFieldMaxPos( 1.0 )
    , mWindField( vis2::Vector< FieldDim, unsigned int >( 10 )  )
    , mBackupWindField( vis2::Vector< FieldDim, unsigned int >( 10 )  ) 
{}
    
template<unsigned int FieldDim, unsigned int VectorDim >
FieldSimulation< FieldDim, VectorDim >::FieldSimulation( const vis2::Vector<FieldDim, unsigned int>& pFieldSize, const vis2::Vector<FieldDim, float>& pFieldMinPos, const vis2::Vector<FieldDim, float>& pFieldMaxPos )
	: mFieldMinPos( pFieldMinPos )
	, mFieldMaxPos( pFieldMaxPos )
	, mWindField( pFieldSize )
	, mBackupWindField( pFieldSize )
{}
	
template<unsigned int FieldDim, unsigned int VectorDim >
FieldSimulation< FieldDim, VectorDim >::~FieldSimulation()
{}
    
template<unsigned int FieldDim, unsigned int VectorDim >
const vis2::Vector< FieldDim, unsigned int >&
FieldSimulation< FieldDim, VectorDim >::size() const
{
    return mWindField.size();
}
 
template<unsigned int FieldDim, unsigned int VectorDim >
const vis2::Vector< FieldDim, float >&
FieldSimulation< FieldDim, VectorDim >::minPos() const
{
    return mFieldMinPos;
}
    
template<unsigned int FieldDim, unsigned int VectorDim >    
const vis2::Vector< FieldDim, float >&
FieldSimulation< FieldDim, VectorDim >::maxPos() const
{
    return mFieldMaxPos;
}

template<unsigned int FieldDim, unsigned int VectorDim >
VectorField< FieldDim, VectorDim >& 
FieldSimulation< FieldDim, VectorDim >::field()
{
	return mWindField;
}
    
template<unsigned int FieldDim, unsigned int VectorDim >
void
FieldSimulation< FieldDim, VectorDim >::setSize( const vis2::Vector<FieldDim, unsigned int>& pFieldSize )
{
    mWindField.setSize( pFieldSize );
    mBackupWindField.setSize( pFieldSize );
}

template<unsigned int FieldDim, unsigned int VectorDim >
void
FieldSimulation< FieldDim, VectorDim >::setMinMaxPos( const vis2::Vector<FieldDim, float>& pFieldMinPos, const vis2::Vector<FieldDim, float>& pFieldMaxPos )
{
    mFieldMinPos = pFieldMinPos;
    mFieldMaxPos = pFieldMaxPos;
}
    
template<unsigned int FieldDim, unsigned int VectorDim >
vis2::Vector< FieldDim, float >
FieldSimulation< FieldDim, VectorDim >::value( const vis2::Vector< FieldDim, float >& pPosition ) const throw (vis2::VisException)
{
    vis2::Vector< FieldDim, float > position = pPosition;
    for(int d=0; d<FieldDim; ++d)
    {
        position.m[d] -= mFieldMinPos.m[d];
        position.m[d] /= ( mFieldMaxPos.m[d] - mFieldMinPos.m[d] );
        if( position.m[d] < 0.0 ) position.m[d] = 0.0;
        else if( position.m[d] > 1.0 ) position.m[d] = 1.0;
    }
    
	try
	{
		return mWindField.vector( position );
	}
	catch( vis2::VisException )
	{
		throw;
	}
}
	
template<unsigned int FieldDim, unsigned int VectorDim >
void 
FieldSimulation< FieldDim, VectorDim >::value( const vis2::Vector< FieldDim, float >& pPosition, vis2::Vector< VectorDim, float >& pValue ) const throw (vis2::VisException)
{
    vis2::Vector< FieldDim, float > position = pPosition;
    for(int d=0; d<FieldDim; ++d)
    {
        position.m[d] -= mFieldMinPos.m[d];
        position.m[d] /= ( mFieldMaxPos.m[d] - mFieldMinPos.m[d] );
        if( position.m[d] < 0.0 ) position.m[d] = 0.0;
        else if( position.m[d] > 1.0 ) position.m[d] = 1.0;
    }
    
    //std::cout << "value position " << position << "\n";
    
	try
	{
		pValue = mWindField.vector( position );
	}
	catch( vis2::VisException )
	{
		throw;
	}
}
 
template<unsigned int FieldDim, unsigned int VectorDim >
void
FieldSimulation< FieldDim, VectorDim >::setValues( const vis2::Vector< VectorDim, float >& pValue )
{
    mBackupWindField.set( pValue );
}

template<unsigned int FieldDim, unsigned int VectorDim >
void 
FieldSimulation< FieldDim, VectorDim >::setValue( const vis2::Vector< FieldDim, unsigned int >& pIndex, const vis2::Vector< VectorDim, float >& pValue ) throw (vis2::VisException)
{
	try
	{
		mBackupWindField.set( pIndex, pValue );
	}
	catch( vis2::VisException )
	{
		throw;
	}
}

template<unsigned int FieldDim, unsigned int VectorDim >
void 
FieldSimulation< FieldDim, VectorDim >::setValue( const vis2::Vector< FieldDim, float >& pPosition, const vis2::Vector< FieldDim, float >& pMinRange, const vis2::Vector< FieldDim, float >& pMaxRange, vis2::Vector< VectorDim, float >& pValue ) throw (vis2::VisException)
{
	// TODO
}

template<unsigned int FieldDim, unsigned int VectorDim >
void 
FieldSimulation< FieldDim, VectorDim >::diffuse( float pDiffuseValue )
{
	vis2::Array< vis2::Vector< VectorDim, float> >& vectors = mWindField.vectors();
	vis2::Array< vis2::Vector< VectorDim, float> >& backupVectors = mBackupWindField.vectors();

	unsigned int vectorCount = vectors.size();
	unsigned int neighborCount = mWindField.neighborCount();
	const vis2::Array< unsigned int >& neighborIndices = mWindField.neighborIndices();
	vis2::Vector< VectorDim, float > diffuseVector;
    
    //std::cout << "vectorCount " << vectorCount << " neighborCount " << neighborCount << " neighborIndexCount " << neighborIndices.size() << "\n";
	
	for(int vI=0, nI=0; vI<vectorCount; ++vI)
	{        
		for(int nnI=0; nnI < neighborCount; ++nnI, ++nI)
		{
            //std::cout << "vI " << vI << " nI " << nI << " nnI " << nnI << " valI " << backupVectors[ vI ] << " valnI " << vectors[ neighborIndices[ nI ] ] << "\n";
            
            backupVectors[ vI ] += vectors[ neighborIndices[ nI ] ] * pDiffuseValue;
            
//			diffuseVector = ( vectors[ vI ] - vectors[ neighborIndices[ nnI ] ] ) * pDiffuseValue;
//			
//			backupVectors[ neighborIndices[ nnI ] ] += diffuseVector;
//			backupVectors[ vI ] -= diffuseVector;
		}
        
        
        backupVectors[ vI ] -= vectors[ vI ] * pDiffuseValue * static_cast<float>( mWindField.neighborCount() );
	}
}

template<unsigned int FieldDim, unsigned int VectorDim >
void 
FieldSimulation< FieldDim, VectorDim >::decay( float pDecayValue )
{
	vis2::Array< vis2::Vector< VectorDim, float> >& vectors = mWindField.vectors();
	vis2::Array< vis2::Vector< VectorDim, float> >& backupVectors = mBackupWindField.vectors();
	
	unsigned int vectorCount = vectors.size();
	
	float _decayValue = 1.0 - pDecayValue;
	
	for(int vI=0, nI; vI<vectorCount; ++vI)
	{
		backupVectors[ vI ] = vectors[ vI ] * _decayValue;
	}
}
	
	
template<unsigned int FieldDim, unsigned int VectorDim >
void 
FieldSimulation< FieldDim, VectorDim >::flush()
{
	mWindField = mBackupWindField;
}
	
};

#endif
