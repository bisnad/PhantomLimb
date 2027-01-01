/** \file vector_field.h
 *  Plant
 *
 *  Created by Daniel Bisig on 9/5/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _vector_field_h_
#define _vector_field_h_

#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_array.h>
#include <iso_visual2/iso_vis_exception.h>

namespace iso
{
	
#pragma mark AbstractVectorField Definition
	
class AbstractVectorField
{
public:
	AbstractVectorField();
	virtual ~AbstractVectorField();
	
	virtual unsigned int fieldDim() const = 0;
	virtual unsigned int vectorDim() const = 0;
	virtual operator base::String() const = 0;
};

#pragma mark VectorField Definition

template< unsigned int FieldDim, unsigned int VectorDim >
class VectorField : public AbstractVectorField
{
public:
	VectorField( const vis2::Vector<FieldDim, unsigned int>& pFieldSize );
	VectorField( const VectorField<FieldDim, VectorDim>& pVectorField );
	~VectorField();
    
    void setSize( const vis2::Vector<FieldDim, unsigned int>& pFieldSize );
	
	const VectorField<FieldDim, VectorDim>& operator=( const VectorField<FieldDim, VectorDim>& pVectorField );
    
	unsigned int fieldDim() const;
	unsigned int vectorDim() const;
	const vis2::Vector< FieldDim, unsigned int >& size() const;
	const vis2::Array< vis2::Vector< VectorDim, float> >& vectors() const; 
	vis2::Array< vis2::Vector< VectorDim, float> >& vectors();

	const vis2::Vector<VectorDim, float>& vector( unsigned int pIndex ) const throw ( vis2::VisException );
	vis2::Vector<VectorDim, float>& vector( unsigned int pIndex ) throw ( vis2::VisException );
	const vis2::Vector<VectorDim, float>& vector( const vis2::Vector< FieldDim, unsigned int>& pIndex ) const throw ( vis2::VisException );
    vis2::Vector<VectorDim, float>& vector( const vis2::Vector< FieldDim, unsigned int>& pIndex ) throw ( vis2::VisException );
    vis2::Vector<VectorDim, float> vector( const vis2::Vector< FieldDim, float>& pIndex ) const throw ( vis2::VisException );
	
    void set( const vis2::Vector< VectorDim, float >& pVector );
	void set( unsigned int pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException );
	void set( const vis2::Vector< FieldDim, unsigned int >& pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException );

	void add( unsigned int pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException );
	void add( const vis2::Vector< FieldDim, unsigned int >& pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException );
	void add( const vis2::Vector< FieldDim, float>& pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException );
	
	operator base::String() const;

	friend std::ostream& operator << ( std::ostream& pOstream, const VectorField<FieldDim, VectorDim>& pVectorField)
    {
		pOstream << base::String( pVectorField ).toStdString();
		return pOstream;
    }; 
	
	unsigned int neighborCount() const;
	const vis2::Array< unsigned int >& neighborIndices() const; 
	
protected:
	unsigned int mVectorCount;
	vis2::Vector< FieldDim, unsigned int > mSize;
	vis2::Array< vis2::Vector< VectorDim, float> > mVectors;

	unsigned int _mCellCount;
	unsigned int _mCellVertexCount;
	unsigned int _mNeighborCount;
	vis2::Vector< FieldDim, unsigned int > _mVectorIndexOffset;
	vis2::Vector< FieldDim, unsigned int > _mCellIndexOffset;
	vis2::Array< unsigned int > _mNeighborIndices; // for simple Van Neumann Neighborhood
	vis2::Array< unsigned int > _mInterpolIndices;
	vis2::Array< float > _mInterpolSigns;
	
    void setup();
	void calcNeighborIndices();
	void calcInterpolIndices();
	inline unsigned int scalarIndex( const vis2::Vector<FieldDim, unsigned int>& pVectorIndex ) const throw ( vis2::VisException );

};	
	
#pragma mark VectorField Implementation
	
template< unsigned int FieldDim, unsigned int VectorDim >
VectorField< FieldDim, VectorDim >::VectorField( const vis2::Vector<FieldDim, unsigned int>& pFieldSize )
	: AbstractVectorField()
	, mSize( pFieldSize )
	, _mInterpolSigns( powf( 2.0, static_cast<float>( FieldDim ) ) )
{
    setup();
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
VectorField< FieldDim, VectorDim >::VectorField( const VectorField<FieldDim, VectorDim>& pVectorField )
: AbstractVectorField()
, mVectorCount( pVectorField.mVectorCount )
, mSize( pVectorField.mSize )
, mVectors( pVectorField.mVectors )
, _mCellCount( pVectorField._mCellCount )
, _mCellVertexCount( pVectorField._mCellVertexCount )
, _mNeighborCount( pVectorField._mNeighborCount )
, _mVectorIndexOffset( pVectorField._mVectorIndexOffset )
, _mCellIndexOffset( pVectorField._mCellIndexOffset )
, _mNeighborIndices( pVectorField._mNeighborIndices )
, _mInterpolIndices( pVectorField._mInterpolIndices )
, _mInterpolSigns( pVectorField._mInterpolSigns )
{}
	
template< unsigned int FieldDim, unsigned int VectorDim >
VectorField< FieldDim, VectorDim >::~VectorField()
{}
	
template< unsigned int FieldDim, unsigned int VectorDim >
void 
VectorField< FieldDim, VectorDim >::calcNeighborIndices()
{
	int vectorCount = mVectors.size();
	int neighborVectorCount = vectorCount * _mNeighborCount;
	_mNeighborIndices.setSize( neighborVectorCount );
		
	int neighborIndex = 0;
	vis2::Vector<FieldDim, int> runningVectorIndex, runningNeighborVectorIndex;
	
	while( neighborIndex < neighborVectorCount )
	{
		for(runningVectorIndex.m[0]=0; runningVectorIndex.m[0]<mSize.m[0]; ++runningVectorIndex.m[0])
		{
			//std::cout << "runningVectorIndex " << runningVectorIndex << " runningIndex " << scalarIndex( runningVectorIndex ) << "\n";
			
			for(int d=0; d<FieldDim; ++d)
			{
                //std::cout << "d " << d << " size " << mSize.m[d] << "\n";
                
				//std::cout << "d " << d << " size " << mSize.m[d] << " - " << runningVectorIndex.m[d] - 1 << " mod " << ( runningVectorIndex.m[d] - 1 + mSize.m[d] ) % mSize.m[d] << "\n";
				
				runningNeighborVectorIndex.m[d] = ( runningVectorIndex.m[d] + mSize.m[d] - 1 ) % mSize.m[d];
				
				_mNeighborIndices[ neighborIndex++ ] = scalarIndex( runningNeighborVectorIndex );
				
				//std::cout << "runningNeighborVectorIndex " << runningNeighborVectorIndex << " neighborIndex " << neighborIndex << " runningNeighborScalarIndex " << scalarIndex( runningNeighborVectorIndex ) << "\n";
				
				runningNeighborVectorIndex.m[d] = ( runningVectorIndex.m[d] + 1 ) % mSize.m[d];
				_mNeighborIndices[ neighborIndex++ ] = scalarIndex( runningNeighborVectorIndex );				
				
				//std::cout << "runningNeighborVectorIndex " << runningNeighborVectorIndex << " neighborIndex " << neighborIndex << " runningNeighborScalarIndex " << scalarIndex( runningNeighborVectorIndex ) << "\n";
				
				runningNeighborVectorIndex.m[d] = runningVectorIndex.m[d];
			}
			
			//std::cout << "\n";
		}
		
		for(int d=0; d<FieldDim; ++d)
		{
			if( runningVectorIndex.m[d] >= mSize.m[d] )
			{
				runningVectorIndex.m[d] = 0;
				runningVectorIndex.m[d + 1] += 1; 
				//runningNeighborVectorIndex.m[d + 1] += 1;
			}
            
            runningNeighborVectorIndex.m[d] = runningVectorIndex.m[d];
		}
	}
	
//	// debug begin
//	std::cout << "neighbor Indices:\n";
//	for(int vI=0, nI=0; vI<vectorCount; ++vI)
//	{
//		std::cout << "vI " << vI << " n: ";
//		
//		for(int n=0; n<_mNeighborCount; ++n, ++nI)
//		{
//			std::cout << _mNeighborIndices[nI] << " ";
//		}
//		std::cout << "\n";
//	}
//	// debug done
}
	
template< unsigned int FieldDim, unsigned int VectorDim >	
void
VectorField< FieldDim, VectorDim >::setup()
{
 	mVectorCount = 1;
	for(int d=0; d<FieldDim; ++d)
	{
		mVectorCount *= mSize[d];
		_mVectorIndexOffset[d] = 1;
		
		for(unsigned int dd=0; dd<d; ++dd) _mVectorIndexOffset[d] *= mSize[dd];
	}
	
	mVectors.setSize( mVectorCount );
	for(int vI=0; vI<mVectorCount; ++vI) mVectors[vI] = vis2::Vector< VectorDim, float >( 0.0 );
	
	_mCellVertexCount = static_cast<int>( pow( static_cast<float>( 2 ), static_cast<float>( FieldDim ) ) );
	_mCellCount = 1;
	_mNeighborCount = 0;
	_mInterpolSigns[0] = 1.0;
	for(int d=0, range=1; d<FieldDim; ++d, range *= 2)
	{
		_mCellCount *= mSize.m[d] - 1;
		_mCellIndexOffset[d] = 1;
		
		for(unsigned int dd=0; dd<d; ++dd) _mCellIndexOffset[d] *= mSize[dd] - 1;
		for(int r=0; r<range; ++r) _mInterpolSigns[r + range] = _mInterpolSigns[r] * -1.0;
		
		_mNeighborCount += 2;
	}
	
    //	std::cout << "_mInterpolSigns " << _mInterpolSigns << "\n";
	
	calcNeighborIndices();
	calcInterpolIndices();
    
//    std::cout << "vectorCount " << mVectorCount << "\n";
//    for(int i=0; i<_mNeighborIndices.size(); ++i) if( _mNeighborIndices[i] >= mVectorCount )
//    {
//        std::cout << "nI " << i << " exceeds vectorCount " << "\n";
//    }
}
        
template< unsigned int FieldDim, unsigned int VectorDim >	
void 
VectorField< FieldDim, VectorDim >::calcInterpolIndices()
{
    //std::cout << "calcInterpolIndices: cellCount " << _mCellCount << " cellVertexCount " << _mCellVertexCount << "\n";
    
	_mInterpolIndices.setSize( _mCellCount * _mCellVertexCount );
	
	//std::cout << "fieldSize " << mSize << "\n"; 
	//std::cout << "_mCellVertexCount " << _mCellVertexCount << "\n"; 
	//std::cout << "_mCellCount " << _mCellCount << "\n"; 
	
	int interpolIndex = 0;
	vis2::Vector<FieldDim, unsigned int> runningVectorIndex, runningSubVectorIndex, runningInterpolVectorIndex;
	
	while( runningVectorIndex.m[ FieldDim - 1 ] < mSize.m[ FieldDim - 1 ] - 1 )
	{
		for(runningVectorIndex.m[0]=0; runningVectorIndex.m[0]<mSize.m[0] - 1; ++runningVectorIndex.m[0])
		{
			//std::cout << "runningVectorIndex " << runningVectorIndex << " runningIndex " << scalarIndex( runningVectorIndex ) << "\n";
			
			runningSubVectorIndex = 0;
			
			while( runningSubVectorIndex.m[ FieldDim - 1 ] < 2 )
			{
				for(runningSubVectorIndex.m[0]=0; runningSubVectorIndex.m[0]<2; ++runningSubVectorIndex.m[0], ++interpolIndex)
				{
					//std::cout << "runningSubVectorIndex " << runningSubVectorIndex << " runningInterpolVectorIndex " << runningVectorIndex + runningSubVectorIndex << "\n";
				
					_mInterpolIndices[ interpolIndex ] = scalarIndex( runningVectorIndex + runningSubVectorIndex );
					
					//std::cout << "interpolIndex " << interpolIndex << " _mInterpolIndices " << _mInterpolIndices[ interpolIndex ] << "\n";
				}
			
				for(int d=0; d<FieldDim-1; ++d)
				{
					if( runningSubVectorIndex.m[d] >= 2 )
					{
						runningSubVectorIndex.m[d] = 0;
						runningSubVectorIndex.m[d + 1] += 1; 
					}
				}
			}
		}
		
		for(int d=0; d<FieldDim-1; ++d)
		{
			if( runningVectorIndex.m[d] >= mSize.m[d] - 1 )
			{
				runningVectorIndex.m[d] = 0;
				runningVectorIndex.m[d + 1] += 1; 
			}
		}
	}
	
//	// debug begin
//	std::cout << "interpol Indices:\n";
//	for(int cI=0, cvI=0; cI<_mCellCount; ++cI)
//	{
//		std::cout << "cI " << cI << " n: ";
//		
//		for(int v=0; v<_mCellVertexCount; ++v, ++cvI)
//		{
//			std::cout << _mInterpolIndices[cvI] << " ";
//		}
//		std::cout << "\n";
//	}
//	// debug done
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
const VectorField<FieldDim, VectorDim>& 
VectorField< FieldDim, VectorDim >::operator=( const VectorField<FieldDim, VectorDim>& pVectorField )
{
	if( mVectorCount != pVectorField.mVectorCount ) mVectors.setSize( pVectorField.mVectorCount );
	mVectorCount = pVectorField.mVectorCount;
	mSize = pVectorField.mSize;
	mVectors = pVectorField.mVectors;
	_mVectorIndexOffset = pVectorField._mVectorIndexOffset;
	
	_mCellCount = pVectorField._mCellCount;
	_mCellVertexCount = pVectorField._mCellVertexCount;
	_mNeighborCount = pVectorField._mNeighborCount;
	_mVectorIndexOffset = pVectorField._mVectorIndexOffset;
	_mCellIndexOffset = pVectorField._mCellIndexOffset;
	if( _mNeighborIndices.size() != pVectorField._mNeighborIndices.size() ) _mNeighborIndices.setSize( pVectorField._mNeighborIndices.size() );
	_mNeighborIndices = pVectorField._mNeighborIndices;
	if( _mInterpolIndices.size() != pVectorField._mInterpolIndices.size() ) _mInterpolIndices.setSize( pVectorField._mInterpolIndices.size() );
	_mInterpolIndices = pVectorField._mInterpolIndices;	
	_mInterpolSigns = pVectorField._mInterpolSigns;
}
  
template< unsigned int FieldDim, unsigned int VectorDim >
void
VectorField< FieldDim, VectorDim >::setSize( const vis2::Vector<FieldDim, unsigned int>& pFieldSize )
{
    mSize = pFieldSize;
        
    setup();
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
unsigned int 
VectorField< FieldDim, VectorDim >::fieldDim() const
{
	return FieldDim;
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
unsigned int 
VectorField< FieldDim, VectorDim >::vectorDim() const
{
	return VectorDim;
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
const vis2::Vector< FieldDim, unsigned int >& 
VectorField< FieldDim, VectorDim >::size() const
{
	return mSize;
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
const vis2::Array< vis2::Vector< VectorDim, float> >& 
VectorField< FieldDim, VectorDim >::vectors() const
{
	return mVectors;
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
vis2::Array< vis2::Vector< VectorDim, float> >& 
VectorField< FieldDim, VectorDim >::vectors()
{
	return mVectors;
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
const vis2::Vector<VectorDim, float>& 
VectorField< FieldDim, VectorDim >::vector( unsigned int pIndex ) const throw ( vis2::VisException )
{
	try
	{
		return mVectors[ pIndex ];
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}

template< unsigned int FieldDim, unsigned int VectorDim >
vis2::Vector<VectorDim, float>& 
VectorField< FieldDim, VectorDim >::vector( unsigned int pIndex ) throw ( vis2::VisException )
{
	try
	{
		return mVectors[ pIndex ];
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}

template< unsigned int FieldDim, unsigned int VectorDim >
const vis2::Vector<VectorDim, float>& 
VectorField< FieldDim, VectorDim >::vector( const vis2::Vector< FieldDim, unsigned int>& pIndex ) const throw(vis2::VisException)
{
	try
	{
		return mVectors[ scalarIndex( pIndex ) ];
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}

template< unsigned int FieldDim, unsigned int VectorDim >
vis2::Vector<VectorDim, float>& 
VectorField< FieldDim, VectorDim >::vector( const vis2::Vector< FieldDim, unsigned int>& pIndex ) throw(vis2::VisException)
{
	try
	{
		return mVectors[ scalarIndex( pIndex ) ];
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
vis2::Vector<VectorDim, float> 
VectorField< FieldDim, VectorDim >::vector( const vis2::Vector< FieldDim, float>& pIndex ) const throw(vis2::VisException)
{
    //std::cout << "VectorField< FieldDim, VectorDim >::vector begin\n";
    
 	vis2::Vector< VectorDim, float > resultVector( 0.0 );
	
	try 
	{
		for(int d=0; d<FieldDim; ++d)
		{
			if( pIndex.m[d] < 0.0 || pIndex.m[d] >= mSize.m[d] ) return resultVector;
		}
		
		int cellIndex = 0;
		vis2::Vector< FieldDim, float > interpolScale;
		for(int d = 0; d < FieldDim; ++d) 
		{
			cellIndex += static_cast<int>( pIndex.m[d] ) * _mCellIndexOffset.m[d];
			interpolScale.m[d] = 1.0 - pIndex.m[d] + floor( pIndex.m[d] );
		}
		
//		std::cout << "cellIndex " << cellIndex << "\n";
		
		cellIndex *= _mCellVertexCount;
		
//		std::cout << "cellVertices:\n";
//		
//		for(int cvI=0; cvI<_mCellVertexCount; ++cvI)
//		{
//			std::cout << _mInterpolIndices[ cellIndex + cvI ] << " : " << mVectors[ _mInterpolIndices[ cellIndex + cvI ] ] << "\n";
//		}
//		std::cout << "\n";
		
		float scale;
		float interpolSub[ FieldDim ];
		for(int d=0; d<FieldDim; ++d) interpolSub[d] = 0;
        
		for(int cvI=0; cvI<_mCellVertexCount; ++cvI)
		{
//			std::cout << "cvI " << cvI << " vertexIndex " << _mInterpolIndices[ cellIndex + cvI ] << " vertex " << mVectors[ _mInterpolIndices[ cellIndex + cvI ] ] << "\n";
			
//			std::cout << "interpolSub: ";
//			for(int d=0; d<FieldDim; ++d) std::cout << interpolSub[d] << " ";
//			std::cout << "\n";
			
			scale = _mInterpolSigns[cvI];
			
//			std::cout << _mInterpolSigns[cvI];
			
			for(int d=0; d<FieldDim; ++d)
			{
				scale *= ( interpolScale[d] - interpolSub[d] );
				
//				std::cout << " * ( " << interpolScale[d];
//				if( interpolSub[d] == 1.0 ) std::cout << " - " << interpolSub[d];
//								
//				std::cout << " ) ";
			}
            
//			std::cout << "\n";
//			std::cout << "totalScale " << scale << "\n";
 			
			resultVector +=  mVectors[ _mInterpolIndices[ cellIndex + cvI ] ] * scale;
			
//			std::cout << "resultVector " << resultVector << "\n";
		
			interpolSub[0] += 1.0;
			
			for( int d=0; d<FieldDim - 1; ++d )
			{
				if( interpolSub[d] > 1.0 ) 
				{
					interpolSub[d] = 0.0;
					interpolSub[d + 1] += 1.0;
				}
			}
		}
		
//		std::cout << "total result Vector " << resultVector << "\n";
		
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
    
    //std::cout << "VectorField< FieldDim, VectorDim >::vector end\n";
	
	return resultVector;
}
 
template< unsigned int FieldDim, unsigned int VectorDim >
void
VectorField< FieldDim, VectorDim >::set( const vis2::Vector< VectorDim, float >& pVector )
{
    for(int vI=0; vI<mVectorCount; ++vI)
    {
        mVectors[vI] = pVector;
    }
}
	
template< unsigned int FieldDim, unsigned int VectorDim >	
void 
VectorField< FieldDim, VectorDim >::set( unsigned int pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException )
{
	try
	{
		mVectors[ pIndex ] = pVector;
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}
	

template< unsigned int FieldDim, unsigned int VectorDim >	
void 
VectorField< FieldDim, VectorDim >::set( const vis2::Vector< FieldDim, unsigned int >& pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException )
{
	try
	{
		mVectors[ scalarIndex( pIndex ) ] = pVector;
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
void 
VectorField< FieldDim, VectorDim >::add( unsigned int pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException )
{
	try
	{
		mVectors[ pIndex ] += pVector;
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
void 
VectorField< FieldDim, VectorDim >::add( const vis2::Vector< FieldDim, unsigned int >& pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException )
{
	try
	{
		mVectors[ scalarIndex( pIndex ) ] += pVector;
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}

template< unsigned int FieldDim, unsigned int VectorDim >	
void 
VectorField< FieldDim, VectorDim >::add( const vis2::Vector< FieldDim, float>& pIndex, const vis2::Vector< VectorDim, float >& pVector ) throw ( vis2::VisException )
{
//	std::cout << "VectorField::vector index " << pIndex << "\n";
	
	try 
	{
		for(int d=0; d<FieldDim; ++d)
		{
			if( pIndex.m[d] < 0.0 || pIndex.m[d] >= mSize.m[d] ) return;
		}
		
		int cellIndex = 0;
		vis2::Vector< FieldDim, float > interpolScale;
		for(int d = 0; d < FieldDim; ++d) 
		{
			cellIndex += static_cast<int>( pIndex.m[d] ) * _mCellIndexOffset.m[d];
			interpolScale.m[d] = 1.0 - pIndex.m[d] + floor( pIndex.m[d] );
		}
		
		//		std::cout << "cellIndex " << cellIndex << "\n";
		
		cellIndex *= _mCellVertexCount;
		
		//		std::cout << "cellVertices:\n";
		//		
		//		for(int cvI=0; cvI<_mCellVertexCount; ++cvI)
		//		{
		//			std::cout << _mInterpolIndices[ cellIndex + cvI ] << " : " << mVectors[ _mInterpolIndices[ cellIndex + cvI ] ] << "\n";
		//		}
		//		std::cout << "\n";
		
		
		float scale;
		float interpolSub[ FieldDim ];
		for(int d=0; d<FieldDim; ++d) interpolSub[d] = 0;
		
		for(int cvI=0; cvI<_mCellVertexCount; ++cvI)
		{
			//			std::cout << "cvI " << cvI << " vertexIndex " << _mInterpolIndices[ cellIndex + cvI ] << " vertex " << mVectors[ _mInterpolIndices[ cellIndex + cvI ] ] << "\n";
			
			//			std::cout << "interpolSub: ";
			//			for(int d=0; d<FieldDim; ++d) std::cout << interpolSub[d] << " ";
			//			std::cout << "\n";
			
			scale = _mInterpolSigns[cvI];
			
			//			std::cout << _mInterpolSigns[cvI];
			
			for(int d=0; d<FieldDim; ++d)
			{
				scale *= ( interpolScale[d] - interpolSub[d] );
				
				//				std::cout << " * ( " << interpolScale[d];
				//				if( interpolSub[d] == 1.0 ) std::cout << " - " << interpolSub[d];
				//								
				//				std::cout << " ) ";
			}
			//			std::cout << "\n";
			//			std::cout << "totalScale " << scale << "\n";
			
			mVectors[ _mInterpolIndices[ cellIndex + cvI ] ] += pVector * scale;
			
			//			std::cout << "resultVector " << resultVector << "\n";
			
			interpolSub[0] += 1.0;
			
			for( int d=0; d<FieldDim - 1; ++d )
			{
				if( interpolSub[d] > 1.0 ) 
				{
					interpolSub[d] = 0.0;
					interpolSub[d + 1] += 1.0;
				}
			}
		}
		
		//		std::cout << "total result Vector " << resultVector << "\n";
		
	}
	catch( vis2::VisException& e )
	{
		throw;
	}
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
unsigned int 
VectorField< FieldDim, VectorDim >::scalarIndex( const vis2::Vector<FieldDim, unsigned int>& pVectorIndex ) const throw ( vis2::VisException )
{
	try
	{
		unsigned int sIndex = 0;
		for(int d = 0; d < FieldDim; ++d) sIndex += pVectorIndex[d] * _mVectorIndexOffset[d];
		return sIndex;	
	}
	catch( vis2::VisException& e)
	{
		throw;
	}
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
VectorField< FieldDim, VectorDim >::operator base::String() const
{
	base::String returnString;
	returnString.append( base::String("fieldSize: %1\n").arg( mSize ) );
	
	vis2::Vector<FieldDim, unsigned int> runningVectorIndex;
	runningVectorIndex = 0;
	unsigned int runningScalarIndex = 0;
	
	while( runningVectorIndex.m[ FieldDim - 1 ] < mSize.m[ FieldDim - 1 ] )
	{
		for(runningVectorIndex.m[0]=0; runningVectorIndex.m[0]<mSize.m[0]; ++runningVectorIndex.m[0], ++runningScalarIndex)
		{
			returnString.append( base::String("%1 : %2 : %3\n" ).arg( runningScalarIndex ).arg( runningVectorIndex ).arg( mVectors[ runningScalarIndex ] ) );
		}
		
		for(int d=0; d<FieldDim-1; ++d)
		{
			if( runningVectorIndex.m[d] >= mSize.m[d] )
			{
				runningVectorIndex.m[d] = 0;
				runningVectorIndex.m[d + 1] += 1; 
			}
		}
	}
	
	return returnString;
}	
	
template< unsigned int FieldDim, unsigned int VectorDim >
unsigned int 
VectorField< FieldDim, VectorDim >::neighborCount() const
{
	return _mNeighborCount;
}
	
template< unsigned int FieldDim, unsigned int VectorDim >
const vis2::Array< unsigned int >& 
VectorField< FieldDim, VectorDim >::neighborIndices() const
{
	return _mNeighborIndices;
}
	
};

#endif
