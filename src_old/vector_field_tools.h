/** \file vector_field_tools.h
 *  Plant
 *
 *  Created by Daniel Bisig on 9/5/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _vector_field_tools_h_
#define _vector_field_tools_h_

#include <iso_data/iso_data_singleton.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_exception.h>

namespace iso
{

class VectorFieldTools : public data::Singleton< VectorFieldTools >
{
public:
	VectorFieldTools();
	~VectorFieldTools();
	
//	template< unsigned int FieldDim > inline unsigned int scalarIndex( const vis2::Vector<FieldDim, unsigned int>& pFieldSize, const vis2::Vector<FieldDim, unsigned int>& pVectorIndex ) const throw ( vis2::VisException );
	
protected:
};

//template< unsigned int FieldDim > 
//inline 
//unsigned int 
//VectorFieldTools::scalarIndex( const vis2::Vector<FieldDim, unsigned int>& pFieldSize, const vis2::Vector<FieldDim, unsigned int>& pVectorIndex ) const throw ( vis2::VisException )
//{	
//	unsigned int index = 0;
//	for(int d = 0; d < dim; ++d) index += pIndex[d] * mIndexOffset[d];
//	return index;	
//}
	
};

#endif