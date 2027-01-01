/** \file math_tools.h
*/

#ifndef _math_tools_h_
#define _math_tools_h_

#include <iostream>
#include <iso_data/iso_data_singleton.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{

class MathTools : public data::Singleton< MathTools >
{
public:
    MathTools();
    ~MathTools();
    
    vis2::Vector3f rel2absDirection( const vis2::Vector3f& pPrevDirection, const vis2::Vector3f& pDirection );
    vis2::Vector3f abs2relDirection( const vis2::Vector3f& pPrevDirection, const vis2::Vector3f& pDirection );
    
protected:
    static const vis2::Vector3f sRefDir;
};

};

#endif
