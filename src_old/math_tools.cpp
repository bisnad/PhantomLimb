/** \file math_tools.cpp
*/

#include "math_tools.h"
#include <iso_visual2/iso_vis_math_matrix.h>
#include <iso_visual2/iso_vis_math_quaternion.h>

using namespace iso;

const vis2::Vector3f MathTools::sRefDir = vis2::Vector3f(1.0, 0.0, 0.0);
//const vis2::Vector3f MathTools::sRefDir = vis2::Vector3f(0.0, 0.0, 1.0);
//const vis2::Vector3f MathTools::sRefDir = vis2::Vector3f(0.0, 1.0, 0.0);

MathTools::MathTools()
{}

MathTools::~MathTools()
{}

vis2::Vector3f
MathTools::rel2absDirection( const vis2::Vector3f& pPrevDirection, const vis2::Vector3f& pDirection )
{
    vis2::Quaternionf worldRefDir2WorldPrevSpringDirQuat( sRefDir, pPrevDirection );
    worldRefDir2WorldPrevSpringDirQuat.normalise();
    
    return pDirection * worldRefDir2WorldPrevSpringDirQuat;
}

vis2::Vector3f
MathTools::abs2relDirection( const vis2::Vector3f& pPrevDirection, const vis2::Vector3f& pDirection )
{
    vis2::Quaternionf worldRefDir2WorldPrevSpringDirQuat( pPrevDirection, sRefDir );
    worldRefDir2WorldPrevSpringDirQuat.normalise();
    
    return pDirection * worldRefDir2WorldPrevSpringDirQuat;
}