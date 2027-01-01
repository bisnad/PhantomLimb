/** \file dab_pl_math_tools.cpp
*/

#include "dab_pl_math_tools.h"

#include <cmath>

using namespace dab;
using namespace dab::pl;

Eigen::Quaternionf
MathTools::refToDirection(const Vectorf<3>& pDirection)
{
    // normalized() corrects the rounding error that FromTwoVectors has for nearly opposite vectors
    return Eigen::Quaternionf::FromTwoVectors(MathTools::refDir(), pDirection).normalized();
}

Eigen::Quaternionf
MathTools::refToPlanarDirection(const Vectorf<3>& pDirection)
{
    return Eigen::Quaternionf(Eigen::AngleAxisf(std::atan2(pDirection.y(), pDirection.x()), Vectorf<3>::UnitZ()));
}

Vectorf<3>
MathTools::rel2absDirection(const Vectorf<3>& pPrevDirection, const Vectorf<3>& pDirection)
{
    return refToDirection(pPrevDirection) * pDirection;
}

Vectorf<3>
MathTools::abs2relDirection(const Vectorf<3>& pPrevDirection, const Vectorf<3>& pDirection)
{
    // use the conjugate of the same rotation, so that this is always the inverse of rel2absDirection
    return refToDirection(pPrevDirection).conjugate() * pDirection;
}
