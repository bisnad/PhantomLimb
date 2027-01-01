/** \file dab_pl_math_tools.cpp
*/

#include "dab_pl_math_tools.h"

#include <cmath>

using namespace dab;
using namespace dab::pl;

float
MathTools::wrapAngle(float pAngle)
{
    return std::atan2(std::sin(pAngle), std::cos(pAngle));
}

Eigen::Matrix3f
MathTools::refToDirection(const Vectorf<3>& pDirection)
{
    const float length = pDirection.norm();
    if (length == 0.0f) return Eigen::Matrix3f::Identity();

    const Vectorf<3> dir = pDirection / length;
    const float x = dir.x();
    const float y = dir.y();
    const float z = dir.z();

    // 1 + x, written in a way that stays accurate near -X
    const float sum = x < 0.0f ? (y * y + z * z) / (1.0f - x) : 1.0f + x;

    // (nearly) opposite: the axis is arbitrary, leave the choice to Eigen
    if (sum < 1e-5f) return Eigen::Quaternionf::FromTwoVectors(MathTools::refDir(), dir).normalized().toRotationMatrix();

    // shortest rotation from +X to dir
    Eigen::Matrix3f rotation;
    rotation <<
        x, -y, -z,
        y, 1.0f - y * y / sum, -y * z / sum,
        z, -y * z / sum, 1.0f - z * z / sum;
    return rotation;
}

Eigen::Matrix3f
MathTools::refToPlanarDirection(const Vectorf<3>& pDirection)
{
    const float length = pDirection.head<2>().norm();
    if (length == 0.0f) return Eigen::Matrix3f::Identity();

    const float x = pDirection.x() / length;
    const float y = pDirection.y() / length;

    Eigen::Matrix3f rotation;
    rotation <<
        x, -y, 0.0f,
        y, x, 0.0f,
        0.0f, 0.0f, 1.0f;
    return rotation;
}

Vectorf<3>
MathTools::rel2absDirection(const Vectorf<3>& pPrevDirection, const Vectorf<3>& pDirection)
{
    return refToDirection(pPrevDirection) * pDirection;
}

Vectorf<3>
MathTools::abs2relDirection(const Vectorf<3>& pPrevDirection, const Vectorf<3>& pDirection)
{
    // use the transpose of the same rotation, so that this is always the inverse of rel2absDirection
    return refToDirection(pPrevDirection).transpose() * pDirection;
}
