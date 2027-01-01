/** \file dab_pl_math_tools.h
*/

#pragma once

#include <Eigen/Dense>

namespace dab
{

namespace pl
{

template< unsigned int Dim > using Vectorf = Eigen::Matrix<float, Dim, 1>;

class MathTools
{
public:
    MathTools() = delete;

    /// Direction that relative directions are expressed against.
    static Vectorf<3> refDir() { return Vectorf<3>::UnitX(); }

    /// The same angle in the range -pi to pi.
    static float wrapAngle(float pAngle);

    /// Rotation that takes the reference direction to pDirection.
    /// Roll is arbitrary, and unstable if pDirection is close to -refDir().
    static Eigen::Matrix3f refToDirection(const Vectorf<3>& pDirection);

    /// The same for directions in the XY plane. Always turns around the z axis, and is stable everywhere.
    static Eigen::Matrix3f refToPlanarDirection(const Vectorf<3>& pDirection);

    /// Rotate pDirection from the frame of the previous direction into world space.
    /// Roll is arbitrary, and unstable if pPrevDirection is close to -refDir().
    static Vectorf<3> rel2absDirection(const Vectorf<3>& pPrevDirection, const Vectorf<3>& pDirection);

    /// Inverse of rel2absDirection for the same pPrevDirection.
    static Vectorf<3> abs2relDirection(const Vectorf<3>& pPrevDirection, const Vectorf<3>& pDirection);
};

} // namespace pl

} // namespace dab
