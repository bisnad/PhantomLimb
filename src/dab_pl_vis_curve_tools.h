/** \file dab_pl_vis_curve_tools.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <vector>

namespace dab
{

namespace pl
{

/// Calculates additional points between given points. Each interval between two points is divided into
/// pSubdivisionCount parts, so n points result in (n - 1) * pSubdivisionCount + 1 points.
class CurveTools
{
public:
    CurveTools() = delete;

    /// Number of points in the result.
    static int pointCount(int pControlCount, int pSubdivisionCount);

    /// A smooth curve through all points, made of cubic Bezier curves. The curve passes each inner point
    /// in the direction from the previous to the next point. With a larger tension, it is rounder.
    static std::vector<Vectorf<3>> smooth(const std::vector<Vectorf<3>>& pPoints, int pSubdivisionCount, float pTension = 0.25f);

    /// Linear interpolation.
    static std::vector<float> linear(const std::vector<float>& pValues, int pSubdivisionCount);
};

} // namespace pl

} // namespace dab
