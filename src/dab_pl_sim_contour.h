/** \file dab_pl_sim_contour.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <vector>

namespace dab
{

namespace pl
{

/// A closed outline in the x/y plane. The last point is connected to the first one.
class Contour
{
public:
    Contour() {}
    explicit Contour(const std::vector<Vectorf<2>>& pPoints);

    const std::vector<Vectorf<2>>& points() const { return mPoints; }

    /// Whether the contour encloses an area.
    bool valid() const { return mArea > 0.0f; }
    float area() const { return mArea; }

    /// Order of the points, if x points to the right and y upwards.
    bool counterClockwise() const { return mCounterClockwise; }

    // smallest and largest coordinates
    const Vectorf<2>& min() const { return mMin; }
    const Vectorf<2>& max() const { return mMax; }

    bool contains(const Vectorf<2>& pPoint) const;

    /// The closest point on the outline. Returns pPoint if the contour has no points.
    Vectorf<2> closestPoint(const Vectorf<2>& pPoint) const;

    /// A larger contour, or a smaller one if the distance is negative. If a smaller contour consists of
    /// several parts, only the largest one is returned. Not valid if nothing is left.
    Contour offset(float pDistance) const;

protected:
    std::vector<Vectorf<2>> mPoints;
    float mArea = 0.0f;
    bool mCounterClockwise = true;
    Vectorf<2> mMin = Vectorf<2>(0.0f, 0.0f);
    Vectorf<2> mMax = Vectorf<2>(0.0f, 0.0f);
};

} // namespace pl

} // namespace dab
