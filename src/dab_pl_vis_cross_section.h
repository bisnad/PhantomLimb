/** \file dab_pl_vis_cross_section.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <vector>

namespace dab
{

namespace pl
{

/// The outline of body segments, in the x/y plane and around the origin. The size of the outline is
/// multiplied by the width of the segment.
class CrossSection
{
public:
    /// A hexagon with a radius of 0.005, which the scenes of the original software used.
    CrossSection();

    /// The normals point away from the neighbouring points.
    explicit CrossSection(const std::vector<Vectorf<3>>& pPoints);

    /// Points on a circle.
    static CrossSection circle(int pPointCount, float pRadius);

    int size() const { return static_cast<int>(mPoints.size()); }
    const std::vector<Vectorf<3>>& points() const { return mPoints; }
    const std::vector<Vectorf<3>>& normals() const { return mNormals; }

protected:
    std::vector<Vectorf<3>> mPoints;
    std::vector<Vectorf<3>> mNormals;
};

} // namespace pl

} // namespace dab
