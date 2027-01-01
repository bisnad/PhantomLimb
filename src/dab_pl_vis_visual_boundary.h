/** \file dab_pl_vis_visual_boundary.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <array>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Boundary;
class Contour;

/// The outlines of a boundary. They are empty if the boundary is not active or doesn't enclose an area.
class VisualBoundary
{
public:
    explicit VisualBoundary(const std::string& pBoundaryName);

    const std::string& boundaryName() const { return mBoundaryName; }

    void update(const Boundary& pBoundary);

    /// Two points for each line.
    const std::vector<Vectorf<3>>& collisionLines() const { return mCollisionLines; }

    /// Empty if the boundary has no repulsion.
    const std::vector<Vectorf<3>>& repulsionLines() const { return mRepulsionLines; }

    /// Outline of the filled region, at the minimum depth of the boundary.
    const std::vector<Vectorf<3>>& regionOutline() const { return mRegionOutline; }

    bool regionVisible() const { return mRegionVisible; } ///< default: false
    void setRegionVisible(bool pRegionVisible) { mRegionVisible = pRegionVisible; }

    const std::array<float, 4>& regionColor() const { return mRegionColor; } ///< default: black
    void setRegionColor(const std::array<float, 4>& pRegionColor) { mRegionColor = pRegionColor; }

protected:
    static std::vector<Vectorf<3>> outline(const Contour& pContour, float pMinDepth, float pMaxDepth);

    std::string mBoundaryName;
    std::vector<Vectorf<3>> mCollisionLines;
    std::vector<Vectorf<3>> mRepulsionLines;
    std::vector<Vectorf<3>> mRegionOutline;
    bool mRegionVisible;
    std::array<float, 4> mRegionColor;
};

} // namespace pl

} // namespace dab
