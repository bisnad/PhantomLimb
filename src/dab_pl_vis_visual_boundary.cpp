/** \file dab_pl_vis_visual_boundary.cpp
*/

#include "dab_pl_vis_visual_boundary.h"
#include "dab_pl_sim_boundary.h"

using namespace dab;
using namespace dab::pl;

VisualBoundary::VisualBoundary(const std::string& pBoundaryName)
: mBoundaryName(pBoundaryName)
, mRegionVisible(false)
, mRegionColor{ { 0.0f, 0.0f, 0.0f, 1.0f } }
{}

std::vector<Vectorf<3>>
VisualBoundary::outline(const Contour& pContour, float pMinDepth, float pMaxDepth)
{
    const std::vector<Vectorf<2>>& points = pContour.points();
    std::vector<Vectorf<3>> lines;

    for (size_t pI = 0; pI < points.size(); ++pI)
    {
        const Vectorf<2>& point = points[pI];
        const Vectorf<2>& next = points[(pI + 1) % points.size()];

        for (float depth : { pMinDepth, pMaxDepth })
        {
            lines.push_back(Vectorf<3>(point.x(), point.y(), depth));
            lines.push_back(Vectorf<3>(next.x(), next.y(), depth));
        }

        lines.push_back(Vectorf<3>(point.x(), point.y(), pMinDepth));
        lines.push_back(Vectorf<3>(point.x(), point.y(), pMaxDepth));
    }

    return lines;
}

void
VisualBoundary::update(const Boundary& pBoundary)
{
    mCollisionLines.clear();
    mRepulsionLines.clear();
    mRegionOutline.clear();

    if (!pBoundary.active() || !pBoundary.collisionContour().valid()) return;

    mCollisionLines = outline(pBoundary.collisionContour(), pBoundary.minDepth(), pBoundary.maxDepth());

    if (pBoundary.repels())
    {
        // obstacles don't repel along z
        const float distance = pBoundary.outerBoundary() ? pBoundary.repulsionDistance() : 0.0f;
        mRepulsionLines = outline(pBoundary.repulsionContour(), pBoundary.minDepth() + distance, pBoundary.maxDepth() - distance);
    }

    for (const Vectorf<2>& point : pBoundary.vertices()) mRegionOutline.push_back(Vectorf<3>(point.x(), point.y(), pBoundary.minDepth()));
}
