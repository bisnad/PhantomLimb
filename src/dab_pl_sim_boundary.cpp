/** \file dab_pl_sim_boundary.cpp
//
//  Created by Daniel Bisig on 4/24/14.
//
*/

#include "dab_pl_sim_boundary.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

Boundary::Boundary(const std::string& pName, const std::vector<Vectorf<2>>& pVertices)
: mName(pName)
, mActive(true)
, mCollisionActive(true)
, mRepulsionActive(false)
, mWrapActive(false)
, mOuterBoundary(true)
, mMinDepth(0.0f)
, mMaxDepth(1.0f)
, mRepulsionDistance(-1.0f)
, mRepulsionAmount(-1.0f)
{
    setVertices(pVertices);
}

void
Boundary::setVertices(const std::vector<Vectorf<2>>& pVertices)
{
    mCollisionContour = Contour(pVertices);
    updateRepulsionContour();
}

void
Boundary::setDepth(float pMinDepth, float pMaxDepth)
{
    mMinDepth = std::min(pMinDepth, pMaxDepth);
    mMaxDepth = std::max(pMinDepth, pMaxDepth);
}

void
Boundary::setOuterBoundary(bool pOuterBoundary)
{
    mOuterBoundary = pOuterBoundary;
    updateRepulsionContour();
}

void
Boundary::setRepulsionDistance(float pRepulsionDistance)
{
    mRepulsionDistance = pRepulsionDistance;
    updateRepulsionContour();
}

void
Boundary::updateRepulsionContour()
{
    mRepulsionContour = mCollisionContour;
    if (mRepulsionDistance <= 0.0f || !mCollisionContour.valid()) return;

    const Contour contour = mCollisionContour.offset(mOuterBoundary ? -mRepulsionDistance : mRepulsionDistance);
    if (contour.valid()) mRepulsionContour = contour;
}

Vectorf<3>
Boundary::collisionPoint(const Vectorf<3>& pPoint) const
{
    Vectorf<3> point = pPoint;
    const bool inside = mCollisionContour.contains(pPoint.head<2>());

    if (mOuterBoundary)
    {
        if (!inside) point.head<2>() = mCollisionContour.closestPoint(pPoint.head<2>());
        point.z() = std::max(mMinDepth, std::min(pPoint.z(), mMaxDepth));
    }
    else if (inside)
    {
        point.head<2>() = mCollisionContour.closestPoint(pPoint.head<2>());
    }

    return point;
}

Vectorf<3>
Boundary::repulsionForce(const Vectorf<3>& pPoint) const
{
    Vectorf<3> force = Vectorf<3>::Zero();
    if (mRepulsionDistance <= 0.0f) return force;

    const bool inside = mRepulsionContour.contains(pPoint.head<2>());

    if (inside != mOuterBoundary)
    {
        // towards the repulsion contour. The force doesn't increase any more behind the boundary.
        const Vectorf<2> direction = mRepulsionContour.closestPoint(pPoint.head<2>()) - pPoint.head<2>();
        const float distance = direction.norm();
        if (distance > 0.0f) force.head<2>() = direction / distance * (std::min(distance, mRepulsionDistance) * mRepulsionAmount / mRepulsionDistance);
    }

    if (mOuterBoundary)
    {
        const float minZ = mMinDepth + mRepulsionDistance;
        const float maxZ = mMaxDepth - mRepulsionDistance;

        if (pPoint.z() < minZ || pPoint.z() > maxZ)
        {
            const float closestZ = pPoint.z() - mMinDepth < mMaxDepth - pPoint.z() ? minZ : maxZ;
            const float distance = std::max(-mRepulsionDistance, std::min(closestZ - pPoint.z(), mRepulsionDistance));
            force.z() = distance * mRepulsionAmount / mRepulsionDistance;
        }
    }

    return force;
}

Vectorf<3>
Boundary::wrapOffset(const Vectorf<3>& pPoint) const
{
    const Vectorf<3> boxMin(mCollisionContour.min().x(), mCollisionContour.min().y(), mMinDepth);
    const Vectorf<3> boxMax(mCollisionContour.max().x(), mCollisionContour.max().y(), mMaxDepth);
    Vectorf<3> offset = Vectorf<3>::Zero();

    for (int d = 0; d < 3; ++d)
    {
        const float size = boxMax[d] - boxMin[d];
        if (size <= 0.0f || !std::isfinite(pPoint[d])) continue;

        if (pPoint[d] < boxMin[d]) offset[d] = std::ceil((boxMin[d] - pPoint[d]) / size) * size;
        else if (pPoint[d] > boxMax[d]) offset[d] = -std::ceil((pPoint[d] - boxMax[d]) / size) * size;
    }

    return offset;
}
