/** \file dab_pl_sim_boundary.cpp
//
//  Created by Daniel Bisig on 4/24/14.
//
*/

#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_surface_contact.h"

#include <algorithm>
#include <cmath>
#include <limits>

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
, mFriction(0.0f)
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

Boundary::Contact
Boundary::collide(const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep) const
{
    Contact contact;
    contact.mContour = collideWithContour(pOldPosition, pPosition, pVelocity, pTimeStep);

    if (mOuterBoundary)
    {
        const Vectorf<3> normal = Vectorf<3>::UnitZ();
        const bool front = SurfaceContact::collide(normal, mMinDepth, mFriction, pOldPosition, pPosition, pVelocity, pTimeStep);
        const bool back = SurfaceContact::collide(-normal, -mMaxDepth, mFriction, pOldPosition, pPosition, pVelocity, pTimeStep);
        contact.mDepth = front || back;
    }

    // Only needed for unusual contours, such as very sharp corners. Rounding errors are ignored, because correcting
    // them would let points creep along the surface.
    const Vectorf<3> allowed = collisionPoint(pPosition);
    if ((allowed - pPosition).norm() > 1e-5f)
    {
        pPosition = allowed;
        contact.mContour = true;
    }

    return contact;
}

bool
Boundary::collideWithContour(const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep) const
{
    const std::vector<Vectorf<2>>& points = mCollisionContour.points();
    const float side = mCollisionContour.counterClockwise() == mOuterBoundary ? 1.0f : -1.0f;
    const float tolerance = 1e-5f;

    const auto distance = [&](size_t pIndex)
    {
        const Vectorf<2>& start = points[pIndex];
        const Vectorf<2> edge = points[(pIndex + 1) % points.size()] - start;
        const float squaredLength = edge.squaredNorm();
        const float position = squaredLength > 0.0f ? (pPosition.head<2>() - start).dot(edge) / squaredLength : 0.0f;
        return (pPosition.head<2>() - start - edge * std::max(0.0f, std::min(position, 1.0f))).norm();
    };

    // one edge after the other, because a point can touch two of them in a corner
    const int maxEdgeCount = 3;
    size_t touched[maxEdgeCount];
    int touchedCount = 0;

    while (touchedCount < maxEdgeCount)
    {
        float minDistance = std::numeric_limits<float>::max();
        for (size_t pI = 0; pI < points.size(); ++pI) minDistance = std::min(minDistance, distance(pI));
        if (minDistance > tolerance && mCollisionContour.contains(pPosition.head<2>()) == mOuterBoundary) break;

        // the deepest of the closest edges
        size_t edgeIndex = points.size();
        Vectorf<3> edgeNormal = Vectorf<3>::Zero();
        float edgeHeight = 0.0f;
        float maxDepth = 0.0f;

        for (size_t pI = 0; pI < points.size(); ++pI)
        {
            if (distance(pI) > minDistance + tolerance || std::find(touched, touched + touchedCount, pI) != touched + touchedCount) continue;

            const Vectorf<2> edge = points[(pI + 1) % points.size()] - points[pI];
            const float length = edge.norm();
            if (length <= 0.0f) continue;

            // to the left of the edge is the inner side if the points are ordered counterclockwise
            const Vectorf<3> normal(-edge.y() * side / length, edge.x() * side / length, 0.0f);
            const float height = normal.head<2>().dot(points[pI]);
            const float depth = height - normal.dot(pPosition);
            if (depth < maxDepth || (depth == 0.0f && normal.dot(pVelocity) >= 0.0f)) continue;

            edgeIndex = pI;
            edgeNormal = normal;
            edgeHeight = height;
            maxDepth = depth;
        }
        if (edgeIndex == points.size()) break;

        SurfaceContact::collide(edgeNormal, edgeHeight, mFriction, pOldPosition, pPosition, pVelocity, pTimeStep);
        touched[touchedCount++] = edgeIndex;
    }

    return touchedCount > 0;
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
