/** \file dab_pl_sim_boundary.h
//
//  boundary providing repulsion and collision checks
//
//  Created by Daniel Bisig on 4/24/14.
//
*/

#pragma once

#include "dab_pl_sim_contour.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// A region that is bounded by a contour in x and y, and by a minimum and maximum in z.
///
/// Mass points can't leave an outer boundary, and can't enter an inner one (an obstacle). Obstacles
/// work at all depths: they ignore the minimum and maximum in z, and only push points along x and y.
///
/// Boundaries affect the segments they are assigned to, see BodySimulation::addBoundaryAssignment().
/// A boundary has no effect as long as its contour doesn't enclose an area.
class Boundary
{
public:
    /// Default: an outer boundary with collisions, but without repulsion and wrapping.
    Boundary(const std::string& pName, const std::vector<Vectorf<2>>& pVertices);

    const std::string& name() const { return mName; }

    /// Switches everything on or off.
    bool active() const { return mActive; }
    void setActive(bool pActive) { mActive = pActive; }

    /// Points on the wrong side are moved to the boundary. Their velocity stays the same, unless there is friction.
    bool collisionActive() const { return mCollisionActive; }
    void setCollisionActive(bool pCollisionActive) { mCollisionActive = pCollisionActive; }

    /// Points that are closer than the repulsion distance are pushed away by a force.
    /// Distance and amount must also be larger than zero.
    bool repulsionActive() const { return mRepulsionActive; }
    void setRepulsionActive(bool pRepulsionActive) { mRepulsionActive = pRepulsionActive; }

    /// Creatures that leave the box around the contour come back on the other side. This only works
    /// without collisions, because they keep the creature inside.
    bool wrapActive() const { return mWrapActive; }
    void setWrapActive(bool pWrapActive) { mWrapActive = pWrapActive; }

    const std::vector<Vectorf<2>>& vertices() const { return mCollisionContour.points(); }
    void setVertices(const std::vector<Vectorf<2>>& pVertices);

    float minDepth() const { return mMinDepth; } ///< default: 0
    float maxDepth() const { return mMaxDepth; } ///< default: 1
    void setDepth(float pMinDepth, float pMaxDepth);

    bool outerBoundary() const { return mOuterBoundary; }
    void setOuterBoundary(bool pOuterBoundary);

    float repulsionDistance() const { return mRepulsionDistance; }
    void setRepulsionDistance(float pRepulsionDistance);

    /// The force at the boundary. It decreases linearly, and is zero at the repulsion distance.
    float repulsionAmount() const { return mRepulsionAmount; }
    void setRepulsionAmount(float pRepulsionAmount) { mRepulsionAmount = pRepulsionAmount; }

    /// 0 (default): collisions as in the original software. Larger: the boundary is a solid surface, which stops points
    /// that move against it, and slows them down if they slide along it. Creatures can walk on it. 1 is like rubber.
    /// See SurfaceContact. Has no effect without collisions, or on fixed mass points.
    float friction() const { return mFriction; }
    void setFriction(float pFriction) { mFriction = pFriction > 0.0f ? pFriction : 0.0f; }

    const Contour& collisionContour() const { return mCollisionContour; }

    /// Where the repulsion starts. Same as the collision contour if the repulsion distance is zero or
    /// negative, or if it is so large that nothing would be left.
    const Contour& repulsionContour() const { return mRepulsionContour; }

    bool collides() const { return mActive && mCollisionActive && mCollisionContour.valid(); }
    bool rubs() const { return collides() && mFriction > 0.0f; }
    bool repels() const { return mActive && mRepulsionActive && mRepulsionDistance > 0.0f && mRepulsionAmount > 0.0f && mCollisionContour.valid(); }
    bool wraps() const { return mActive && mWrapActive && mCollisionContour.valid(); }

    /// The closest allowed position. Returns pPoint if it is allowed already.
    Vectorf<3> collisionPoint(const Vectorf<3>& pPoint) const;

    /// Which parts of the boundary a point touches.
    struct Contact
    {
        bool mContour = false;
        bool mDepth = false; ///< the front or back
    };

    /// Corrects the movement of a point during one time step, with friction.
    Contact collide(const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep) const;

    /// Zero if the point is far enough away.
    Vectorf<3> repulsionForce(const Vectorf<3>& pPoint) const;

    /// Movement that brings a point back into the box. Zero if it is inside.
    Vectorf<3> wrapOffset(const Vectorf<3>& pPoint) const;

protected:
    void updateRepulsionContour();
    bool collideWithContour(const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep) const;

    std::string mName;
    bool mActive;
    bool mCollisionActive;
    bool mRepulsionActive;
    bool mWrapActive;
    bool mOuterBoundary;
    float mMinDepth;
    float mMaxDepth;
    float mRepulsionDistance;
    float mRepulsionAmount;
    float mFriction;
    Contour mCollisionContour;
    Contour mRepulsionContour;
};

} // namespace pl

} // namespace dab
