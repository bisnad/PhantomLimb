/** \file dab_pl_sim_ground.h
*/

#pragma once

#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

/// A flat, endless ground with friction. Nothing can get below it. It belongs to the SpringSimulation, and only
/// makes sense together with gravity.
///
/// The mass points touch the ground, not the surface of the bodies. They don't bounce, and nothing holds them back
/// when they are lifted. Friction follows Coulomb's law: a point stands still as long as the force that pulls it
/// sideways is not larger than friction() times the force that presses it onto the ground. Otherwise, it slides, and
/// is slowed down by this largest possible force.
class Ground
{
public:
    Ground();

    bool active() const { return mActive; } ///< default: false
    void setActive(bool pActive) { mActive = pActive; }

    /// Distance from the origin along the normal. Without a slope, this is the y coordinate.
    float height() const { return mHeight; }
    void setHeight(float pHeight) { mHeight = pHeight; }

    /// Points upwards. Default: the Y axis. Other directions result in a slope. In planar space, z must be 0.
    const Vectorf<3>& normal() const { return mNormal; }
    void setNormal(const Vectorf<3>& pNormal); ///< doesn't need to be normalised. Zero is ignored.

    /// 0: ice, 1: rubber. A body starts to slide on a slope if its tangent is larger than this.
    float friction() const { return mFriction; }
    void setFriction(float pFriction) { mFriction = pFriction; }

    /// Distance from the ground. Negative below it.
    float distance(const Vectorf<3>& pPosition) const { return mNormal.dot(pPosition) - mHeight; }

    /// Corrects the movement of a point during one time step. Returns whether the point touches the ground.
    bool collide(const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep) const;

protected:
    bool mActive;
    float mHeight;
    Vectorf<3> mNormal;
    float mFriction;
};

} // namespace pl

} // namespace dab
