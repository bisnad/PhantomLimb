/** \file dab_pl_sim_ground.cpp
*/

#include "dab_pl_sim_ground.h"

using namespace dab;
using namespace dab::pl;

Ground::Ground()
: mActive(false)
, mHeight(0.0f)
, mNormal(0.0f, 1.0f, 0.0f)
, mFriction(0.8f)
{}

void
Ground::setNormal(const Vectorf<3>& pNormal)
{
    const float length = pNormal.norm();
    if (length > 0.0f) mNormal = pNormal / length;
}

bool
Ground::collide(const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep) const
{
    const float depth = -distance(pPosition);
    const float normalSpeed = mNormal.dot(pVelocity);
    if (depth < 0.0f || (depth == 0.0f && normalSpeed >= 0.0f)) return false;

    pPosition += mNormal * depth;
    if (normalSpeed >= 0.0f) return true; // it is on its way up already

    // The ground stops the point. All forces of this time step, and the impact if the point was falling, are contained
    // in the normal speed. So friction can change the speed along the ground by this much:
    const float maxChange = mFriction * -normalSpeed;
    const Vectorf<3> velocity = pVelocity - mNormal * normalSpeed;
    const float speed = velocity.norm();

    if (speed <= maxChange)
    {
        // Points that stood on the ground before stay exactly where they are, so that nothing creeps.
        const float tolerance = 1e-5f;
        const Vectorf<3> movement = pPosition - pOldPosition;
        if (distance(pOldPosition) < tolerance) pPosition -= movement - mNormal * mNormal.dot(movement);
        pVelocity = Vectorf<3>::Zero();
    }
    else
    {
        const Vectorf<3> change = velocity * (maxChange / speed);
        pVelocity = velocity - change;
        pPosition -= change * pTimeStep;
    }

    return true;
}
