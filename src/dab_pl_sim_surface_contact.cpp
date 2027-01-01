/** \file dab_pl_sim_surface_contact.cpp
*/

#include "dab_pl_sim_surface_contact.h"

using namespace dab;
using namespace dab::pl;

bool
SurfaceContact::collide(const Vectorf<3>& pNormal, float pHeight, float pFriction, const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep)
{
    const float depth = pHeight - pNormal.dot(pPosition);
    const float normalSpeed = pNormal.dot(pVelocity);
    if (depth < 0.0f || (depth == 0.0f && normalSpeed >= 0.0f)) return false;

    pPosition += pNormal * depth;
    if (normalSpeed >= 0.0f) return true; // it is on its way up already

    // The surface stops the point. All forces of this time step, and the impact if the point was falling, are contained
    // in the normal speed. So friction can change the speed along the surface by this much:
    const float maxChange = pFriction * -normalSpeed;
    const Vectorf<3> velocity = pVelocity - pNormal * normalSpeed;
    const float speed = velocity.norm();

    if (speed <= maxChange)
    {
        // Points that stood on the surface before stay exactly where they are, so that nothing creeps.
        const float tolerance = 1e-5f;
        const Vectorf<3> movement = pPosition - pOldPosition;
        if (pNormal.dot(pOldPosition) - pHeight < tolerance) pPosition -= movement - pNormal * pNormal.dot(movement);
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
