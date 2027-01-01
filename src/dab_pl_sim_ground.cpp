/** \file dab_pl_sim_ground.cpp
*/

#include "dab_pl_sim_ground.h"
#include "dab_pl_sim_surface_contact.h"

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
    return SurfaceContact::collide(mNormal, mHeight, mFriction, pOldPosition, pPosition, pVelocity, pTimeStep);
}
