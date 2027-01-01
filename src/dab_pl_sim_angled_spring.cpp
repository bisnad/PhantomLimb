/** \file dab_pl_sim_angled_spring.cpp
*/

#include "dab_pl_sim_angled_spring.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

namespace
{

/// The same angle in the range -pi to pi.
float
wrapAngle(float pAngle)
{
    return std::atan2(std::sin(pAngle), std::cos(pAngle));
}

// angles of a normalised direction

float angle1Of(const Vectorf<3>& pDirection) { return std::atan2(pDirection.y(), pDirection.x()); }
float angle2Of(const Vectorf<3>& pDirection) { return std::asin(std::max(-1.0f, std::min(1.0f, pDirection.z()))); }

} // namespace

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2)
: DirSpring(pMassPoint1, pMassPoint2)
, mRestAngle1(0.0f)
, mRestAngle2(0.0f)
{
    AngledSpring::updateRestDirection();
}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping)
: AngledSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pRestAngle1, 0.0f, pAngleStiffness, pDamping)
{}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping)
: DirSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, directionOf(pRestAngle1, pRestAngle2), pAngleStiffness, pDamping)
, mRestAngle1(pRestAngle1)
, mRestAngle2(pRestAngle2)
{
    AngledSpring::updateRestDirection();
}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, const Vectorf<3>& pRestDir, float pAngleStiffness, float pDamping)
: DirSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pRestDir, pAngleStiffness, pDamping)
{
    AngledSpring::setRestDir(pRestDir);
}

Vectorf<3>
AngledSpring::directionOf(float pAngle1, float pAngle2)
{
    return Vectorf<3>(std::cos(pAngle2) * std::cos(pAngle1), std::cos(pAngle2) * std::sin(pAngle1), std::sin(pAngle2));
}

void
AngledSpring::setRestDir(const Vectorf<3>& pDir)
{
    mRestDir = pDir.normalized();
    mRestAngle1 = angle1Of(mRestDir);
    mRestAngle2 = angle2Of(mRestDir);
    updateRestDirection();
}

void
AngledSpring::setRestAngle1(float pRestAngle1)
{
    mRestAngle1 = pRestAngle1;
    mRestDir = directionOf(mRestAngle1, mRestAngle2);
    updateRestDirection();
}

void
AngledSpring::setRestAngle2(float pRestAngle2)
{
    mRestAngle2 = pRestAngle2;
    mRestDir = directionOf(mRestAngle1, mRestAngle2);
    updateRestDirection();
}

float
AngledSpring::relAngle1() const
{
    return wrapAngle(mAngle1 - mRestAngle1);
}

float
AngledSpring::relAngle2() const
{
    return mSpace == SimulationSpace::Planar ? 0.0f : wrapAngle(mAngle2 - mRestAngle2);
}

void
AngledSpring::updateRestDirection()
{
    DirSpring::updateRestDirection();
    mAngle1 = angle1Of(mLocalDir);
    mAngle2 = angle2Of(mLocalDir);

    // angle 2 is not used in planar space, whatever its value is
    if (mSpace == SimulationSpace::Planar) mWorldRestDir = (refToDirection(prevDirection()) * directionOf(mRestAngle1, 0.0f)).normalized();
}
