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

} // namespace

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2)
: Spring(pMassPoint1, pMassPoint2)
, mRestAngle1(0.0f)
, mRestAngle2(0.0f)
, mAngleStiffness(0.1f)
{
    AngledSpring::updateRestDirection();
}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping)
: AngledSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pRestAngle1, 0.0f, pAngleStiffness, pDamping)
{}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping)
: Spring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pDamping)
, mRestAngle1(pRestAngle1)
, mRestAngle2(pRestAngle2)
, mAngleStiffness(pAngleStiffness)
{
    AngledSpring::updateRestDirection();
}

void
AngledSpring::setRestAngle1(float pRestAngle1)
{
    mRestAngle1 = pRestAngle1;
    updateRestDirection();
}

void
AngledSpring::setRestAngle2(float pRestAngle2)
{
    mRestAngle2 = pRestAngle2;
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
    const Eigen::Matrix3f rotation = refToDirection(prevDirection());
    const Vectorf<3> localDir = rotation.transpose() * mDirection;
    mAngle1 = std::atan2(localDir.y(), localDir.x());
    mAngle2 = std::asin(std::max(-1.0f, std::min(1.0f, localDir.z())));

    const float restAngle2 = mSpace == SimulationSpace::Planar ? 0.0f : mRestAngle2;
    const Vectorf<3> localRestDir(
        std::cos(restAngle2) * std::cos(mRestAngle1),
        std::cos(restAngle2) * std::sin(mRestAngle1),
        std::sin(restAngle2));
    mWorldRestDir = (rotation * localRestDir).normalized();
}
