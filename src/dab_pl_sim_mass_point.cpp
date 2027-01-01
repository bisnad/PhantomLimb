/** \file dab_pl_sim_mass_point.cpp
*/

#include "dab_pl_sim_mass_point.h"

using namespace dab;
using namespace dab::pl;

MassPoint::MassPoint()
: MassPoint(0.0f, Vectorf<3>::Zero())
{}

MassPoint::MassPoint(float pMass, const Vectorf<3>& pPosition)
: mMass(pMass)
, mPosition(pPosition)
, mVelocity(Vectorf<3>::Zero())
, mForce(Vectorf<3>::Zero())
{}

MassPoint::MassPoint(const MassPoint& pMassPoint)
: mMass(pMassPoint.mMass)
, mPosition(pMassPoint.mPosition)
, mVelocity(pMassPoint.mVelocity)
, mForce(pMassPoint.mForce)
{}

MassPoint&
MassPoint::operator=(const MassPoint& pMassPoint)
{
    mMass = pMassPoint.mMass;
    mPosition = pMassPoint.mPosition;
    mVelocity = pMassPoint.mVelocity;
    mForce = pMassPoint.mForce;

    return *this;
}
