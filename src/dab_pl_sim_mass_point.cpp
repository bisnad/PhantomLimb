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
, mBackupPosition(pPosition)
, mVelocity(Vectorf<3>::Zero())
, mBackupVelocity(Vectorf<3>::Zero())
, mForce(Vectorf<3>::Zero())
{}

MassPoint::MassPoint(const MassPoint& pMassPoint)
: mMass(pMassPoint.mMass)
, mPosition(pMassPoint.mPosition)
, mBackupPosition(pMassPoint.mBackupPosition)
, mVelocity(pMassPoint.mVelocity)
, mBackupVelocity(pMassPoint.mBackupVelocity)
, mForce(pMassPoint.mForce)
{}

MassPoint&
MassPoint::operator=(const MassPoint& pMassPoint)
{
    mMass = pMassPoint.mMass;
    mPosition = pMassPoint.mPosition;
    mBackupPosition = pMassPoint.mBackupPosition;
    mVelocity = pMassPoint.mVelocity;
    mBackupVelocity = pMassPoint.mBackupVelocity;
    mForce = pMassPoint.mForce;

    return *this;
}

void
MassPoint::setPosition(const Vectorf<3>& pPosition)
{
    mPosition = pPosition;
    mBackupPosition = pPosition;
}

void
MassPoint::setVelocity(const Vectorf<3>& pVelocity)
{
    mVelocity = pVelocity;
    mBackupVelocity = pVelocity;
}

void
MassPoint::update()
{
    mPosition = mBackupPosition;
    mVelocity = mBackupVelocity;
    mForce.setZero();
}
