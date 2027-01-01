/** \file dab_pl_sim_mass_point.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <vector>

namespace dab
{

namespace pl
{

class Spring;

/// A point with a mass that is moved by forces. Points with a mass of zero are fixed.
/// The backup position and velocity hold the results of the solver until update() is called.
class MassPoint
{
public:
    friend class Spring;
    friend class SpringSimulation;

    MassPoint();
    MassPoint(float pMass, const Vectorf<3>& pPosition);

    /// Copies the physical state, but not the connections to springs.
    MassPoint(const MassPoint& pMassPoint);
    MassPoint& operator=(const MassPoint& pMassPoint);

    const std::vector<Spring*>& springs() const { return mSprings; }

    float mass() const { return mMass; }
    void setMass(float pMass) { mMass = pMass; }

    const Vectorf<3>& position() const { return mPosition; }
    Vectorf<3>& position() { return mPosition; }
    const Vectorf<3>& backupPosition() const { return mBackupPosition; }
    Vectorf<3>& backupPosition() { return mBackupPosition; }
    void setPosition(const Vectorf<3>& pPosition);

    const Vectorf<3>& velocity() const { return mVelocity; }
    Vectorf<3>& velocity() { return mVelocity; }
    const Vectorf<3>& backupVelocity() const { return mBackupVelocity; }
    Vectorf<3>& backupVelocity() { return mBackupVelocity; }
    void setVelocity(const Vectorf<3>& pVelocity);

    const Vectorf<3>& force() const { return mForce; }
    Vectorf<3>& force() { return mForce; }
    void setForce(const Vectorf<3>& pForce) { mForce = pForce; }
    void addForce(const Vectorf<3>& pForce) { mForce += pForce; }

    /// Takes over the backup position and velocity, and clears the force.
    void update();

protected:
    float mMass;
    Vectorf<3> mPosition;
    Vectorf<3> mBackupPosition;
    Vectorf<3> mVelocity;
    Vectorf<3> mBackupVelocity;
    Vectorf<3> mForce;
    std::vector<Spring*> mSprings;

private:
    bool mPropelled = false; ///< only used within SpringSimulation::updatePropulsion()
};

using MassPoint3D = MassPoint;

} // namespace pl

} // namespace dab
