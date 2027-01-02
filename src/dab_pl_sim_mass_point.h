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
    /// 0: the point is fixed. It also loses its velocity, because the damping of its springs would pull at the other points forever.
    void setMass(float pMass)
    {
        mMass = pMass;
        if (mMass <= 0.0f) mVelocity.setZero();
    }

    const Vectorf<3>& position() const { return mPosition; }
    Vectorf<3>& position() { return mPosition; }
    void setPosition(const Vectorf<3>& pPosition) { mPosition = pPosition; }

    const Vectorf<3>& velocity() const { return mVelocity; }
    Vectorf<3>& velocity() { return mVelocity; }
    void setVelocity(const Vectorf<3>& pVelocity) { mVelocity = pVelocity; }

    const Vectorf<3>& force() const { return mForce; }
    Vectorf<3>& force() { return mForce; }
    void setForce(const Vectorf<3>& pForce) { mForce = pForce; }
    void addForce(const Vectorf<3>& pForce) { mForce += pForce; }

    /// Part of the last frame during which the point touched the ground or a boundary, 0 to 1. See TouchSensor.
    float touch() const { return mTouch; } ///< exactly 1 if it was the whole frame
    void setTouching() { mTouching = true; } ///< in the current step
    void clearTouch()
    {
        mTouch = 0.0f;
        mTouchSteps = 0;
        mTouching = false;
    }
    void finishTouchStep(int pStepCount) ///< number of steps in each frame
    {
        if (mTouching) mTouch = static_cast<float>(++mTouchSteps) / pStepCount;
        mTouching = false;
    }

protected:
    float mMass;
    Vectorf<3> mPosition;
    Vectorf<3> mVelocity;
    Vectorf<3> mForce;
    std::vector<Spring*> mSprings;
    float mTouch = 0.0f;
    int mTouchSteps = 0;
    bool mTouching = false;

private:
    bool mPropelled = false; ///< only used within SpringSimulation::updatePropulsion()
};

using MassPoint3D = MassPoint;

} // namespace pl

} // namespace dab
