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

/// The normal of a frame after its direction was turned the short way. Turns around the Z axis of the frame if the
/// new direction is opposite.
Vectorf<3>
turnNormal(const Vectorf<3>& pNormal, const Vectorf<3>& pOldDirection, const Vectorf<3>& pNewDirection)
{
    const float sum = 1.0f + pOldDirection.dot(pNewDirection);
    if (sum < 1e-5f) return -pNormal;

    const Vectorf<3> axis = pOldDirection.cross(pNewDirection);
    return pNormal * (sum - 1.0f) + axis.cross(pNormal) + axis * (axis.dot(pNormal) / sum);
}

/// The part of pNormal that is perpendicular to pDirection, normalised. Any perpendicular vector if there is none.
Vectorf<3>
perpendicular(const Vectorf<3>& pNormal, const Vectorf<3>& pDirection)
{
    const Vectorf<3> normal = pNormal - pDirection * pDirection.dot(pNormal);
    const float length = normal.norm();

    return length > 1e-4f ? Vectorf<3>(normal / length) : Vectorf<3>(AngledSpring::referenceFrame(pDirection).col(1));
}

Vectorf<3>
rotateAround(const Vectorf<3>& pNormal, const Vectorf<3>& pDirection, float pAngle)
{
    return pNormal * std::cos(pAngle) + pDirection.cross(pNormal) * std::sin(pAngle);
}

} // namespace

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2)
: DirSpring(pMassPoint1, pMassPoint2)
, mRestAngle1(0.0f)
, mRestAngle2(0.0f)
, mTwistStiffness(mDirStiffness)
{
    updateLocalRestNormal();
    resetTwist();
}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping)
: AngledSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pRestAngle1, 0.0f, pAngleStiffness, pDamping)
{}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping)
: DirSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, directionOf(pRestAngle1, pRestAngle2), pAngleStiffness, pDamping)
, mRestAngle1(pRestAngle1)
, mRestAngle2(pRestAngle2)
, mTwistStiffness(pAngleStiffness)
{
    updateLocalRestNormal();
    resetTwist();
}

AngledSpring::AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, const Vectorf<3>& pRestDir, float pAngleStiffness, float pDamping)
: DirSpring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pRestDir, pAngleStiffness, pDamping)
, mTwistStiffness(pAngleStiffness)
{
    mRestDir = pRestDir.normalized();
    mRestAngle1 = angle1Of(mRestDir);
    mRestAngle2 = angle2Of(mRestDir);
    updateLocalRestNormal();
    resetTwist();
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
    updateLocalRestNormal();
    updateRestDirection();
}

void
AngledSpring::setRestAngle1(float pRestAngle1)
{
    mRestAngle1 = pRestAngle1;
    mRestDir = directionOf(mRestAngle1, mRestAngle2);
    updateLocalRestNormal();
    updateRestDirection();
}

void
AngledSpring::setRestAngle2(float pRestAngle2)
{
    mRestAngle2 = pRestAngle2;
    mRestDir = directionOf(mRestAngle1, mRestAngle2);
    updateLocalRestNormal();
    updateRestDirection();
}

float
AngledSpring::angle1() const
{
    return angle1Of(mLocalDir);
}

float
AngledSpring::angle2() const
{
    return angle2Of(mLocalDir);
}

float
AngledSpring::relAngle1() const
{
    return wrapAngle(angle1() - mRestAngle1);
}

float
AngledSpring::relAngle2() const
{
    return mSpace == SimulationSpace::Planar ? 0.0f : wrapAngle(angle2() - mRestAngle2);
}

Eigen::Matrix3f
AngledSpring::referenceFrame(const Vectorf<3>& pDirection)
{
    return std::abs(pDirection.z()) < 1e-6f && pDirection.head<2>().norm() > 1e-4f ? MathTools::refToPlanarDirection(pDirection) : MathTools::refToDirection(pDirection);
}

Eigen::Matrix3f
AngledSpring::frame() const
{
    if (mSpace == SimulationSpace::Planar) return refToDirection(mDirection);

    Eigen::Matrix3f frame;
    frame << mDirection, mNormal, mDirection.cross(mNormal);
    return frame;
}

Eigen::Matrix3f
AngledSpring::prevFrame() const
{
    const Spring* prevSpring = firstPrevSpring();

    return prevSpring != nullptr ? prevSpring->frame() : Eigen::Matrix3f(Eigen::Matrix3f::Identity());
}

void
AngledSpring::keepFrame()
{
    mKeptDir = mDirection;
    mKeptNormal = mNormal;
    mRoll = 0.0f;
}

void
AngledSpring::setNormal(const Vectorf<3>& pNormal)
{
    mNormal = perpendicular(pNormal, mDirection);
    keepFrame();
    updateRestDirection();
}

void
AngledSpring::setRestTwist(float pRestTwist)
{
    mRestTwist = wrapAngle(pRestTwist);
    updateLocalRestNormal();
    updateRestDirection();
}

float
AngledSpring::twist() const
{
    return wrapAngle(mRestTwist + mRelTwist);
}

void
AngledSpring::resetTwist()
{
    mRollSpeed = 0.0f;
    setNormal(referenceFrame(mDirection).col(1)); // also calculates the rest directions
    if (firstPrevSpring() != nullptr) setNormal(turnNormal(mWorldRestNormal, mWorldRestDir, mDirection));
}

float
AngledSpring::rollInertia() const
{
    const float mass1 = std::max(0.0f, mMassPoint1->mass());
    const float mass2 = std::max(0.0f, mMassPoint2->mass());
    const float mass = mass1 > 0.0f && mass2 > 0.0f ? 0.5f * (mass1 + mass2) : mass1 + mass2; // fixed points have no mass
    const float length = std::max(mRestLength, 1e-6f);

    return 0.5f * mass * length * length;
}

Eigen::Matrix3f
AngledSpring::worldRestFrame() const
{
    return prevFrame() * referenceFrame(mRestDir) * Eigen::AngleAxisf(mRestTwist, Vectorf<3>::UnitX()).toRotationMatrix();
}

void
AngledSpring::setWorldRestFrame(const Eigen::Matrix3f& pFrame)
{
    const Eigen::Matrix3f local = prevFrame().transpose() * pFrame;
    setRestDir(local.col(0));
    const Eigen::Matrix3f twist = referenceFrame(mRestDir).transpose() * local;
    setRestTwist(std::atan2(twist(2, 1), twist(1, 1)));
}

void
AngledSpring::updateDirection()
{
    Spring::updateDirection();

    if (mSpace == SimulationSpace::Planar)
    {
        mNormal = refToDirection(mDirection).col(1);
        mRollSpeed = 0.0f;
        return;
    }

    mNormal = perpendicular(turnNormal(mKeptNormal, mKeptDir, mDirection), mDirection);
    if (mRoll != 0.0f) mNormal = rotateAround(mNormal, mDirection, mRoll);
}

void
AngledSpring::updateLocalRestNormal()
{
    mLocalRestNormal = rotateAround(referenceFrame(mRestDir).col(1), mRestDir, mRestTwist);
}

void
AngledSpring::updateRestDirection()
{
    if (mSpace == SimulationSpace::Planar)
    {
        DirSpring::updateRestDirection();
        // angle 2 is not used in planar space, whatever its value is
        mWorldRestDir = (prevFrame() * directionOf(mRestAngle1, 0.0f)).normalized();
        mRelTwist = 0.0f;
        return;
    }

    const Eigen::Matrix3f frame = prevFrame();
    mLocalDir = frame.transpose() * mDirection;
    mWorldRestDir = (frame * mRestDir).normalized();
    mWorldRestNormal = frame * mLocalRestNormal;

    const Vectorf<3> normal = turnNormal(mNormal, mDirection, mWorldRestDir);
    mRelTwist = std::atan2(mWorldRestNormal.cross(normal).dot(mWorldRestDir), mWorldRestNormal.dot(normal));
}
