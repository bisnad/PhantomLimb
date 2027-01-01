/** \file dab_pl_sim_angled_spring.h
*/

#pragma once

#include "dab_pl_sim_spring.h"

namespace dab
{

namespace pl
{

/// A spring that also tries to keep an angle to the previous spring, like a joint with a torsion spring.
///
/// Angles are in radians and relative to the previous spring. Both are 0 if the springs form a straight line.
/// Angle 1 is the turn within the XY plane of the previous spring's frame, angle 2 the elevation out of that plane.
/// In planar space, angle 1 is the turn around the z axis (positive is counterclockwise), and angle 2 is not used.
///
/// Compared to DirSpring: the force grows with the angle, and the reaction acts on both springs of the joint.
class AngledSpring : public Spring
{
public:
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2);
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping);
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping);

    float angle1() const { return mAngle1; } ///< -pi to pi
    float angle2() const { return mAngle2; } ///< -pi/2 to pi/2

    float restAngle1() const { return mRestAngle1; }
    void setRestAngle1(float pRestAngle1);
    float restAngle2() const { return mRestAngle2; }
    void setRestAngle2(float pRestAngle2);

    /// Differences between the current angles and the rest angles, -pi to pi.
    float relAngle1() const;
    float relAngle2() const;

    /// Preferred direction in world space.
    const Vectorf<3>& worldRestDir() const { return mWorldRestDir; }

    float angleStiffness() const { return mAngleStiffness; }
    void setAngleStiffness(float pAngleStiffness) { mAngleStiffness = pAngleStiffness; }

    void updateRestDirection() override;

protected:
    float mRestAngle1;
    float mRestAngle2;
    float mAngleStiffness;
    float mAngle1;
    float mAngle2;
    Vectorf<3> mWorldRestDir;
};

using AngledSpring3D = AngledSpring;

} // namespace pl

} // namespace dab
