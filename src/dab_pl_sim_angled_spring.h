/** \file dab_pl_sim_angled_spring.h
*/

#pragma once

#include "dab_pl_sim_dir_spring.h"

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
/// Compared to DirSpring: the force grows with the angle, and the reaction acts on both springs of the joint. So
/// bending a joint can't push or turn a creature as a whole. Two things can still turn it: in three dimensions,
/// the part of the torque that twists a spring around its own axis, because two mass points can't take it up.
/// And the damping of the length, which is the same for all springs and also slows down sideways movements.
///
/// Everything that works with a DirSpring also works with this one, such as body segments, motors and sensors.
/// The rest angles and restDir() describe the same direction.
class AngledSpring : public DirSpring
{
public:
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2);
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping);
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping);
    AngledSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, const Vectorf<3>& pRestDir, float pAngleStiffness, float pDamping);

    SpringType type() const override { return SpringType::Angled; }

    void setRestDir(const Vectorf<3>& pDir) override; ///< also changes the rest angles

    float angle1() const { return mAngle1; } ///< -pi to pi
    float angle2() const { return mAngle2; } ///< -pi/2 to pi/2

    float restAngle1() const { return mRestAngle1; }
    void setRestAngle1(float pRestAngle1);
    float restAngle2() const { return mRestAngle2; }
    void setRestAngle2(float pRestAngle2);

    /// Differences between the current angles and the rest angles, -pi to pi.
    float relAngle1() const;
    float relAngle2() const;

    /// The same as dirStiffness().
    float angleStiffness() const { return mDirStiffness; }
    void setAngleStiffness(float pAngleStiffness) { mDirStiffness = pAngleStiffness; }

    void updateRestDirection() override;

protected:
    static Vectorf<3> directionOf(float pAngle1, float pAngle2);

    float mRestAngle1;
    float mRestAngle2;
    float mAngle1;
    float mAngle2;
};

using AngledSpring3D = AngledSpring;

} // namespace pl

} // namespace dab
