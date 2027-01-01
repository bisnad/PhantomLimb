/** \file dab_pl_sim_angle_spring.h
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
/// In 3D, the spring can also roll around its own axis. The next springs are attached to its rolling frame, so they
/// turn with it, and can turn it. The twist is the roll relative to the previous spring. The joint tries to keep it
/// at a rest twist. In planar space, there is no roll.
///
/// Compared to DirSpring: the force grows with the angle, and the reaction acts on both springs of the joint. So a
/// joint can't push or turn a creature as a whole. This is not the case if the previous spring is of another type,
/// because it can't roll. And the damping of the length, which is the same for all springs, also slows down
/// sideways movements, which can turn a creature a little.
///
/// Motors and sensors: see AngleMotor and AngleSensor, which use all three angles. Everything that works with a
/// DirSpring also works with this spring, such as body segments. Angle 1 and 2 at rest and restDir() describe the
/// same direction.
class AngleSpring : public DirSpring
{
public:
    AngleSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2);
    AngleSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping);
    AngleSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping);
    AngleSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, const Vectorf<3>& pRestDir, float pAngleStiffness, float pDamping);

    SpringType type() const override { return SpringType::Angled; }

    void setRestDir(const Vectorf<3>& pDir) override; ///< also changes the rest angles

    float angle1() const; ///< -pi to pi
    float angle2() const; ///< -pi/2 to pi/2

    /// Angle 1, angle 2 and twist. The functions below change or return only one of them.
    Vectorf<3> angles() const { return Vectorf<3>(angle1(), angle2(), twist()); }
    Vectorf<3> restAngles() const { return Vectorf<3>(mRestAngle1, mRestAngle2, mRestTwist); }
    void setRestAngles(const Vectorf<3>& pRestAngles); ///< angle 2 is limited to -pi/2 to pi/2
    Vectorf<3> relAngles() const; ///< current angles minus rest angles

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

    /// The roll relative to the previous spring, -pi to pi. Compared after turning the spring to its rest direction
    /// the short way, so that bending alone doesn't change it.
    float twist() const;
    float relTwist() const { return mRelTwist; } ///< difference to the rest twist
    float restTwist() const { return mRestTwist; }
    void setRestTwist(float pRestTwist);
    float twistStiffness() const { return mTwistStiffness; }
    void setTwistStiffness(float pTwistStiffness) { mTwistStiffness = pTwistStiffness; }

    /// Rolls the spring to its rest twist, and stops it.
    void resetTwist();

    Eigen::Matrix3f frame() const override;
    Eigen::Matrix3f prevFrame() const override;

    /// The Y axis of the frame. It is corrected to be perpendicular to the spring.
    const Vectorf<3>& normal() const { return mNormal; }
    void setNormal(const Vectorf<3>& pNormal);

    float rollSpeed() const override { return mRollSpeed; }
    void setRollSpeed(float pRollSpeed) { mRollSpeed = pRollSpeed; }

    /// Resistance against rolling. A thin spring would have nearly none, which would make the simulation unstable.
    /// So this is the same as for turning the two mass points around their centre. 0 if both points are fixed: such
    /// a spring can't roll.
    float rollInertia() const;

    /// Torque around the own axis, which the simulation uses in its next step.
    float rollTorque() const { return mRollTorque; }
    void addRollTorque(float pTorque) override { mRollTorque += pTorque; }
    void clearRollTorque() { mRollTorque = 0.0f; }

    /// Roll since the last call of keepFrame(). Takes effect with the next updateDirection().
    float roll() const { return mRoll; }
    void setRoll(float pRoll) { mRoll = pRoll; }

    /// From now on, the frame is carried along from its current state. Solvers can try out several positions before.
    void keepFrame();

    /// The axes that the spring would have at rest, in world space. Setting them changes the rest direction and twist.
    Eigen::Matrix3f worldRestFrame() const;
    void setWorldRestFrame(const Eigen::Matrix3f& pFrame);

    /// A frame for a direction without any history: the same as MathTools::refToDirection(), but directions in the
    /// XY plane always keep the Z axis.
    static Eigen::Matrix3f referenceFrame(const Vectorf<3>& pDirection);

    void updateDirection() override;
    void updateRestDirection() override;

protected:
    static Vectorf<3> directionOf(float pAngle1, float pAngle2);

    void updateLocalRestNormal(); ///< after changing the rest direction or twist

    float mRestAngle1;
    float mRestAngle2;

    float mRestTwist = 0.0f;
    float mTwistStiffness;
    float mRelTwist = 0.0f;
    Vectorf<3> mLocalRestNormal; ///< relative to the previous spring
    Vectorf<3> mWorldRestNormal;

    Vectorf<3> mNormal;
    float mRollSpeed = 0.0f;
    float mRollTorque = 0.0f;
    float mRoll = 0.0f;
    Vectorf<3> mKeptDir; ///< direction and normal at the last call of keepFrame()
    Vectorf<3> mKeptNormal;
};

using AngleSpring3D = AngleSpring;

} // namespace pl

} // namespace dab
