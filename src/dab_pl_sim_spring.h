/** \file dab_pl_sim_spring.h
*/

#pragma once

#include "dab_pl_sim_mass_point.h"

namespace dab
{

namespace pl
{

enum class SimulationSpace
{
    Spatial, ///< 3D
    Planar   ///< 2D: everything stays in the XY plane, at z = 0
};

/// How a spring keeps its direction relative to the previous spring.
enum class SpringType
{
    Directed, ///< DirSpring, as in the original creatures
    Angled    ///< AngledSpring
};

/// Connects two mass points and tries to keep them at a given distance.
/// Deleting a spring also deletes those of its mass points that no other spring uses.
/// Remove a spring from the simulation before deleting it.
class Spring
{
public:
    Spring(MassPoint* pMassPoint1, MassPoint* pMassPoint2);
    Spring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pDamping);
    virtual ~Spring();

    // a copy would share and delete the same mass points
    Spring(const Spring& pSpring) = delete;
    Spring& operator=(const Spring& pSpring) = delete;

    const MassPoint* massPoint1() const { return mMassPoint1; }
    const MassPoint* massPoint2() const { return mMassPoint2; }
    MassPoint* massPoint1() { return mMassPoint1; }
    MassPoint* massPoint2() { return mMassPoint2; }

    void setMassPoint1(MassPoint* pMassPoint1);
    void setMassPoint2(MassPoint* pMassPoint2);
    void setMassPoints(MassPoint* pMassPoint1, MassPoint* pMassPoint2);

    /// The first spring that ends where this spring starts, or nullptr.
    Spring* firstPrevSpring() const;

    /// Set by the simulation when the spring is added to it.
    SimulationSpace space() const { return mSpace; }
    void setSpace(SimulationSpace pSpace);

    /// Rotation that takes the reference direction to pDirection, depending on the space.
    Eigen::Matrix3f refToDirection(const Vectorf<3>& pDirection) const;

    /// Axes of the spring in world space. X is the direction. The others depend on the direction only, unless the
    /// spring can roll around its own axis.
    virtual Eigen::Matrix3f frame() const { return refToDirection(mDirection); }

    // only for springs that can roll
    virtual float rollSpeed() const { return 0.0f; }
    virtual void addRollTorque(float) {}

    float length() const { return mLength; }
    const Vectorf<3>& direction() const { return mDirection; } ///< from mass point 1 to 2, normalised

    float restLength() const { return mRestLength; }
    void setRestLength(float pRestLength) { mRestLength = pRestLength; }
    float stiffness() const { return mStiffness; }
    void setStiffness(float pStiffness) { mStiffness = pStiffness; }
    float damping() const { return mDamping; }
    void setDamping(float pDamping) { mDamping = pDamping; }

    /// Updates everything that depends on the positions of the mass points.
    void update();

    /// The two parts of update(). The second part needs the up to date direction of the previous
    /// spring, so the simulation first calls the first part for all springs.
    virtual void updateDirection();
    virtual void updateRestDirection() {}

protected:
    /// Direction of the previous spring, or the reference direction if there is none.
    Vectorf<3> prevDirection() const;

    SimulationSpace mSpace;
    float mLength;
    float mRestLength;
    Vectorf<3> mDirection;
    float mStiffness;
    float mDamping;
    MassPoint* mMassPoint1;
    MassPoint* mMassPoint2;

private:
    void connect(MassPoint* pMassPoint);
    void disconnect(MassPoint* pMassPoint);
};

using Spring3D = Spring;

} // namespace pl

} // namespace dab
