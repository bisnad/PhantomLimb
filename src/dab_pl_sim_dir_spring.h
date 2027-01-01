/** \file dab_pl_sim_dir_spring.h
*/

#pragma once

#include "dab_pl_sim_spring.h"

namespace dab
{

namespace pl
{

/// A spring that also tries to keep a direction relative to the previous spring. See also AngledSpring, which
/// does the same with other forces.
class DirSpring : public Spring
{
public:
    DirSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2);
    DirSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, const Vectorf<3>& pRestDir, float pDirStiffness, float pDamping);

    virtual SpringType type() const { return SpringType::Directed; }

    /// Preferred direction, relative to the previous spring. Its z component is ignored in planar space.
    const Vectorf<3>& restDir() const { return mRestDir; }
    virtual void setRestDir(const Vectorf<3>& pDir);

    /// Preferred direction in world space.
    const Vectorf<3>& worldRestDir() const { return mWorldRestDir; }

    /// Current direction, relative to the previous spring.
    const Vectorf<3>& localDir() const { return mLocalDir; }

    float dirStiffness() const { return mDirStiffness; }
    void setDirStiffness(float pDirStiffness) { mDirStiffness = pDirStiffness; }

    void updateRestDirection() override;

    /// Axes of the previous spring, which restDir() and localDir() are relative to.
    virtual Eigen::Matrix3f prevFrame() const { return refToDirection(prevDirection()); }

protected:
    Vectorf<3> mRestDir;
    float mDirStiffness;
    Vectorf<3> mWorldRestDir;
    Vectorf<3> mLocalDir;
};

using DirSpring3D = DirSpring;

} // namespace pl

} // namespace dab
