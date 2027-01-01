/** \file dab_pl_sim_dir_spring.cpp
*/

#include "dab_pl_sim_dir_spring.h"

using namespace dab;
using namespace dab::pl;

DirSpring::DirSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2)
: Spring(pMassPoint1, pMassPoint2)
, mRestDir(MathTools::refDir())
, mDirStiffness(0.1f)
{
    DirSpring::update();
}

DirSpring::DirSpring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, const Vectorf<3>& pRestDir, float pDirStiffness, float pDamping)
: Spring(pMassPoint1, pMassPoint2, pRestLength, pStiffness, pDamping)
, mRestDir(pRestDir)
, mDirStiffness(pDirStiffness)
{
    DirSpring::update();
}

void
DirSpring::setRestDir(const Vectorf<3>& pDir)
{
    mRestDir = pDir.normalized();

    update();
}

void
DirSpring::update()
{
    Spring::update();

    const Eigen::Quaternionf rotation = refToDirection(prevDirection());
    Vectorf<3> restDir = mRestDir;

    if (mSpace == SimulationSpace::Planar)
    {
        restDir.z() = 0.0f;
        if (restDir.norm() < 1e-4f) restDir = MathTools::refDir(); // nothing left: go straight on
    }

    mWorldRestDir = (rotation * restDir).normalized();
    mLocalDir = rotation.conjugate() * mDirection;
}
