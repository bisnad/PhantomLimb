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

    const Spring* prevSpring = firstPrevSpring();
    const Vectorf<3> prevDir = prevSpring != nullptr ? prevSpring->direction() : MathTools::refDir();
    const Eigen::Quaternionf rotation = MathTools::refToDirection(prevDir);

    mWorldRestDir = (rotation * mRestDir).normalized();
    mLocalDir = rotation.conjugate() * mDirection;
}
