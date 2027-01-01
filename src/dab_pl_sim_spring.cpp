/** \file dab_pl_sim_spring.cpp
*/

#include "dab_pl_sim_spring.h"

#include <algorithm>
#include <random>

using namespace dab;
using namespace dab::pl;

namespace
{

/// Small random offset, used to separate mass points that lie at the same position.
float
randomNudge()
{
    // fixed seed, so that simulation runs are reproducible
    static std::mt19937 generator(1);
    static std::uniform_real_distribution<float> distribution(-0.0001f, 0.0001f);

    return distribution(generator);
}

} // namespace

Spring::Spring(MassPoint* pMassPoint1, MassPoint* pMassPoint2)
: Spring(pMassPoint1, pMassPoint2, 1.0f, 0.9f, 0.9f)
{}

Spring::Spring(MassPoint* pMassPoint1, MassPoint* pMassPoint2, float pRestLength, float pStiffness, float pDamping)
: mSpace(SimulationSpace::Spatial)
, mLength(1.0f)
, mRestLength(pRestLength)
, mDirection(Vectorf<3>::Zero())
, mStiffness(pStiffness)
, mDamping(pDamping)
, mMassPoint1(pMassPoint1)
, mMassPoint2(pMassPoint2)
{
    connect(mMassPoint1);
    connect(mMassPoint2);

    updateDirection();
}

Spring::~Spring()
{
    disconnect(mMassPoint1);
    disconnect(mMassPoint2);

    if (mMassPoint1->mSprings.empty()) delete mMassPoint1;
    if (mMassPoint2 != mMassPoint1 && mMassPoint2->mSprings.empty()) delete mMassPoint2;
}

void
Spring::setMassPoint1(MassPoint* pMassPoint1)
{
    setMassPoints(pMassPoint1, mMassPoint2);
}

void
Spring::setMassPoint2(MassPoint* pMassPoint2)
{
    setMassPoints(mMassPoint1, pMassPoint2);
}

void
Spring::setMassPoints(MassPoint* pMassPoint1, MassPoint* pMassPoint2)
{
    // points that do not change keep their place in the order of connected springs
    if (pMassPoint1 != mMassPoint1)
    {
        disconnect(mMassPoint1);
        mMassPoint1 = pMassPoint1;
        connect(mMassPoint1);
    }
    if (pMassPoint2 != mMassPoint2)
    {
        disconnect(mMassPoint2);
        mMassPoint2 = pMassPoint2;
        connect(mMassPoint2);
    }

    update();
}

Spring*
Spring::firstPrevSpring() const
{
    for (Spring* spring : mMassPoint1->mSprings)
    {
        if (spring->mMassPoint2 == mMassPoint1) return spring;
    }

    return nullptr;
}

void
Spring::setSpace(SimulationSpace pSpace)
{
    if (pSpace == mSpace) return;

    mSpace = pSpace;
    update();
}

Eigen::Matrix3f
Spring::refToDirection(const Vectorf<3>& pDirection) const
{
    return mSpace == SimulationSpace::Planar ? MathTools::refToPlanarDirection(pDirection) : MathTools::refToDirection(pDirection);
}

Vectorf<3>
Spring::prevDirection() const
{
    const Spring* prevSpring = firstPrevSpring();

    return prevSpring != nullptr ? prevSpring->mDirection : MathTools::refDir();
}

void
Spring::update()
{
    updateDirection();
    updateRestDirection();
}

void
Spring::updateDirection()
{
    Vectorf<3>& position1 = mMassPoint1->position();
    Vectorf<3>& position2 = mMassPoint2->position();

    if (position1 == position2)
    {
        const int dim = mSpace == SimulationSpace::Planar ? 2 : 3;

        for (int d = 0; d < dim; ++d)
        {
            const float nudge1 = randomNudge();
            const float nudge2 = randomNudge();

            // fixed points stay where they are, unless both are fixed
            if (mMassPoint1->mass() > 0.0f || mMassPoint2->mass() <= 0.0f) position1[d] += nudge1;
            if (mMassPoint2->mass() > 0.0f || mMassPoint1->mass() <= 0.0f) position2[d] += nudge2;
        }
    }

    mDirection = position2 - position1;
    mLength = mDirection.norm();
    if (mLength > 0.0f) mDirection /= mLength;
}

void
Spring::connect(MassPoint* pMassPoint)
{
    pMassPoint->mSprings.push_back(this);
}

void
Spring::disconnect(MassPoint* pMassPoint)
{
    std::vector<Spring*>& springs = pMassPoint->mSprings;
    springs.erase(std::remove(springs.begin(), springs.end(), this), springs.end());
}
