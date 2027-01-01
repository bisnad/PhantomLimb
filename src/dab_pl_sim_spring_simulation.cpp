/** \file dab_pl_sim_spring_simulation.cpp
 */

#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

SpringSimulation::SpringSimulation()
: mGravity(Vectorf<3>::Zero())
, mDamping(0.1f)
, mViscosityScale(0.02f)
, mPropulsionScale(0.02f)
{}

void
SpringSimulation::addSpring(Spring* pSpring)
{
    mSprings.push_back(pSpring);

    addMassPoint(pSpring->massPoint1());
    addMassPoint(pSpring->massPoint2());
}

void
SpringSimulation::addSpring(DirSpring* pSpring)
{
    addSpring(static_cast<Spring*>(pSpring));
    mDirSprings.push_back(pSpring);
}

void
SpringSimulation::removeSpring(Spring* pSpring)
{
    mSprings.erase(std::remove(mSprings.begin(), mSprings.end(), pSpring), mSprings.end());
    mDirSprings.erase(std::remove(mDirSprings.begin(), mDirSprings.end(), pSpring), mDirSprings.end());

    if (!checkMassPointInSpring(pSpring->massPoint1())) removeMassPoint(pSpring->massPoint1());
    if (!checkMassPointInSpring(pSpring->massPoint2())) removeMassPoint(pSpring->massPoint2());
}

void
SpringSimulation::addMassPoint(MassPoint* pMassPoint)
{
    if (std::find(mMassPoints.begin(), mMassPoints.end(), pMassPoint) == mMassPoints.end())
    {
        mMassPoints.push_back(pMassPoint);
    }
}

void
SpringSimulation::removeMassPoint(MassPoint* pMassPoint)
{
    mMassPoints.erase(std::remove(mMassPoints.begin(), mMassPoints.end(), pMassPoint), mMassPoints.end());
}

bool
SpringSimulation::checkMassPointInSpring(const MassPoint* pMassPoint) const
{
    return std::any_of(mSprings.begin(), mSprings.end(), [pMassPoint](const Spring* pSpring)
    {
        return pSpring->massPoint1() == pMassPoint || pSpring->massPoint2() == pMassPoint;
    });
}

void
SpringSimulation::updateLength()
{
    for (Spring* spring : mSprings)
    {
        MassPoint* point1 = spring->massPoint1();
        MassPoint* point2 = spring->massPoint2();

        Vectorf<3> force = spring->direction() * spring->stiffness() * (spring->length() - spring->restLength());
        force += (point2->velocity() - point1->velocity()) * spring->damping();

        point1->addForce(force);
        point2->addForce(-force);
    }
}

void
SpringSimulation::updateDir()
{
    // The preferred direction is held by four levers of length 1. They stand at the hinge,
    // perpendicular to the preferred direction. Each one pushes or pulls the tip until its
    // distance to the tip is the same as if the spring had its preferred direction.
    const Vectorf<3> leverDirs[] =
    {
        Vectorf<3>::UnitY(), -Vectorf<3>::UnitY(),
        Vectorf<3>::UnitZ(), -Vectorf<3>::UnitZ()
    };
    const float leverForceScale = 0.25f;
    const float tipForceScale = 0.5f;
    const float rootForceScale = 0.5f;

    for (DirSpring* spring : mDirSprings)
    {
        if (spring->dirStiffness() <= 0.0f) continue;

        Spring* prevSpring = spring->firstPrevSpring();
        if (prevSpring == nullptr) continue;

        MassPoint* tip = spring->massPoint2();
        MassPoint* hinge = spring->massPoint1();
        const Vectorf<3>& tipPos = tip->position();
        const Vectorf<3>& hingePos = hinge->position();
        const Vectorf<3>& rootPos = prevSpring->massPoint1()->position();
        const Vectorf<3> prefTipPos = hingePos + spring->worldRestDir() * spring->length();

        // levers
        const Eigen::Quaternionf prefRotation = MathTools::refToDirection(spring->worldRestDir());
        const Vectorf<3> dampingForce = (hinge->velocity() - tip->velocity()) * spring->damping();
        Vectorf<3> force = Vectorf<3>::Zero();

        for (const Vectorf<3>& leverDir : leverDirs)
        {
            const Vectorf<3> leverPos = hingePos + prefRotation * leverDir;
            const Vectorf<3> leverToTip = tipPos - leverPos;
            const float prefDistance = (prefTipPos - leverPos).norm();

            force += leverToTip.normalized() * spring->dirStiffness() * (prefDistance - leverToTip.norm()) * leverForceScale;
            force += dampingForce * leverForceScale;
        }

        // pull the tip towards its preferred position
        force += (prefTipPos - tipPos) * spring->dirStiffness() * tipForceScale;

        // keep the preferred distance between root and tip
        // (scaled by damping instead of stiffness, as in the original software)
        const Vectorf<3> rootToTip = tipPos - rootPos;
        const float prefRootDistance = (prefTipPos - rootPos).norm();
        force += rootToTip.normalized() * (prefRootDistance - rootToTip.norm()) * spring->damping() * rootForceScale;

        tip->addForce(force);
        hinge->addForce(-force);
    }
}

void
SpringSimulation::updateGravity()
{
    // not scaled by mass, as in the original software
    for (MassPoint* point : mMassPoints) point->addForce(mGravity);
}

void
SpringSimulation::updateDamping()
{
    for (MassPoint* point : mMassPoints) point->addForce(point->velocity() * -mDamping);
}

void
SpringSimulation::updatePropulsion()
{
    const float minSpeed = 0.0001f;
    std::vector<MassPoint*> propelledPoints;

    for (Spring* spring : mSprings)
    {
        MassPoint* point1 = spring->massPoint1();
        const MassPoint* point2 = spring->massPoint2();

        // each point is propelled only by the first spring that starts there
        if (std::find(propelledPoints.begin(), propelledPoints.end(), point1) != propelledPoints.end()) continue;
        propelledPoints.push_back(point1);

        const Vectorf<3>& velocity = point1->velocity();
        const Vectorf<3> velocityDiff = velocity - point2->velocity();
        const Vectorf<3> velocitySum = velocity + point2->velocity();
        if (velocityDiff.norm() < minSpeed || velocitySum.norm() < minSpeed) continue;

        // The forces do not depend on the spring length, as in the original software.
        const Vectorf<3>& dir = spring->direction();

        // propulsion: sideways movement relative to the other point pushes the point along the spring
        Vectorf<3> normal = dir.cross(velocityDiff.normalized()).normalized().cross(dir).normalized();
        const Vectorf<3> propulsionForce = dir * -std::abs(velocityDiff.dot(normal)) * mPropulsionScale;

        // viscosity: slows down sideways movement
        normal = dir.cross(velocity.normalized()).normalized().cross(dir).normalized();
        Vectorf<3> viscosityForce = normal * std::abs(velocitySum.normalized().dot(normal)) * velocity.norm() * mViscosityScale;
        viscosityForce += dir * std::abs(velocity.dot(normal)) * mViscosityScale;

        point1->addForce(propulsionForce - viscosityForce);
    }
}

void
SpringSimulation::solve(const LeapFrogSolver& pSolver)
{
    for (MassPoint* point : mMassPoints)
    {
        Vectorf<3>& force = point->force();

        for (int d = 0; d < 3; ++d)
        {
            if (std::isnan(force[d])) force[d] = 0.0f;
        }

        if (point->mass() > 0.0f)
        {
            pSolver.solve(point->position(), point->velocity(), force / point->mass(), point->backupPosition(), point->backupVelocity());
        }

        // keep the previous values if the results are invalid
        for (int d = 0; d < 3; ++d)
        {
            if (std::isnan(point->backupPosition()[d])) point->backupPosition()[d] = point->position()[d];
            if (std::isnan(point->backupVelocity()[d])) point->backupVelocity()[d] = point->velocity()[d];
        }
    }
}

void
SpringSimulation::update()
{
    for (MassPoint* point : mMassPoints) point->update();
    for (Spring* spring : mSprings) spring->update();
}
