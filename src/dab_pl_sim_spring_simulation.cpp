/** \file dab_pl_sim_spring_simulation.cpp
 */

#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

SpringSimulation::SpringSimulation()
: mSpace(SimulationSpace::Spatial)
, mGravity(Vectorf<3>::Zero())
, mDamping(0.1f)
, mViscosityScale(0.02f)
, mPropulsionScale(0.02f)
{}

void
SpringSimulation::setSpace(SimulationSpace pSpace)
{
    mSpace = pSpace;

    for (Spring* spring : mSprings) spring->setSpace(mSpace);
    update();
}

void
SpringSimulation::keepInSpace(MassPoint* pMassPoint) const
{
    if (mSpace != SimulationSpace::Planar) return;

    pMassPoint->position().z() = 0.0f;
    pMassPoint->velocity().z() = 0.0f;
    pMassPoint->force().z() = 0.0f;
}

void
SpringSimulation::addSpring(Spring* pSpring)
{
    mSprings.push_back(pSpring);

    addMassPoint(pSpring->massPoint1());
    addMassPoint(pSpring->massPoint2());

    pSpring->setSpace(mSpace);
    if (mSpace == SimulationSpace::Planar) pSpring->update();
}

void
SpringSimulation::addSpring(AngledSpring* pSpring)
{
    addSpring(static_cast<Spring*>(pSpring));
    mAngledSprings.push_back(pSpring);
}

void
SpringSimulation::addSpring(DirSpring* pSpring)
{
    if (AngledSpring* angledSpring = dynamic_cast<AngledSpring*>(pSpring))
    {
        addSpring(angledSpring);
        return;
    }

    addSpring(static_cast<Spring*>(pSpring));
    mDirSprings.push_back(pSpring);
}

void
SpringSimulation::removeSpring(Spring* pSpring)
{
    mSprings.erase(std::remove(mSprings.begin(), mSprings.end(), pSpring), mSprings.end());
    mDirSprings.erase(std::remove(mDirSprings.begin(), mDirSprings.end(), pSpring), mDirSprings.end());
    mAngledSprings.erase(std::remove(mAngledSprings.begin(), mAngledSprings.end(), pSpring), mAngledSprings.end());

    if (!checkMassPointInSpring(pSpring->massPoint1())) removeMassPoint(pSpring->massPoint1());
    if (!checkMassPointInSpring(pSpring->massPoint2())) removeMassPoint(pSpring->massPoint2());
}

void
SpringSimulation::addMassPoint(MassPoint* pMassPoint)
{
    if (std::find(mMassPoints.begin(), mMassPoints.end(), pMassPoint) == mMassPoints.end())
    {
        mMassPoints.push_back(pMassPoint);
        keepInSpace(pMassPoint);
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
        const Eigen::Matrix3f prefRotation = spring->refToDirection(spring->worldRestDir());
        const Vectorf<3> leverDirs[] = { prefRotation.col(1), -prefRotation.col(1), prefRotation.col(2), -prefRotation.col(2) };
        const Vectorf<3> hingeToTip = tipPos - hingePos;
        const float prefDistance = std::sqrt(1.0f + spring->length() * spring->length()); // the same for all levers
        Vectorf<3> force = Vectorf<3>::Zero();

        for (const Vectorf<3>& leverDir : leverDirs)
        {
            const Vectorf<3> leverToTip = hingeToTip - leverDir;
            const float distance = leverToTip.norm();
            if (distance > 0.0f) force += leverToTip * ((prefDistance - distance) / distance);
        }
        force *= spring->dirStiffness() * leverForceScale;
        force += (hinge->velocity() - tip->velocity()) * spring->damping();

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
SpringSimulation::updateAngle()
{
    // A torque turns the spring towards its preferred direction, and the previous spring the
    // opposite way. Each torque is made of two opposite forces at the ends of its spring.
    const float dampingScale = 0.25f; // keeps long chains stable if the damping is strong
    const float minLength = 1e-6f;

    for (AngledSpring* spring : mAngledSprings)
    {
        if (spring->angleStiffness() <= 0.0f) continue;

        Spring* prevSpring = spring->firstPrevSpring();
        if (prevSpring == nullptr) continue;

        const float length = spring->length();
        const float prevLength = prevSpring->length();
        if (length < minLength || prevLength < minLength) continue;

        MassPoint* tip = spring->massPoint2();
        MassPoint* hinge = spring->massPoint1();
        MassPoint* root = prevSpring->massPoint1();
        const Vectorf<3>& dir = spring->direction();
        const Vectorf<3>& prevDir = prevSpring->direction();

        // shortest turn to the preferred direction
        Vectorf<3> axis = dir.cross(spring->worldRestDir());
        const float sine = axis.norm();
        const float cosine = dir.dot(spring->worldRestDir());
        if (sine > 1e-6f) axis /= sine;
        else axis = spring->refToDirection(dir) * Vectorf<3>::UnitZ(); // (nearly) 0 or 180 degrees: any axis will do
        const float angle = std::atan2(sine, cosine);

        // how fast the joint is turning
        const Vectorf<3> turn = dir.cross(tip->velocity() - hinge->velocity()) / length;
        const Vectorf<3> prevTurn = prevDir.cross(hinge->velocity() - root->velocity()) / prevLength;

        // The lever arm makes the stiffness comparable to that of the other springs, whatever the
        // lengths are. Using the shorter spring keeps very short springs stable.
        const float arm = std::min(length, prevLength);
        const Vectorf<3> torque = (axis * angle * spring->angleStiffness() - (turn - prevTurn) * spring->damping() * dampingScale) * arm * arm;

        const Vectorf<3> tipForce = torque.cross(dir) / length;
        const Vectorf<3> rootForce = torque.cross(prevDir) / prevLength;

        tip->addForce(tipForce);
        root->addForce(rootForce);
        hinge->addForce(-tipForce - rootForce);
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

    for (Spring* spring : mSprings) spring->massPoint1()->mPropelled = false;

    for (Spring* spring : mSprings)
    {
        MassPoint* point1 = spring->massPoint1();
        const MassPoint* point2 = spring->massPoint2();

        // each point is propelled only by the first spring that starts there
        if (point1->mPropelled) continue;
        point1->mPropelled = true;

        const Vectorf<3>& velocity = point1->velocity();
        const Vectorf<3> velocityDiff = velocity - point2->velocity();
        const Vectorf<3> velocitySum = velocity + point2->velocity();
        const float sumSpeed = velocitySum.norm();
        if (velocityDiff.norm() < minSpeed || sumSpeed < minSpeed) continue;

        // The forces do not depend on the spring length, as in the original software.
        const Vectorf<3>& dir = spring->direction();

        // propulsion: sideways movement relative to the other point pushes the point along the spring
        const float sidewaysDiff = (velocityDiff - dir * dir.dot(velocityDiff)).norm();
        const Vectorf<3> propulsionForce = dir * -sidewaysDiff * mPropulsionScale;

        // viscosity: slows down sideways movement
        Vectorf<3> normal = velocity - dir * dir.dot(velocity);
        const float sidewaysSpeed = normal.norm();
        if (sidewaysSpeed > 0.0f) normal /= sidewaysSpeed;
        Vectorf<3> viscosityForce = normal * std::abs(velocitySum.dot(normal)) / sumSpeed * velocity.norm() * mViscosityScale;
        viscosityForce += dir * sidewaysSpeed * mViscosityScale;

        point1->addForce(propulsionForce - viscosityForce);
    }
}

void
SpringSimulation::solve(const Solver& pSolver, const ForceFunction& pAddForces)
{
    mMovingPoints.clear();

    for (MassPoint* point : mMassPoints)
    {
        keepInSpace(point);
        if (point->mass() > 0.0f) mMovingPoints.push_back(point);
    }

    const int pointCount = static_cast<int>(mMovingPoints.size());
    Solver::Vectors startPositions(3, pointCount);
    Solver::Vectors startVelocities(3, pointCount);
    Solver::Vectors externalForces(3, pointCount);

    for (int pI = 0; pI < pointCount; ++pI)
    {
        startPositions.col(pI) = mMovingPoints[pI]->position();
        startVelocities.col(pI) = mMovingPoints[pI]->velocity();
        externalForces.col(pI) = mMovingPoints[pI]->force();
    }

    const auto calcAccelerations = [&](const Solver::Vectors& pPositions, const Solver::Vectors& pVelocities, Solver::Vectors& pAccelerations)
    {
        bool moved = false;

        for (int pI = 0; pI < pointCount; ++pI)
        {
            MassPoint* point = mMovingPoints[pI];

            if (point->position() != pPositions.col(pI))
            {
                point->position() = pPositions.col(pI);
                moved = true;
            }
            point->velocity() = pVelocities.col(pI);
            point->force() = externalForces.col(pI);
        }

        if (moved) updateSprings();
        pAddForces();

        pAccelerations.resize(3, pointCount);

        for (int pI = 0; pI < pointCount; ++pI)
        {
            MassPoint* point = mMovingPoints[pI];
            Vectorf<3>& force = point->force();

            for (int d = 0; d < 3; ++d)
            {
                if (std::isnan(force[d])) force[d] = 0.0f;
            }
            if (mSpace == SimulationSpace::Planar) force.z() = 0.0f;

            pAccelerations.col(pI) = force / point->mass();
        }
    };

    Solver::Vectors positions = startPositions;
    Solver::Vectors velocities = startVelocities;
    pSolver.solve(positions, velocities, calcAccelerations);

    for (int pI = 0; pI < pointCount; ++pI)
    {
        for (int d = 0; d < 3; ++d)
        {
            // keep the previous values if the results are invalid
            const float position = positions(d, pI);
            const float velocity = velocities(d, pI);
            mMovingPoints[pI]->position()[d] = std::isnan(position) ? startPositions(d, pI) : position;
            mMovingPoints[pI]->velocity()[d] = std::isnan(velocity) ? startVelocities(d, pI) : velocity;
        }
    }

    for (MassPoint* point : mMassPoints) point->setForce(Vectorf<3>::Zero());

    update();
}

void
SpringSimulation::update()
{
    for (MassPoint* point : mMassPoints) keepInSpace(point);

    updateSprings();
}

void
SpringSimulation::updateSprings()
{
    for (Spring* spring : mSprings) spring->updateDirection();
    for (Spring* spring : mSprings) spring->updateRestDirection();
}
