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
SpringSimulation::addSpring(AngleSpring* pSpring)
{
    addSpring(static_cast<Spring*>(pSpring));
    mAngleSprings.push_back(pSpring);
}

void
SpringSimulation::addSpring(DirSpring* pSpring)
{
    if (AngleSpring* angleSpring = dynamic_cast<AngleSpring*>(pSpring))
    {
        addSpring(angleSpring);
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
    mAngleSprings.erase(std::remove(mAngleSprings.begin(), mAngleSprings.end(), pSpring), mAngleSprings.end());

    if (!checkMassPointInSpring(pSpring->massPoint1())) removeMassPoint(pSpring->massPoint1());
    if (!checkMassPointInSpring(pSpring->massPoint2())) removeMassPoint(pSpring->massPoint2());
}

void
SpringSimulation::replaceSpring(Spring* pOldSpring, DirSpring* pNewSpring)
{
    const auto index = std::find(mSprings.begin(), mSprings.end(), pOldSpring) - mSprings.begin();

    addSpring(pNewSpring); // first, so that the mass points stay
    removeSpring(pOldSpring);
    if (index < static_cast<std::ptrdiff_t>(mSprings.size())) std::rotate(mSprings.begin() + index, mSprings.end() - 1, mSprings.end());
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
        const Vectorf<3> velocityDiff = point2->velocity() - point1->velocity();
        if (mMedium == Medium::Original) force += velocityDiff * spring->damping();
        // otherwise, this would also slow down a spring that turns, as if it was rubbing against the empty space
        else force += spring->direction() * spring->direction().dot(velocityDiff) * spring->damping();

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

    for (AngleSpring* spring : mAngleSprings)
    {
        if (spring->angleStiffness() <= 0.0f && spring->twistStiffness() <= 0.0f) continue;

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
        else axis = spring->frame().col(2); // (nearly) 0 or 180 degrees: any axis will do
        const float angle = std::atan2(sine, cosine);

        // how fast the joint is turning
        const Vectorf<3> turn = dir.cross(tip->velocity() - hinge->velocity()) / length + dir * spring->rollSpeed();
        const Vectorf<3> prevTurn = prevDir.cross(hinge->velocity() - root->velocity()) / prevLength + prevDir * prevSpring->rollSpeed();

        // The twist changes if the spring rolls, but also if its direction turns around the preferred direction.
        // That is why its torque lies in the middle between both directions. It gets larger if the joint is bent
        // more, which is limited here (from 120 degrees on).
        const float sum = std::max(0.0f, 1.0f + cosine);
        const float scale = sum > 0.5f ? sum : std::max(std::sqrt(0.5f * sum), 1e-3f);
        const Vectorf<3> twistTorque = (dir + spring->worldRestDir()) * (-spring->relTwist() * spring->twistStiffness() / scale);

        // The lever arm makes the stiffness comparable to that of the other springs, whatever the
        // lengths are. Using the shorter spring keeps very short springs stable. The arm depends on the rest
        // lengths, because otherwise the joint would gain energy when its springs are stretched. Only springs that
        // are pressed together to less than half of their length get weaker.
        const float arm = std::min({ spring->restLength(), prevSpring->restLength(), 2.0f * length, 2.0f * prevLength });
        const Vectorf<3> torque = (axis * angle * spring->angleStiffness() + twistTorque - (turn - prevTurn) * spring->damping() * dampingScale) * arm * arm;

        const Vectorf<3> tipForce = torque.cross(dir) / length;
        const Vectorf<3> rootForce = torque.cross(prevDir) / prevLength;

        tip->addForce(tipForce);
        root->addForce(rootForce);
        hinge->addForce(-tipForce - rootForce);

        // what the mass points can't take up makes the springs roll
        spring->addRollTorque(torque.dot(dir));
        prevSpring->addRollTorque(-torque.dot(prevDir));
    }
}

void
SpringSimulation::updateGravity()
{
    // not scaled by mass, as in the original software
    for (MassPoint* point : mMassPoints) point->addForce(mMedium == Medium::Original ? mGravity : Vectorf<3>(mGravity * point->mass()));
}

void
SpringSimulation::updateMedium()
{
    if (mMedium == Medium::Physical)
    {
        updateDrag();
        return;
    }

    updateDamping();
    updatePropulsion();
}

void
SpringSimulation::updateDrag()
{
    // Each small piece of a spring feels a force against its own velocity, which changes evenly from one end to the
    // other. Added up along the spring, and divided between both ends so that the torque is correct, too, this results
    // in the factors 1/3 and 1/6.
    for (Spring* spring : mSprings)
    {
        MassPoint* point1 = spring->massPoint1();
        MassPoint* point2 = spring->massPoint2();
        const Vectorf<3>& dir = spring->direction();

        const auto drag = [&](const Vectorf<3>& pVelocity) -> Vectorf<3>
        {
            const Vectorf<3> along = dir * dir.dot(pVelocity);
            return (along + (pVelocity - along) * mDragRatio) * (-mDrag * spring->length());
        };
        const Vectorf<3> drag1 = drag(point1->velocity());
        const Vectorf<3> drag2 = drag(point2->velocity());

        point1->addForce(drag1 / 3.0f + drag2 / 6.0f);
        point2->addForce(drag1 / 6.0f + drag2 / 3.0f);
    }

    // the same as for a spring that turns around its centre, like the inertia
    for (AngleSpring* spring : mAngleSprings)
    {
        const float length = spring->length();
        spring->addRollTorque(-mDrag * mDragRatio * length * length * length / 12.0f * spring->rollSpeed());
    }
}

void
SpringSimulation::updateDamping()
{
    for (MassPoint* point : mMassPoints) point->addForce(point->velocity() * -mDamping);

    // the same as for two mass points that turn around their centre
    for (AngleSpring* spring : mAngleSprings) spring->addRollTorque(-0.5f * mDamping * spring->restLength() * spring->restLength() * spring->rollSpeed());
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

    // rolling doesn't propel, but the medium slows it down
    for (AngleSpring* spring : mAngleSprings) spring->addRollTorque(-0.5f * mViscosityScale * spring->restLength() * spring->restLength() * spring->rollSpeed());
}

void
SpringSimulation::solve(const Solver& pSolver, const ForceFunction& pAddForces, float pForceScale, const CollideFunction& pCollide)
{
    mMovingPoints.clear();

    for (MassPoint* point : mMassPoints)
    {
        keepInSpace(point);
        if (point->mass() > 0.0f) mMovingPoints.push_back(point);
    }

    mRollingSprings.clear();

    for (AngleSpring* spring : mAngleSprings)
    {
        if (mSpace == SimulationSpace::Spatial && spring->rollInertia() > 0.0f) mRollingSprings.push_back(spring);
    }

    // The solver treats the roll of a spring like an additional point that moves along X.
    const int pointCount = static_cast<int>(mMovingPoints.size());
    const int rollCount = static_cast<int>(mRollingSprings.size());
    Solver::Vectors startPositions = Solver::Vectors::Zero(3, pointCount + rollCount);
    Solver::Vectors startVelocities = Solver::Vectors::Zero(3, pointCount + rollCount);
    Solver::Vectors externalForces(3, pointCount);

    for (int pI = 0; pI < pointCount; ++pI)
    {
        startPositions.col(pI) = mMovingPoints[pI]->position();
        startVelocities.col(pI) = mMovingPoints[pI]->velocity();
        externalForces.col(pI) = mMovingPoints[pI]->force();
    }
    for (int rI = 0; rI < rollCount; ++rI)
    {
        mRollingSprings[rI]->keepFrame();
        startVelocities(0, pointCount + rI) = mRollingSprings[rI]->rollSpeed();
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
        for (int rI = 0; rI < rollCount; ++rI)
        {
            AngleSpring* spring = mRollingSprings[rI];
            const float roll = pPositions(0, pointCount + rI);

            moved = moved || roll != spring->roll();
            spring->setRoll(roll);
            spring->setRollSpeed(pVelocities(0, pointCount + rI));
        }
        for (AngleSpring* spring : mAngleSprings) spring->clearRollTorque();

        if (moved) updateSprings();
        pAddForces();
        if (pForceScale != 1.0f)
        {
            for (int pI = 0; pI < pointCount; ++pI)
            {
                Vectorf<3>& force = mMovingPoints[pI]->force();
                force = externalForces.col(pI) + (force - externalForces.col(pI)) * pForceScale;
            }
            for (AngleSpring* spring : mAngleSprings) spring->addRollTorque((pForceScale - 1.0f) * spring->rollTorque());
        }
        for (AngleSpring* spring : mRollingSprings) addGyroscopicForce(spring);

        pAccelerations = Solver::Vectors::Zero(3, pointCount + rollCount);

        for (int rI = 0; rI < rollCount; ++rI)
        {
            const float acceleration = mRollingSprings[rI]->rollTorque() / mRollingSprings[rI]->rollInertia();
            if (!std::isnan(acceleration)) pAccelerations(0, pointCount + rI) = acceleration;
        }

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
        if (mGround.active() && mGround.collide(startPositions.col(pI), mMovingPoints[pI]->position(), mMovingPoints[pI]->velocity(), pSolver.timeStep()))
        {
            mMovingPoints[pI]->setTouching();
        }
        if (pCollide && pCollide(*mMovingPoints[pI], startPositions.col(pI), pSolver.timeStep())) mMovingPoints[pI]->setTouching();
    }

    for (int rI = 0; rI < rollCount; ++rI)
    {
        AngleSpring* spring = mRollingSprings[rI];
        const float roll = positions(0, pointCount + rI);
        const float speed = velocities(0, pointCount + rI);
        const bool valid = std::isfinite(roll) && std::isfinite(speed);
        spring->setRoll(valid ? roll : 0.0f);
        spring->setRollSpeed(valid ? speed : startVelocities(0, pointCount + rI));
    }

    for (MassPoint* point : mMassPoints) point->setForce(Vectorf<3>::Zero());
    for (AngleSpring* spring : mAngleSprings) spring->clearRollTorque();

    update();
}

void
SpringSimulation::addGyroscopicForce(AngleSpring* pSpring) const
{
    const float minLength = 1e-6f;
    if (pSpring->rollSpeed() == 0.0f || pSpring->length() < minLength) return;

    // turning the axis of a rolling spring needs a torque
    const Vectorf<3>& dir = pSpring->direction();
    const Vectorf<3> velocity = pSpring->massPoint2()->velocity() - pSpring->massPoint1()->velocity();
    const Vectorf<3> dirChange = (velocity - dir * dir.dot(velocity)) / pSpring->length();
    const Vectorf<3> force = dir.cross(dirChange) * (pSpring->rollInertia() * pSpring->rollSpeed() / pSpring->length());

    pSpring->massPoint2()->addForce(force);
    pSpring->massPoint1()->addForce(-force);
}

void
SpringSimulation::update()
{
    for (MassPoint* point : mMassPoints) keepInSpace(point);

    updateSprings();
    for (AngleSpring* spring : mAngleSprings) spring->keepFrame();
}

void
SpringSimulation::updateSprings()
{
    for (Spring* spring : mSprings) spring->updateDirection();
    for (Spring* spring : mSprings) spring->updateRestDirection();
}
