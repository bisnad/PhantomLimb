/** \file dab_pl_sim_skeleton_attachment.cpp
*/

#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const float sMinDistance = 0.002f; ///< points that are closer than this are attached completely

} // namespace

SkeletonAttachment::SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const std::string& pJoint)
: mName(pName)
, mBodySegment(BodySimulation::get().bodySegment(pSegmentName))
, mMassPointIndex(static_cast<int>(pMassPointIndex))
, mSpringIndex(-1)
, mSkeletonIndex(pSkeletonIndex)
, mJoint1(pJoint)
, mJoint2(pJoint)
, mOffset(0.0f)
, mMirrored(false)
, mStiffness(1.0f)
, mFullyAttached(false)
{
    BodySimulation::get().addSkeletonAttachment(this);
}

SkeletonAttachment::SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const std::string& pJoint1, const std::string& pJoint2, float pOffset, bool pMirrored)
: mName(pName)
, mBodySegment(BodySimulation::get().bodySegment(pSegmentName))
, mMassPointIndex(-1)
, mSpringIndex(static_cast<int>(pSpringIndex))
, mSkeletonIndex(pSkeletonIndex)
, mJoint1(pJoint1)
, mJoint2(pJoint2)
, mOffset(pOffset)
, mMirrored(pMirrored)
, mStiffness(1.0f)
, mFullyAttached(false)
{
    BodySimulation::get().addSkeletonAttachment(this);
}

SkeletonAttachment::SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, SkeletonJoint pJoint)
: SkeletonAttachment(pName, pSegmentName, pMassPointIndex, pSkeletonIndex, Skeleton::jointName(pJoint))
{}

SkeletonAttachment::SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, SkeletonJoint pJoint1, SkeletonJoint pJoint2, float pOffset, bool pMirrored)
: SkeletonAttachment(pName, pSegmentName, pSpringIndex, pSkeletonIndex, Skeleton::jointName(pJoint1), Skeleton::jointName(pJoint2), pOffset, pMirrored)
{}

SkeletonAttachment::~SkeletonAttachment()
{
    BodySimulation::get().removeSkeletonAttachment(this);
    for (HeldPoint& heldPoint : mHeldPoints) release(heldPoint);
}

bool
SkeletonAttachment::valid() const
{
    const Skeleton* skeleton = BodySimulation::get().skeleton(mSkeletonIndex);
    if (skeleton == nullptr || findPoints()[0] == nullptr) return false;

    const std::array<int, 2> joints = findJoints(*skeleton);
    return joints[0] >= 0 && joints[1] >= 0;
}

std::array<int, 2>
SkeletonAttachment::findJoints(const Skeleton& pSkeleton) const
{
    return { { pSkeleton.format()->findJoint(mJoint1), pSkeleton.format()->findJoint(mJoint2) } };
}

void
SkeletonAttachment::setStiffness(float pStiffness)
{
    mStiffness = std::max(0.0f, std::min(pStiffness, 1.0f));
}

std::array<MassPoint*, 2>
SkeletonAttachment::findPoints() const
{
    std::array<MassPoint*, 2> points = { { nullptr, nullptr } };
    if (mBodySegment == nullptr) return points;

    if (mMassPointIndex >= 0)
    {
        points[0] = mBodySegment->massPoint(mMassPointIndex);
    }
    else if (DirSpring* spring = mBodySegment->spring(mSpringIndex))
    {
        points = { { spring->massPoint1(), spring->massPoint2() } };
        if (mMirrored) std::swap(points[0], points[1]);
    }

    return points;
}

const SkeletonAttachment::HeldPoint*
SkeletonAttachment::otherHolder(const MassPoint* pPoint) const
{
    for (const SkeletonAttachment* attachment : BodySimulation::get().skeletonAttachments())
    {
        if (attachment == this) continue;

        for (const HeldPoint& heldPoint : attachment->mHeldPoints)
        {
            if (heldPoint.mPoint == pPoint) return &heldPoint;
        }
    }

    return nullptr;
}

void
SkeletonAttachment::hold(HeldPoint& pHeldPoint, MassPoint* pPoint)
{
    if (pHeldPoint.mPoint == pPoint) return;

    release(pHeldPoint);
    if (pPoint == nullptr) return;

    // another attachment may have changed the mass already
    const HeldPoint* holder = otherHolder(pPoint);
    pHeldPoint.mPoint = pPoint;
    pHeldPoint.mOriginalMass = holder != nullptr ? holder->mOriginalMass : pPoint->mass();
}

void
SkeletonAttachment::release(HeldPoint& pHeldPoint)
{
    MassPoint* point = pHeldPoint.mPoint;
    pHeldPoint.mPoint = nullptr;
    if (point == nullptr || otherHolder(point) != nullptr) return;

    // the point may have been deleted together with its spring
    const std::vector<MassPoint*>& points = SpringSimulation::get().massPoints();
    if (std::find(points.begin(), points.end(), point) != points.end()) point->setMass(pHeldPoint.mOriginalMass);
}

bool
SkeletonAttachment::moveTo(MassPoint* pPoint, const Vectorf<3>& pTarget) const
{
    const Vectorf<3> position = pPoint->position();
    const bool attached = (pTarget - position).norm() < sMinDistance;
    pPoint->setPosition(attached ? pTarget : Vectorf<3>(position + (pTarget - position) * mStiffness));

    return attached;
}

bool
SkeletonAttachment::update()
{
    const Skeleton* skeleton = BodySimulation::get().skeleton(mSkeletonIndex);
    const std::array<MassPoint*, 2> points = findPoints();
    std::array<int, 2> joints = { { -1, -1 } };
    if (skeleton != nullptr && skeleton->active()) joints = findJoints(*skeleton);

    if (joints[0] < 0 || joints[1] < 0 || points[0] == nullptr)
    {
        for (HeldPoint& heldPoint : mHeldPoints) release(heldPoint);
        mFullyAttached = false;
        return false;
    }

    for (size_t pI = 0; pI < points.size(); ++pI) hold(mHeldPoints[pI], points[pI]);

    Vectorf<3> position1 = skeleton->jointPosition(joints[0]);
    Vectorf<3> position2 = skeleton->jointPosition(joints[1]);
    if (SpringSimulation::get().space() == SimulationSpace::Planar) position1.z() = position2.z() = 0.0f;

    // points with a mass of zero are not moved by forces
    points[0]->setMass(0.0f);

    if (points[1] == nullptr)
    {
        mFullyAttached = moveTo(points[0], position1);
        return true;
    }

    // The second point can be moved by forces, but is put back in each step. Its mass is the one of the
    // original software.
    points[1]->setMass(1.0f);

    Vectorf<3> direction = position2 - position1;
    if (direction.norm() == 0.0f) return false; // no direction: stay where you are
    direction.normalize();

    const Vectorf<3> start = position2 + direction * mOffset;
    const Vectorf<3> end = start + direction * mBodySegment->spring(mSpringIndex)->restLength();
    const bool startAttached = moveTo(points[0], start);
    const bool endAttached = moveTo(points[1], end);
    mFullyAttached = startAttached && endAttached;

    return true;
}
