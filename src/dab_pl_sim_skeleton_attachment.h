/** \file dab_pl_sim_skeleton_attachment.h
*/

#pragma once

#include "dab_pl_sim_skeleton.h"

#include <array>
#include <string>

namespace dab
{

namespace pl
{

class BodySegment;
class MassPoint;

/// Connects a body segment to a skeleton. There are two kinds:
///
/// - A mass point follows a joint.
/// - A spring extends a bone: it starts at the second joint, and has the direction from the first to the
///   second joint. The rest of the creature follows.
///
/// Attachments register themselves with the BodySimulation, and are deleted together with their segment.
/// They have no effect while the skeleton is not active, or if segment, spring, mass point or joint don't
/// exist. The creature then moves freely. Joints are searched by name, so a skeleton can change its format.
class SkeletonAttachment
{
public:
    friend class BodySimulation;
    friend class SerializeTools;

    /// A mass point follows a joint.
    SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const std::string& pJoint);
    SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, SkeletonJoint pJoint);

    /// A spring extends a bone. pOffset is the distance between the second joint and the spring. If pMirrored
    /// is true, the spring is turned around, so that its end is attached to the joint.
    SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const std::string& pJoint1, const std::string& pJoint2, float pOffset, bool pMirrored = false);
    SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, SkeletonJoint pJoint1, SkeletonJoint pJoint2, float pOffset, bool pMirrored = false);

    /// Mass points get their original mass back.
    ~SkeletonAttachment();

    SkeletonAttachment(const SkeletonAttachment& pAttachment) = delete;
    SkeletonAttachment& operator=(const SkeletonAttachment& pAttachment) = delete;

    const std::string& name() const { return mName; }
    const BodySegment* segment() const { return mBodySegment; }
    int massPointIndex() const { return mMassPointIndex; } ///< -1 if a spring is attached
    int springIndex() const { return mSpringIndex; } ///< -1 if a mass point is attached
    unsigned int skeletonIndex() const { return mSkeletonIndex; }
    const std::string& joint1() const { return mJoint1; }
    const std::string& joint2() const { return mJoint2; } ///< same as joint1() if a mass point is attached
    bool mirrored() const { return mMirrored; }

    /// Whether segment, spring or mass point, and skeleton with these joints exist.
    bool valid() const;

    float offset() const { return mOffset; }
    void setOffset(float pOffset) { mOffset = pOffset; }

    /// How far the points move towards the skeleton in each step of the spring simulation, between 0 (not
    /// at all) and 1 (all the way, the default). Use small values to attach a creature smoothly.
    float stiffness() const { return mStiffness; }
    void setStiffness(float pStiffness);

    /// Whether the creature has reached the skeleton.
    bool fullyAttached() const { return mFullyAttached; }

    /// Moves the points. Returns false if nothing was moved.
    bool update();

protected:
    /// A mass point that is moved by this attachment. It has another mass during this time.
    struct HeldPoint
    {
        MassPoint* mPoint = nullptr;
        float mOriginalMass = 0.0f;
    };

    /// The indices of the joints, or -1 for those that don't exist in the format of the skeleton.
    std::array<int, 2> findJoints(const Skeleton& pSkeleton) const;

    /// The mass points to attach. The second one is nullptr if it is not a spring.
    std::array<MassPoint*, 2> findPoints() const;

    void hold(HeldPoint& pHeldPoint, MassPoint* pPoint);
    void release(HeldPoint& pHeldPoint);
    const HeldPoint* otherHolder(const MassPoint* pPoint) const; ///< another attachment that holds the same point

    /// Returns true if the point is at the target.
    bool moveTo(MassPoint* pPoint, const Vectorf<3>& pTarget) const;

    std::string mName;
    BodySegment* mBodySegment;
    int mMassPointIndex;
    int mSpringIndex;
    unsigned int mSkeletonIndex;
    std::string mJoint1;
    std::string mJoint2;
    float mOffset;
    bool mMirrored;
    float mStiffness;
    bool mFullyAttached;
    std::array<HeldPoint, 2> mHeldPoints;
};

} // namespace pl

} // namespace dab
