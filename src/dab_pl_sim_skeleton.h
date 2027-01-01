/** \file dab_pl_sim_skeleton.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class DirSpring;
class MassPoint;

/// In the order in which the tracking software sends them.
enum class SkeletonJoint
{
    Torso, Head, LeftShoulder, RightShoulder, LeftElbow, RightElbow, Neck, LeftHand, RightHand,
    LeftHip, RightHip, LeftKnee, RightKnee, LeftFoot, RightFoot
};

/// The position of a tracked person at one moment.
struct SkeletonTrackData
{
    static const int sJointCount = 15;

    int mSkeletonId = 0;
    bool mValid = false; ///< false if the person is not visible at the moment
    std::array<Vectorf<3>, sJointCount> mPositions; ///< not used if mValid is false

    Vectorf<3>& position(SkeletonJoint pJoint) { return mPositions[static_cast<int>(pJoint)]; }
    const Vectorf<3>& position(SkeletonJoint pJoint) const { return mPositions[static_cast<int>(pJoint)]; }
};

/// A tracked person. Creatures can be connected to it in two ways: with a SkeletonAttachment, or with
/// neural connections from the neurons of the skeleton.
///
/// Each joint has a neuron, such as "Skeleton0_LeftHandNeuron". Except for the torso, a sensor changes its
/// activity depending on the direction of a bone. The sensors are updated by the BodySimulation.
///
/// The bones are springs, but they are not part of the SpringSimulation. Use
/// BodySimulation::addSkeletons() to create skeletons.
class Skeleton
{
public:
    /// Uses neurons with the right names if there are any. This is the case if a creature with connections
    /// to this skeleton has been loaded before.
    explicit Skeleton(int pId);

    /// Also deletes its neurons and sensors.
    ~Skeleton();

    Skeleton(const Skeleton& pSkeleton) = delete;
    Skeleton& operator=(const Skeleton& pSkeleton) = delete;

    int id() const { return mId; }

    /// Whether the person is visible at the moment.
    bool active() const { return mActive; }

    /// The last known position.
    const Vectorf<3>& jointPosition(SkeletonJoint pJoint) const { return mPositions[static_cast<int>(pJoint)]; }

    /// In the order of the sensors.
    const std::vector<std::unique_ptr<DirSpring>>& bones() const { return mBones; }

    /// Ignores data for other skeletons, and data with invalid numbers.
    void update(const SkeletonTrackData& pTrackData);

    static const std::string& jointName(SkeletonJoint pJoint);

    /// Returns false if there is no joint with this name.
    static bool findJoint(const std::string& pName, SkeletonJoint& pJoint);

    static std::string neuronName(int pSkeletonId, SkeletonJoint pJoint);

protected:
    void updateBones();

    int mId;
    bool mActive;
    std::array<Vectorf<3>, SkeletonTrackData::sJointCount> mPositions;
    std::array<MassPoint*, SkeletonTrackData::sJointCount> mJoints; ///< deleted by the bones, which also separate joints with the same position
    std::vector<std::unique_ptr<DirSpring>> mBones;
};

} // namespace pl

} // namespace dab
