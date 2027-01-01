/** \file dab_pl_sim_skeleton.h
*/

#pragma once

#include "dab_pl_sim_skeleton_format.h"

#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class DirSpring;
class MassPoint;

/// The position of a tracked person at one moment.
struct SkeletonTrackData
{
    explicit SkeletonTrackData(const std::shared_ptr<const SkeletonFormat>& pFormat = SkeletonFormat::standard())
    : mFormat(pFormat)
    , mPositions(pFormat->jointCount(), Vectorf<3>::Zero())
    {}

    std::shared_ptr<const SkeletonFormat> mFormat;
    int mSkeletonId = 0;
    bool mValid = false; ///< false if the person is not visible at the moment
    std::vector<Vectorf<3>> mPositions; ///< one for each joint. Not used if mValid is false

    // for the standard format

    Vectorf<3>& position(SkeletonJoint pJoint) { return mPositions[static_cast<int>(pJoint)]; }
    const Vectorf<3>& position(SkeletonJoint pJoint) const { return mPositions[static_cast<int>(pJoint)]; }
};

/// A tracked person. Creatures can be connected to it in two ways: with a SkeletonAttachment, or with
/// neural connections from the neurons of the skeleton.
///
/// Each joint has a neuron, such as "Skeleton0_LeftHandNeuron". Except for the root (the torso), a sensor
/// changes its activity depending on the direction of a bone. The sensors are updated by the BodySimulation.
///
/// The joints depend on the format. The functions with a SkeletonJoint are for the standard format.
///
/// The bones are springs, but they are not part of the SpringSimulation. Use
/// BodySimulation::addSkeletons() to create skeletons.
class Skeleton
{
public:
    /// Uses neurons with the right names if there are any. This is the case if a creature with connections
    /// to this skeleton has been loaded before.
    explicit Skeleton(int pId, const std::shared_ptr<const SkeletonFormat>& pFormat = SkeletonFormat::standard());

    /// Also deletes its neurons and sensors.
    ~Skeleton();

    Skeleton(const Skeleton& pSkeleton) = delete;
    Skeleton& operator=(const Skeleton& pSkeleton) = delete;

    int id() const { return mId; }

    const std::shared_ptr<const SkeletonFormat>& format() const { return mFormat; }

    /// Replaces joints, neurons and sensors. Neurons of joints that exist in both formats are kept, and so are
    /// their connections. Nothing happens if the format is the same.
    void setFormat(const std::shared_ptr<const SkeletonFormat>& pFormat);

    /// Whether the person is visible at the moment.
    bool active() const { return mActive; }

    /// The last known position.
    const Vectorf<3>& jointPosition(int pJoint) const { return mPositions[pJoint]; }
    const Vectorf<3>& jointPosition(SkeletonJoint pJoint) const { return mPositions[static_cast<int>(pJoint)]; }

    /// In the order of the sensors.
    const std::vector<std::unique_ptr<DirSpring>>& bones() const { return mBones; }

    /// Ignores data for other skeletons, and data with invalid numbers. If a visible person has another
    /// format, the skeleton changes its format.
    void update(const SkeletonTrackData& pTrackData);

    static const std::string& jointName(SkeletonJoint pJoint);

    static std::string neuronName(int pSkeletonId, SkeletonJoint pJoint);
    static std::string neuronName(int pSkeletonId, const std::string& pJointName);

protected:
    void create(); ///< everything that depends on the format
    void updateBones();

    int mId;
    std::shared_ptr<const SkeletonFormat> mFormat;
    bool mActive;
    std::vector<Vectorf<3>> mPositions;
    std::vector<MassPoint*> mJoints; ///< deleted by the bones, which also separate joints with the same position
    std::vector<std::unique_ptr<DirSpring>> mBones;
};

} // namespace pl

} // namespace dab
