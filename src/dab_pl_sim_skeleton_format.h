/** \file dab_pl_sim_skeleton_format.h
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

/// The joints of the standard format (Kinect), in the order in which the tracking software sends them.
enum class SkeletonJoint
{
    Torso, Head, LeftShoulder, RightShoulder, LeftElbow, RightElbow, Neck, LeftHand, RightHand,
    LeftHip, RightHip, LeftKnee, RightKnee, LeftFoot, RightFoot
};

/// Which joints a skeleton has, and how they are connected. Each tracking system has its own format.
///
/// Formats are loaded from JSON files such as those in configs/skeleton:
/// - "jointNames": the names, in the order in which the positions are sent
/// - "jointChildren": for each joint, the indices of the joints that are connected to it
/// - "jointParents": for each joint, the index of the joint it is connected to, or -1 for the root
///
/// One of the two lists of connections is enough. If both are there, the children are used, and
/// contradictions are listed in warnings(). The values in Details can be added with the same names as there, such
/// as "boneNames".
class SkeletonFormat
{
public:
    /// Has a direction sensor, which changes the activity of the neuron of a joint.
    struct Bone
    {
        std::string mName;
        int mJoint1;
        int mJoint2;
        int mNeuronJoint;
        Vectorf<3> mMinDirection; ///< range of the sensor
        Vectorf<3> mMaxDirection;
    };

    typedef std::array<int, 2> Line; ///< from joint to joint

    /// Additional values. Empty lists are replaced by values that work for all skeletons.
    struct Details
    {
        std::vector<std::string> mBoneNames; ///< of the bone from the parent to each joint. Otherwise the names of the joints
        std::vector<std::array<float, 4>> mSensorRanges; ///< min x, min y, max x, max y for each joint. Otherwise all directions
        std::vector<int> mLimbs; ///< joints whose bones belong to arms and legs. Otherwise all bones
        std::vector<Line> mAdditionalLines; ///< are drawn together with the bones
        std::vector<std::array<float, 3>> mStartPositions; ///< of each joint. Otherwise different positions for all of them

        bool operator==(const Details& pDetails) const
        {
            return mBoneNames == pDetails.mBoneNames && mSensorRanges == pDetails.mSensorRanges && mLimbs == pDetails.mLimbs
                && mAdditionalLines == pDetails.mAdditionalLines && mStartPositions == pDetails.mStartPositions;
        }
    };

    /// The 15 joints of the Kinect, which the original software used. The same as configs/skeleton/Kinect_config.json.
    /// Files without a format have this one.
    static const std::shared_ptr<const SkeletonFormat>& standard();

    /// Each joint except for the root gets a bone to its parent.
    /// Throws a SerializeException if the joints are not one connected tree.
    SkeletonFormat(const std::string& pName, const std::vector<std::string>& pJointNames, const std::vector<int>& pParents, const Details& pDetails);
    SkeletonFormat(const std::string& pName, const std::vector<std::string>& pJointNames, const std::vector<int>& pParents) : SkeletonFormat(pName, pJointNames, pParents, Details()) {}

    /// These throw a SerializeException if the file is missing or not valid. The name of the format is the name
    /// of the file without "_config.json".
    static std::shared_ptr<const SkeletonFormat> load(const std::string& pFileName);
    static std::shared_ptr<const SkeletonFormat> parse(const std::string& pText, const std::string& pName);

    /// A JSON text for parse().
    std::string serialize() const;

    const std::string& name() const { return mName; }
    int jointCount() const { return static_cast<int>(mJointNames.size()); }
    const std::string& jointName(int pJoint) const { return mJointNames[pJoint]; }
    int findJoint(const std::string& pName) const; ///< -1 if there is no joint with this name

    /// A bone comes after the bone it is connected to.
    const std::vector<Bone>& bones() const { return mBones; }

    const std::vector<Line>& lines() const { return mLines; } ///< for drawing
    const std::vector<Line>& limbs() const { return mLimbs; } ///< arms and legs, or all bones if they are not known

    /// Different positions for all joints, until the first tracking data arrives.
    const std::vector<Vectorf<3>>& startPositions() const { return mStartPositions; }

    /// Contradictions in the file the format was loaded from.
    const std::vector<std::string>& warnings() const { return mWarnings; }

    /// Whether everything except for the warnings is the same. The name doesn't matter.
    bool operator==(const SkeletonFormat& pFormat) const;
    bool operator!=(const SkeletonFormat& pFormat) const { return !(*this == pFormat); }

protected:
    std::string mName;
    std::vector<std::string> mJointNames;
    std::vector<int> mParents;
    Details mDetails;
    std::vector<Bone> mBones;
    std::vector<Line> mLines;
    std::vector<Line> mLimbs;
    std::vector<Vectorf<3>> mStartPositions;
    std::vector<std::string> mWarnings;
};

} // namespace pl

} // namespace dab
