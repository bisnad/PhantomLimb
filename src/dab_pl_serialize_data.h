/** \file dab_pl_serialize_data.h
*   The content of simulation and creature files.
*/

#pragma once

#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_ground.h"
#include "dab_pl_sim_skeleton.h"
#include "dab_pl_sim_spring.h"

#include <string>
#include <utility>
#include <vector>

namespace dab
{

namespace pl
{

struct NeuronData
{
    std::string mName;
    float mActivity = 0.0f;
    float mNextActivity = 0.0f; ///< differs from mActivity if a sensor has changed it
    float mMinActivity = 0.0f;
    float mMaxActivity = 1.0f;
    float mGain = 0.0f;
    float mDecay = 0.0f;
    float mFireThreshold = 1.0f;
    float mFireDecay = 1.0f;
    int mRefractoryPeriod = 0;
    int mCurrentRefractoryPeriod = 0;
};

struct ConnectionData
{
    std::string mNeuron1;
    std::string mNeuron2;
    float mScale = 1.0f;
    int mDelay = 0;
    std::vector<std::pair<int, float>> mSignals; ///< remaining delay and value
};

struct MassPointData
{
    float mMass = 0.0f;
    Vectorf<3> mPosition = Vectorf<3>::Zero();
    Vectorf<3> mVelocity = Vectorf<3>::Zero();
};

struct SpringData
{
    int mMassPoint1 = 0;
    int mMassPoint2 = 0;
    float mRestLength = 0.0f;
    Vectorf<3> mRestDirection = Vectorf<3>::UnitX();
    float mStiffness = 0.0f;
    float mDirStiffness = 0.0f;
    SpringType mType = SpringType::Directed;
    float mDamping = 0.0f;

    // only for angled springs
    bool mTwistKnown = false; ///< not in files from before springs could roll
    float mTwistStiffness = 0.0f;
    float mRestTwist = 0.0f;
    Vectorf<3> mNormal = Vectorf<3>::UnitY();
    float mRollSpeed = 0.0f;
};

/// A motor or sensor.
struct ActuatorData
{
    enum class Type { Direction, Angle, Length, Touch }; ///< touch: only for sensors

    std::string mName;
    std::string mNeuron;
    std::string mSegment;
    int mSpring = 0;
    Type mType = Type::Direction;
    Vectorf<3> mMinDirection = Vectorf<3>::Zero();
    Vectorf<3> mMaxDirection = Vectorf<3>::Zero();
    Vectorf<3> mMinAngles = Vectorf<3>::Zero(); ///< angle 1, angle 2 and twist
    Vectorf<3> mMaxAngles = Vectorf<3>::Zero();
    float mMinLength = 0.0f;
    float mMaxLength = 0.0f;
    float mMinTouch = 0.0f;
    float mMaxTouch = 1.0f;
    float mMinActivity = 0.0f; ///< only for motors
    float mMaxActivity = 1.0f; ///< only for motors
    float mEffectScale = 1.0f;
};

struct SegmentData
{
    std::string mName;
    std::vector<int> mSprings;
    std::vector<float> mWidthProfile;
    Vectorf<3> mRootPosition = Vectorf<3>::Zero();

    // values for new springs
    SpringType mSpringType = SpringType::Directed;
    float mSpringLength = 0.0f;
    float mPointMass = 0.0f;
    float mSpringLengthStiffness = 0.0f;
    float mSpringDirStiffness = 0.0f;
    float mSpringTwistStiffness = 0.0f;
    float mSpringDamping = 0.0f;
    float mWidth = 0.0f;

    bool mRootFixed = false;
    bool mTipFixed = false;

    int mPreviousSegment = -1;
    int mAttachmentIndex = -1;

    std::vector<std::string> mBoundaries; ///< the latest assignment comes first
};

/// One or several creatures. Springs, mass points and segments are referred to by their index.
struct CreatureData
{
    std::vector<NeuronData> mNeurons;
    std::vector<ConnectionData> mConnections;
    std::vector<MassPointData> mMassPoints;
    std::vector<SpringData> mSprings;
    std::vector<SegmentData> mSegments;
    std::vector<ActuatorData> mMotors;
    std::vector<ActuatorData> mSensors;
};

struct AttractionData
{
    std::string mName;
    std::string mSegment;
    unsigned int mMassPoint = 0;
    Vectorf<3> mPosition = Vectorf<3>::Zero();
    float mForce = 0.0f;
};

struct SkeletonAttachmentData
{
    std::string mName;
    std::string mSegment;
    int mMassPoint = -1; ///< -1 if a spring is attached
    int mSpring = -1;
    int mSkeleton = 0;
    std::string mJoint1;
    std::string mJoint2; ///< same as mJoint1 if a mass point is attached
    float mOffset = 0.0f;
    bool mMirrored = false;
    float mStiffness = 1.0f;

    /// The masses without the attachment, or empty if the points are not held at the moment. Not known in
    /// files of the original software.
    bool mMassesKnown = false;
    std::vector<float> mMasses;
};

struct SimulationData
{
    enum class Space { Unknown, Spatial, Planar }; ///< unknown in files of the original software

    float mStepSize = 0.05f;
    int mStepCount = 1;
    Space mSpace = Space::Unknown;
    Vectorf<3> mGravity = Vectorf<3>::Zero();
    bool mDampingKnown = true; ///< old files of the original software don't contain the damping
    float mDamping = 0.0f;
    float mViscosityScale = 0.0f;
    float mPropulsionScale = 0.0f;
    bool mPhysicalMedium = false; ///< missing in files of the original software, like the next two values
    float mDrag = 3.0f;
    float mDragRatio = 2.0f;
    Ground mGround; ///< missing in files of the original software
    SegmentData mSegmentDefaults; ///< only the values for new springs
    std::vector<Boundary> mBoundaries;
    std::vector<AttractionData> mAttractions;
    int mSkeletonCount = 0;
    std::vector<SkeletonTrackData> mSkeletons; ///< missing in files of the original software
    std::vector<ActuatorData> mSkeletonSensors; ///< they have no segment and no spring index
    std::vector<SkeletonAttachmentData> mSkeletonAttachments;
    CreatureData mCreatures;
};

/// Converts the data to and from the JSON format of the original software. Additional values of this
/// version are optional, so files can be exchanged in both directions.
///
/// The read functions throw a SerializeException if something is missing, or if the parts of the creatures
/// don't fit together. The write functions throw one if a number is infinite or not a number.
class SerializeFormat
{
public:
    static std::string write(const SimulationData& pData);
    static std::string write(const CreatureData& pData);
    static SimulationData readSimulation(const std::string& pText);

    /// With the creatures of another file, which replace those of the simulation.
    static SimulationData readSimulation(const std::string& pText, const std::string& pCreatureText);
    static CreatureData readCreature(const std::string& pText);
};

} // namespace pl

} // namespace dab
