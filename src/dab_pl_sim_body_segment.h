/** \file dab_pl_sim_body_segment.h
* manages the mechanical properties of a single body segment
*/

#pragma once

#include "dab_pl_sim_spring_simulation.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class BodyNode;
class MotorNeuron;
class SensorNeuron;

/// A chain of springs, and the mass points between them. A segment with n springs has n + 1 mass
/// points and widths. It owns its springs, and adds them to the SpringSimulation. Segments register
/// themselves with the BodySimulation.
///
/// Functions that take an index and a value change all springs or points if the index is negative.
/// The same functions without an index only change the value that is used for new springs.
class BodySegment
{
public:
    friend class BodyNode;
    friend class MotorNeuron;
    friend class SensorNeuron;
    friend class SerializeTools;

    // segments without springs

    explicit BodySegment(const Vectorf<3>& pRootPosition);
    BodySegment(const std::string& pName, const Vectorf<3>& pRootPosition);

    // segments made of existing springs, which must be connected and part of the simulation

    explicit BodySegment(const std::vector<DirSpring*>& pSprings);
    BodySegment(const std::vector<DirSpring*>& pSprings, const std::vector<float>& pWidthProfile);
    BodySegment(const std::string& pName, const std::vector<DirSpring*>& pSprings);
    BodySegment(const std::string& pName, const std::vector<DirSpring*>& pSprings, const std::vector<float>& pWidthProfile);

    // segments with one spring

    BodySegment(const std::string& pName, const Vectorf<3>& pRootPosition, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth);

    /// Attached to another segment. The direction is relative to the spring that ends at this point.
    BodySegment(const std::string& pName, BodySegment* pPreviousSegment, int pPointIndex, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth);

    ~BodySegment();

    BodySegment(const BodySegment& pSegment) = delete;
    BodySegment& operator=(const BodySegment& pSegment) = delete;

    const std::string& name() const { return mName; }
    int id() const { return mId; }

    BodyNode* node() { return mBodyNode; }
    const BodyNode* node() const { return mBodyNode; }

    int springIndex(const DirSpring* pSpring) const; ///< -1 if the spring is not part of this segment
    const DirSpring* spring(unsigned int pSpringIndex) const;
    DirSpring* spring(unsigned int pSpringIndex);
    const std::vector<DirSpring*>& springs() const { return mSprings; }

    const MassPoint* massPoint(unsigned int pMassPointIndex) const;
    MassPoint* massPoint(unsigned int pMassPointIndex);

    const std::vector<float>& widthProfile() const { return mWidthProfile; }

    /// Motors and sensors of this segment. They are deleted together with their spring.
    const std::vector<MotorNeuron*>& motorNeurons() const { return mMotorNeurons; }
    const std::vector<SensorNeuron*>& sensorNeurons() const { return mSensorNeurons; }

    // default values for new segments

    static void configureSpringType(SpringType pSpringType) { sSpringType = pSpringType; }
    static void configureSpringLength(float pSpringLength) { sSpringLength = pSpringLength; }
    static void configureSpringLengthStiffness(float pSpringLengthStiffness) { sSpringLengthStiffness = pSpringLengthStiffness; }
    static void configureSpringDirStiffness(float pSpringDirStiffness) { sSpringDirStiffness = pSpringDirStiffness; }
    static void configureSpringTwistStiffness(float pSpringTwistStiffness) { sSpringTwistStiffness = pSpringTwistStiffness; } ///< only for angled springs
    static void configureSpringDamping(float pSpringDamping) { sSpringDamping = pSpringDamping; }
    static void configurePointMass(float pPointMass) { sPointMass = pPointMass; }
    static void configureWidth(float pWidth) { sWidth = pWidth; }

    // values for new springs of this segment

    SpringType springType() const { return mSpringType; }
    void setSpringType(SpringType pSpringType) { mSpringType = pSpringType; }
    void setSpringLength(float pSpringLength) { mSpringLength = pSpringLength; }
    void setSpringLengthStiffness(float pSpringLengthStiffness) { mSpringLengthStiffness = pSpringLengthStiffness; }
    void setSpringDirStiffness(float pSpringDirStiffness) { mSpringDirStiffness = pSpringDirStiffness; }
    void setSpringTwistStiffness(float pSpringTwistStiffness) { mSpringTwistStiffness = pSpringTwistStiffness; }
    void setSpringDamping(float pSpringDamping) { mSpringDamping = pSpringDamping; }
    void setPointMass(float pPointMass) { mPointMass = pPointMass; }
    void setWidth(float pWidth) { mWidth = pWidth; }

    /// Fixed points have a mass of zero. The tip stays fixed when the segment grows or shrinks.
    void fixRoot(bool pFixed);
    void fixTip(bool pFixed);

    // existing springs and points

    /// Replaces springs of another type. They keep their values, motors and sensors, and their preferred direction
    /// in space. New angled springs start without twist.
    void setSpringType(int pSpringIndex, SpringType pSpringType);
    void setSpringLength(int pSpringIndex, float pSpringLength);
    void setSpringLengthStiffness(int pSpringIndex, float pSpringLengthStiffness);
    void setSpringDirStiffness(int pSpringIndex, float pSpringDirStiffness);
    void setSpringTwistStiffness(int pSpringIndex, float pSpringTwistStiffness); ///< ignores directed springs
    void setSpringDamping(int pSpringIndex, float pSpringDamping);
    void setPointMass(int pPointIndex, float pPointMass); ///< also releases fixed points
    void setWidth(int pWidthIndex, float pWidth);

    /// If there are fewer values than points, the last value is repeated.
    void setWidthProfile(const std::vector<float>& pWidthProfile);

    void setDir(int pSpringIndex, const Vectorf<3>& pDir);
    void addDir(int pSpringIndex, const Vectorf<3>& pDir);

    /// Adds a spring at the end. The length of pDirection is the length of the spring. The direction is
    /// relative to the last spring, or a direction in space if there is none. Without a width (negative),
    /// the value from setWidth() is used.
    void extend(const Vectorf<3>& pDirection, float pWidth = -1.0f);
    void extend(const Vectorf<3>& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringDirStiffness, float pSpringDamping, float pWidth = -1.0f);

    /// Removes the last spring. Segments that are attached to its end are detached.
    void shorten();

    /// Splits the segment at a mass point, and returns the second part. The caller owns it.
    /// Returns nullptr if the index is not between the first and the last mass point.
    BodySegment* fracture(int pPointIndex);
    BodySegment* fracture(int pPointIndex, const std::string& pName);

    /// Takes over the springs of another segment, which continue at the end of this one, and deletes the
    /// other segment. Does nothing if the other segment has no springs, or if this one is attached to it.
    void join(BodySegment* pSegment);

    // see BodyNode

    void append(BodySegment* pSegment);
    void attach(BodySegment* pSegment);
    void attach(BodySegment* pSegment, int pPointIndex);
    void detach(BodySegment* pSegment);
    void detach();

protected:
    static std::string nextName();

    /// Axes that the direction of a new spring is relative to, if it starts at the end of pPrevSpring.
    Eigen::Matrix3f frameForNewSpring(const Spring& pPrevSpring) const;

    void addMotorNeuron(MotorNeuron* pMotor);
    void removeMotorNeuron(MotorNeuron* pMotor);
    void addSensorNeuron(SensorNeuron* pSensor);
    void removeSensorNeuron(SensorNeuron* pSensor);

    void replaceSpring(size_t pSpringIndex, SpringType pSpringType);

    /// Hands over the motors and sensors of all springs that belong to pSegment now.
    void moveMotorsAndSensors(BodySegment* pSegment);

    /// Calls pFunction for one spring, or for all springs if the index is negative.
    template<typename Function> void forSprings(int pSpringIndex, Function pFunction);

    static int sId;
    static SpringType sSpringType;
    static float sSpringLength;
    static float sSpringLengthStiffness;
    static float sSpringDirStiffness;
    static float sSpringTwistStiffness;
    static float sSpringDamping;
    static float sPointMass;
    static float sWidth;

    int mId;
    std::string mName;

    SpringType mSpringType;
    float mSpringLength;
    float mPointMass;
    float mSpringLengthStiffness;
    float mSpringDirStiffness;
    float mSpringTwistStiffness;
    float mSpringDamping;
    bool mRootFixed;
    bool mTipFixed;
    float mWidth;

    Vectorf<3> mRootPosition; ///< used when the first spring is added
    std::vector<DirSpring*> mSprings;
    std::vector<float> mWidthProfile;
    BodyNode* mBodyNode;
    std::vector<MotorNeuron*> mMotorNeurons;
    std::vector<SensorNeuron*> mSensorNeurons;
};

} // namespace pl

} // namespace dab
