/** \file dab_pl_serialize_data.cpp
*/

#include "dab_pl_serialize_data.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_json_writer.h"

#include <algorithm>
#include <map>
#include <regex>
#include <set>

using namespace dab;
using namespace dab::pl;
using nlohmann::json;

namespace
{

// writing

template<int Size>
json
toJson(const Vectorf<Size>& pVector)
{
    return std::vector<float>(pVector.data(), pVector.data() + Size);
}

json
writeNeuron(const NeuronData& pNeuron)
{
    json data = {
        { "Name", pNeuron.mName },
        { "Activity", pNeuron.mActivity },
        { "MinActivity", pNeuron.mMinActivity },
        { "MaxActivity", pNeuron.mMaxActivity },
        { "Gain", pNeuron.mGain },
        { "Decay", pNeuron.mDecay },
        { "FireThreshold", pNeuron.mFireThreshold },
        { "FireDecay", pNeuron.mFireDecay },
        { "RefractoryPeriod", pNeuron.mRefractoryPeriod } };

    if (pNeuron.mNextActivity != pNeuron.mActivity) data["NextActivity"] = pNeuron.mNextActivity;
    if (pNeuron.mCurrentRefractoryPeriod != 0) data["CurrentRefractoryPeriod"] = pNeuron.mCurrentRefractoryPeriod;

    return data;
}

json
writeConnection(const ConnectionData& pConnection)
{
    json data = {
        { "Neuron1", pConnection.mNeuron1 },
        { "Neuron2", pConnection.mNeuron2 },
        { "Scale", pConnection.mScale },
        { "Delay", pConnection.mDelay } };

    if (!pConnection.mSignals.empty())
    {
        std::vector<int> delays;
        std::vector<float> values;
        for (const std::pair<int, float>& signal : pConnection.mSignals)
        {
            delays.push_back(signal.first);
            values.push_back(signal.second);
        }
        data["SignalDelays"] = delays;
        data["SignalValues"] = values;
    }

    return data;
}

json
writeActuator(const ActuatorData& pActuator, bool pMotor)
{
    json data = {
        { "Name", pActuator.mName },
        { "Neuron", pActuator.mNeuron },
        { "BodySegment", pActuator.mSegment },
        { "Spring", pActuator.mSpring },
        { "EffectScale", pActuator.mEffectScale } };

    if (pMotor)
    {
        data["MinActivity"] = pActuator.mMinActivity;
        data["MaxActivity"] = pActuator.mMaxActivity;
    }

    const std::string type = pMotor ? "Motor" : "Sensor";
    if (pActuator.mType == ActuatorData::Type::Direction)
    {
        data["Type"] = "Dir" + type;
        data["MinDirection"] = toJson(pActuator.mMinDirection);
        data["MaxDirection"] = toJson(pActuator.mMaxDirection);
    }
    else if (pActuator.mType == ActuatorData::Type::Angle)
    {
        data["Type"] = "Angle" + type;
        data["MinAngles"] = toJson(pActuator.mMinAngles);
        data["MaxAngles"] = toJson(pActuator.mMaxAngles);
    }
    else if (pActuator.mType == ActuatorData::Type::Touch)
    {
        data["Type"] = "Touch" + type;
        data["MinTouch"] = pActuator.mMinTouch;
        data["MaxTouch"] = pActuator.mMaxTouch;
    }
    else
    {
        data["Type"] = "Length" + type;
        data["MinLength"] = pActuator.mMinLength;
        data["MaxLength"] = pActuator.mMaxLength;
    }

    return data;
}

const char* const sAngled = "Angled";
const char* const sOriginal = "Original";
const char* const sPhysical = "Physical";

/// Only written for angled springs, which don't exist in files of the original software.
void
writeSpringType(SpringType pType, const std::string& pKey, json& pData)
{
    if (pType == SpringType::Angled) pData[pKey] = sAngled;
}

/// Values for new springs.
json
writeSegmentValues(const SegmentData& pSegment)
{
    json data = {
        { "SpringLength", pSegment.mSpringLength },
        { "SpringLengthStiffness", pSegment.mSpringLengthStiffness },
        { "SpringDirStiffness", pSegment.mSpringDirStiffness },
        { "SpringDamping", pSegment.mSpringDamping },
        { "PointMass", pSegment.mPointMass },
        { "Width", pSegment.mWidth } };
    writeSpringType(pSegment.mSpringType, "SpringType", data);
    if (pSegment.mSpringType == SpringType::Angled) data["SpringTwistStiffness"] = pSegment.mSpringTwistStiffness;

    return data;
}

void
writeCreatures(const CreatureData& pCreatures, json& pData)
{
    json& neurons = pData["NeuralNetwork"]["Neurons"] = json::array();
    for (const NeuronData& neuron : pCreatures.mNeurons) neurons.push_back({ { "Neuron", writeNeuron(neuron) } });

    json& connections = pData["NeuralNetwork"]["Connections"] = json::array();
    for (const ConnectionData& connection : pCreatures.mConnections) connections.push_back({ { "Connection", writeConnection(connection) } });

    json& massPoints = pData["SpringSystem"]["MassPoints"] = json::array();
    for (size_t pI = 0; pI < pCreatures.mMassPoints.size(); ++pI)
    {
        const MassPointData& point = pCreatures.mMassPoints[pI];
        massPoints.push_back({ { "MassPoint", {
            { "Index", pI },
            { "Mass", point.mMass },
            { "Position", toJson(point.mPosition) },
            { "Velocity", toJson(point.mVelocity) } } } });
    }

    json& springs = pData["SpringSystem"]["Springs"] = json::array();
    for (size_t sI = 0; sI < pCreatures.mSprings.size(); ++sI)
    {
        const SpringData& spring = pCreatures.mSprings[sI];
        json data = {
            { "Index", sI },
            { "MassPoint1", spring.mMassPoint1 },
            { "MassPoint2", spring.mMassPoint2 },
            { "RestLength", spring.mRestLength },
            { "RestDirection", toJson(spring.mRestDirection) },
            { "Stiffness", spring.mStiffness },
            { "DirStiffness", spring.mDirStiffness },
            { "Damping", spring.mDamping } };
        writeSpringType(spring.mType, "Type", data);
        if (spring.mType == SpringType::Angled)
        {
            data["TwistStiffness"] = spring.mTwistStiffness;
            data["RestTwist"] = spring.mRestTwist;
            data["Normal"] = toJson(spring.mNormal);
            data["RollSpeed"] = spring.mRollSpeed;
        }
        springs.push_back({ { "Spring", data } });
    }

    json& motors = pData["MotorNeurons"] = json::array();
    for (const ActuatorData& motor : pCreatures.mMotors) motors.push_back({ { "MotorNeuron", writeActuator(motor, true) } });

    json& sensors = pData["SensorNeurons"] = json::array();
    for (const ActuatorData& sensor : pCreatures.mSensors) sensors.push_back({ { "SensorNeuron", writeActuator(sensor, false) } });

    // segments and nodes have the same indices
    json& nodes = pData["BodyNodes"] = json::array();
    json& segments = pData["BodySegmentSystem"]["BodySegments"] = json::array();
    for (size_t sI = 0; sI < pCreatures.mSegments.size(); ++sI)
    {
        const SegmentData& segment = pCreatures.mSegments[sI];

        std::vector<size_t> nextNodes;
        for (size_t nI = 0; nI < pCreatures.mSegments.size(); ++nI)
        {
            if (pCreatures.mSegments[nI].mPreviousSegment == static_cast<int>(sI)) nextNodes.push_back(nI);
        }
        nodes.push_back({ { "BodyNode", {
            { "Index", sI },
            { "BodySegment", segment.mName },
            { "AttachmentIndex", segment.mAttachmentIndex },
            { "PreviousNode", segment.mPreviousSegment },
            { "NextNodes", nextNodes } } } });

        json data = writeSegmentValues(segment);
        data["Index"] = sI;
        data["Id"] = sI;
        data["Name"] = segment.mName;
        data["BodyNode"] = sI;
        data["RootFixed"] = segment.mRootFixed;
        data["TipFixed"] = segment.mTipFixed;
        data["RootPosition"] = toJson(segment.mRootPosition);
        data["WidthProfile"] = segment.mWidthProfile;
        data["Springs"] = segment.mSprings;
        if (!segment.mBoundaries.empty()) data["Boundaries"] = segment.mBoundaries;
        segments.push_back({ { "BodySegment", data } });
    }
}

json
writeSkeleton(const SkeletonTrackData& pSkeleton)
{
    std::vector<float> positions;
    for (const Vectorf<3>& position : pSkeleton.mPositions) positions.insert(positions.end(), position.data(), position.data() + 3);

    json data = { { "Index", pSkeleton.mSkeletonId }, { "Active", pSkeleton.mValid }, { "Positions", positions } };
    if (*pSkeleton.mFormat != *SkeletonFormat::standard()) data["Format"] = json::parse(pSkeleton.mFormat->serialize());

    return data;
}

json
writeSkeletonAttachment(const SkeletonAttachmentData& pAttachment)
{
    json data = {
        { "Name", pAttachment.mName },
        { "Segment", pAttachment.mSegment },
        { "MassPoint", pAttachment.mMassPoint },
        { "Spring", pAttachment.mSpring },
        { "Skeleton", pAttachment.mSkeleton },
        { "SkeletonJoint1", pAttachment.mJoint1 },
        { "SkeletonJoint2", pAttachment.mMassPoint >= 0 ? "" : pAttachment.mJoint2 },
        { "AttachmentOffset", pAttachment.mOffset },
        { "Mirrored", pAttachment.mMirrored ? 1 : 0 },

        // not in files of the original software
        { "AttachmentStiffness", pAttachment.mStiffness } };
    if (pAttachment.mMassesKnown) data["OriginalMasses"] = pAttachment.mMasses;

    return data;
}

json
writeBoundary(const Boundary& pBoundary, size_t pIndex)
{
    std::vector<float> coordinates;
    for (const Vectorf<2>& vertex : pBoundary.vertices())
    {
        coordinates.push_back(vertex.x());
        coordinates.push_back(vertex.y());
    }

    return {
        { "Index", pIndex },
        { "Name", pBoundary.name() },
        { "OuterBoundary", pBoundary.outerBoundary() },
        { "RepulsionDistance", pBoundary.repulsionDistance() },
        { "RepulsionAmount", pBoundary.repulsionAmount() },
        { "Coordinates", coordinates },

        // not in files of the original software
        { "Depth", { pBoundary.minDepth(), pBoundary.maxDepth() } },
        { "Active", pBoundary.active() },
        { "Friction", pBoundary.friction() },
        { "CollisionActive", pBoundary.collisionActive() },
        { "RepulsionActive", pBoundary.repulsionActive() },
        { "WrapActive", pBoundary.wrapActive() } };
}

// reading

/// Objects in the order of their "Index" values, which must be 0, 1, 2 ...
std::vector<JsonReader>
indexedObjects(const JsonReader& pData, const std::string& pListKey, const std::string& pObjectKey)
{
    const std::vector<JsonReader> objects = pData.objects(pListKey, pObjectKey);
    std::vector<const JsonReader*> sorted(objects.size(), nullptr);

    for (const JsonReader& object : objects)
    {
        const int index = object.get<int>("Index");
        if (index < 0 || index >= static_cast<int>(objects.size()) || sorted[index] != nullptr) object.child("Index").fail("is not valid");
        sorted[index] = &object;
    }

    std::vector<JsonReader> result;
    for (const JsonReader* object : sorted) result.push_back(*object);
    return result;
}

int
readIndex(const JsonReader& pData, const std::string& pKey, size_t pCount)
{
    const int index = pData.get<int>(pKey);
    if (index < 0 || index >= static_cast<int>(pCount)) pData.child(pKey).fail("is not valid");
    return index;
}

NeuronData
readNeuron(const JsonReader& pData)
{
    NeuronData neuron;
    neuron.mName = pData.get<std::string>("Name");
    neuron.mActivity = pData.get<float>("Activity");
    neuron.mNextActivity = pData.get<float>("NextActivity", neuron.mActivity);
    neuron.mMinActivity = pData.get<float>("MinActivity");
    neuron.mMaxActivity = pData.get<float>("MaxActivity");
    neuron.mGain = pData.get<float>("Gain");
    neuron.mDecay = pData.get<float>("Decay");
    neuron.mFireThreshold = pData.get<float>("FireThreshold");
    neuron.mFireDecay = pData.get<float>("FireDecay");
    neuron.mRefractoryPeriod = pData.get<int>("RefractoryPeriod");
    neuron.mCurrentRefractoryPeriod = pData.get<int>("CurrentRefractoryPeriod", 0);
    return neuron;
}

ConnectionData
readConnection(const JsonReader& pData)
{
    ConnectionData connection;
    connection.mNeuron1 = pData.get<std::string>("Neuron1");
    connection.mNeuron2 = pData.get<std::string>("Neuron2");
    connection.mScale = pData.get<float>("Scale");
    connection.mDelay = pData.get<int>("Delay");

    if (pData.has("SignalDelays"))
    {
        const std::vector<int> delays = pData.list<int>("SignalDelays");
        const std::vector<float> values = pData.list<float>("SignalValues");
        if (delays.size() != values.size()) pData.child("SignalValues").fail("has the wrong size");
        for (size_t sI = 0; sI < delays.size(); ++sI) connection.mSignals.push_back({ delays[sI], values[sI] });
    }

    return connection;
}

/// Returns either the ones of body segments or the ones without a segment, which belong to skeletons.
std::vector<ActuatorData>
readActuators(const JsonReader& pData, const std::string& pListKey, const std::string& pObjectKey, bool pMotors, bool pSkeletons = false)
{
    std::vector<ActuatorData> actuators;

    for (const JsonReader& data : pData.objects(pListKey, pObjectKey))
    {
        ActuatorData actuator;
        actuator.mName = data.get<std::string>("Name");
        actuator.mNeuron = data.get<std::string>("Neuron");
        actuator.mSegment = data.get<std::string>("BodySegment");
        actuator.mSpring = data.get<int>("Spring");
        actuator.mEffectScale = data.get<float>("EffectScale", 1.0f);

        if (actuator.mSegment.empty() != pSkeletons) continue;

        if (pMotors)
        {
            actuator.mMinActivity = data.get<float>("MinActivity");
            actuator.mMaxActivity = data.get<float>("MaxActivity");
        }

        const std::string type = data.get<std::string>("Type");
        if (type == (pMotors ? "DirMotor" : "DirSensor"))
        {
            actuator.mType = ActuatorData::Type::Direction;
            actuator.mMinDirection = data.vector<3>("MinDirection");
            actuator.mMaxDirection = data.vector<3>("MaxDirection");
        }
        else if (type == (pMotors ? "AngleMotor" : "AngleSensor"))
        {
            actuator.mType = ActuatorData::Type::Angle;
            actuator.mMinAngles = data.vector<3>("MinAngles");
            actuator.mMaxAngles = data.vector<3>("MaxAngles");
        }
        else if (type == (pMotors ? "LengthMotor" : "LengthSensor"))
        {
            actuator.mType = ActuatorData::Type::Length;
            actuator.mMinLength = data.get<float>("MinLength");
            actuator.mMaxLength = data.get<float>("MaxLength");
        }
        else if (!pMotors && type == "TouchSensor")
        {
            actuator.mType = ActuatorData::Type::Touch;
            actuator.mMinTouch = data.get<float>("MinTouch");
            actuator.mMaxTouch = data.get<float>("MaxTouch");
        }
        else data.child("Type").fail("is unknown");

        actuators.push_back(actuator);
    }

    return actuators;
}

SpringType
readSpringType(const JsonReader& pData, const std::string& pKey)
{
    if (!pData.has(pKey)) return SpringType::Directed;
    if (pData.get<std::string>(pKey) != sAngled) pData.child(pKey).fail("is unknown");
    return SpringType::Angled;
}

void
readSegmentValues(const JsonReader& pData, SegmentData& pSegment)
{
    pSegment.mSpringType = readSpringType(pData, "SpringType");
    pSegment.mSpringLength = pData.get<float>("SpringLength");
    pSegment.mSpringLengthStiffness = pData.get<float>("SpringLengthStiffness");
    pSegment.mSpringDirStiffness = pData.get<float>("SpringDirStiffness");
    pSegment.mSpringTwistStiffness = pData.has("SpringTwistStiffness") ? pData.get<float>("SpringTwistStiffness") : pSegment.mSpringDirStiffness;
    pSegment.mSpringDamping = pData.get<float>("SpringDamping");
    pSegment.mPointMass = pData.get<float>("PointMass");
    pSegment.mWidth = pData.get<float>("Width");
}

/// The springs of a segment must be connected, and can't belong to another segment.
void
checkSprings(const JsonReader& pData, const SegmentData& pSegment, const std::vector<SpringData>& pSprings, std::set<int>& pUsedSprings)
{
    int prevMassPoint = -1;

    for (int index : pSegment.mSprings)
    {
        if (index < 0 || index >= static_cast<int>(pSprings.size())) pData.child("Springs").fail("contains an invalid index");
        if (!pUsedSprings.insert(index).second) pData.child("Springs").fail("contains a spring that is used already");

        const SpringData& spring = pSprings[index];
        if (prevMassPoint >= 0 && spring.mMassPoint1 != prevMassPoint) pData.child("Springs").fail("contains springs that are not connected");
        prevMassPoint = spring.mMassPoint2;
    }
}

void
readNodes(const JsonReader& pData, std::vector<SegmentData>& pSegments)
{
    std::map<std::string, int> segmentIndices;
    for (size_t sI = 0; sI < pSegments.size(); ++sI) segmentIndices[pSegments[sI].mName] = static_cast<int>(sI);

    const std::vector<JsonReader> nodes = indexedObjects(pData, "BodyNodes", "BodyNode");
    std::vector<int> nodeSegments;

    for (const JsonReader& node : nodes)
    {
        const auto segment = segmentIndices.find(node.get<std::string>("BodySegment"));
        if (segment == segmentIndices.end()) node.child("BodySegment").fail("doesn't exist");
        nodeSegments.push_back(segment->second);
    }

    for (size_t nI = 0; nI < nodes.size(); ++nI)
    {
        if (nodes[nI].get<int>("PreviousNode") < 0) continue;

        SegmentData& segment = pSegments[nodeSegments[nI]];
        segment.mPreviousSegment = nodeSegments[readIndex(nodes[nI], "PreviousNode", nodes.size())];
        segment.mAttachmentIndex = readIndex(nodes[nI], "AttachmentIndex", pSegments[segment.mPreviousSegment].mSprings.size() + 1);
    }

    // follow the previous segments. This takes more steps than there are segments if they form a circle.
    for (size_t sI = 0; sI < pSegments.size(); ++sI)
    {
        size_t stepCount = 0;
        for (int index = static_cast<int>(sI); index >= 0; index = pSegments[index].mPreviousSegment)
        {
            if (++stepCount > pSegments.size()) pData.child("BodyNodes").fail("form a circle");
        }
    }
}

CreatureData
readCreatures(const JsonReader& pData)
{
    CreatureData creatures;

    const JsonReader network = pData.child("NeuralNetwork");
    std::set<std::string> neuronNames;
    for (const JsonReader& data : network.objects("Neurons", "Neuron"))
    {
        creatures.mNeurons.push_back(readNeuron(data));
        if (!neuronNames.insert(creatures.mNeurons.back().mName).second) data.child("Name").fail("is used twice");
    }
    for (const JsonReader& data : network.objects("Connections", "Connection")) creatures.mConnections.push_back(readConnection(data));

    const JsonReader springSystem = pData.child("SpringSystem");
    for (const JsonReader& data : indexedObjects(springSystem, "MassPoints", "MassPoint"))
    {
        MassPointData point;
        point.mMass = data.get<float>("Mass");
        point.mPosition = data.vector<3>("Position");
        point.mVelocity = data.vector<3>("Velocity");
        creatures.mMassPoints.push_back(point);
    }
    for (const JsonReader& data : indexedObjects(springSystem, "Springs", "Spring"))
    {
        SpringData spring;
        spring.mMassPoint1 = readIndex(data, "MassPoint1", creatures.mMassPoints.size());
        spring.mMassPoint2 = readIndex(data, "MassPoint2", creatures.mMassPoints.size());
        spring.mRestLength = data.get<float>("RestLength");
        spring.mRestDirection = data.vector<3>("RestDirection");
        spring.mStiffness = data.get<float>("Stiffness");
        spring.mDirStiffness = data.get<float>("DirStiffness");
        spring.mDamping = data.get<float>("Damping");
        spring.mType = readSpringType(data, "Type");
        spring.mTwistKnown = spring.mType == SpringType::Angled && data.has("Normal");
        spring.mTwistStiffness = spring.mDirStiffness;
        if (spring.mTwistKnown)
        {
            spring.mTwistStiffness = data.get<float>("TwistStiffness");
            spring.mRestTwist = data.get<float>("RestTwist");
            spring.mNormal = data.vector<3>("Normal");
            spring.mRollSpeed = data.get<float>("RollSpeed");
        }
        creatures.mSprings.push_back(spring);
    }

    std::map<std::string, size_t> springCounts; // of each segment
    std::set<int> usedSprings;
    for (const JsonReader& data : pData.child("BodySegmentSystem").objects("BodySegments", "BodySegment"))
    {
        SegmentData segment;
        readSegmentValues(data, segment);
        segment.mName = data.get<std::string>("Name");
        segment.mSprings = data.list<int>("Springs");
        segment.mWidthProfile = data.list<float>("WidthProfile");
        segment.mRootPosition = data.vector<3>("RootPosition");
        segment.mRootFixed = data.get<bool>("RootFixed");
        segment.mTipFixed = data.get<bool>("TipFixed");
        if (data.has("Boundaries")) segment.mBoundaries = data.list<std::string>("Boundaries");

        if (!springCounts.insert({ segment.mName, segment.mSprings.size() }).second) data.child("Name").fail("is used twice");
        checkSprings(data, segment, creatures.mSprings, usedSprings);
        creatures.mSegments.push_back(segment);
    }

    readNodes(pData, creatures.mSegments);
    creatures.mMotors = readActuators(pData, "MotorNeurons", "MotorNeuron", true);
    creatures.mSensors = readActuators(pData, "SensorNeurons", "SensorNeuron", false);

    for (const std::vector<ActuatorData>* actuators : { &creatures.mMotors, &creatures.mSensors })
    {
        for (const ActuatorData& actuator : *actuators)
        {
            const auto springCount = springCounts.find(actuator.mSegment);
            if (springCount == springCounts.end()) throw SerializeException("the segment of " + actuator.mName + " doesn't exist: " + actuator.mSegment);
            if (actuator.mSpring < 0 || actuator.mSpring >= static_cast<int>(springCount->second)) throw SerializeException("the spring of " + actuator.mName + " doesn't exist: " + std::to_string(actuator.mSpring));
        }
    }

    return creatures;
}

Boundary
readBoundary(const JsonReader& pData)
{
    const std::vector<float> coordinates = pData.list<float>("Coordinates");
    if (coordinates.size() % 2 != 0) pData.child("Coordinates").fail("must have an even number of values");

    std::vector<Vectorf<2>> vertices;
    for (size_t cI = 0; cI < coordinates.size(); cI += 2) vertices.push_back(Vectorf<2>(coordinates[cI], coordinates[cI + 1]));

    Boundary boundary(pData.get<std::string>("Name"), vertices);
    boundary.setOuterBoundary(pData.get<bool>("OuterBoundary"));
    boundary.setRepulsionDistance(pData.get<float>("RepulsionDistance"));
    boundary.setRepulsionAmount(pData.get<float>("RepulsionAmount"));

    if (pData.has("Depth"))
    {
        const Vectorf<2> depth = pData.vector<2>("Depth");
        boundary.setDepth(depth.x(), depth.y());
    }
    boundary.setActive(pData.get<bool>("Active", boundary.active()));
    boundary.setFriction(pData.get<float>("Friction", boundary.friction()));
    boundary.setCollisionActive(pData.get<bool>("CollisionActive", boundary.collisionActive()));
    boundary.setRepulsionActive(pData.get<bool>("RepulsionActive", boundary.repulsionActive()));
    boundary.setWrapActive(pData.get<bool>("WrapActive", boundary.wrapActive()));

    return boundary;
}

const int sMaxSkeletonCount = 100; ///< so that a faulty file can't create millions of them

int
readSkeletonIndex(const JsonReader& pData, const std::string& pKey)
{
    return readIndex(pData, pKey, sMaxSkeletonCount);
}

SkeletonTrackData
readSkeleton(const JsonReader& pData)
{
    SkeletonTrackData skeleton(pData.has("Format") ? SkeletonFormat::parse(pData.child("Format").text(), "") : SkeletonFormat::standard());
    skeleton.mSkeletonId = readSkeletonIndex(pData, "Index");
    skeleton.mValid = pData.get<bool>("Active");

    const std::vector<float> positions = pData.list<float>("Positions");
    if (positions.size() != skeleton.mPositions.size() * 3) pData.child("Positions").fail("must have " + std::to_string(skeleton.mPositions.size() * 3) + " values");
    for (size_t jI = 0; jI < skeleton.mPositions.size(); ++jI) skeleton.mPositions[jI] = Vectorf<3>(positions[jI * 3], positions[jI * 3 + 1], positions[jI * 3 + 2]);

    return skeleton;
}

/// If pFormat is nullptr, the joints are not known, and any name is accepted.
std::string
readJoint(const JsonReader& pData, const std::string& pKey, const SkeletonFormat* pFormat)
{
    const std::string joint = pData.get<std::string>(pKey);
    if (joint.empty() || (pFormat != nullptr && pFormat->findJoint(joint) < 0)) pData.child(pKey).fail("is unknown");
    return joint;
}

SkeletonAttachmentData
readSkeletonAttachment(const JsonReader& pData, const std::vector<SegmentData>& pSegments, const std::vector<SkeletonTrackData>& pSkeletons)
{
    SkeletonAttachmentData attachment;
    attachment.mName = pData.get<std::string>("Name");
    attachment.mSegment = pData.get<std::string>("Segment");
    attachment.mMassPoint = pData.get<int>("MassPoint", -1); // missing in some old files
    attachment.mSpring = pData.get<int>("Spring", -1);
    attachment.mSkeleton = readSkeletonIndex(pData, "Skeleton");

    // old files don't list their skeletons, which always have the standard format
    const SkeletonFormat* format = pSkeletons.empty() ? SkeletonFormat::standard().get() : nullptr;
    for (const SkeletonTrackData& skeleton : pSkeletons)
    {
        if (skeleton.mSkeletonId == attachment.mSkeleton) format = skeleton.mFormat.get();
    }
    attachment.mJoint1 = readJoint(pData, "SkeletonJoint1", format);
    attachment.mJoint2 = attachment.mMassPoint >= 0 ? attachment.mJoint1 : readJoint(pData, "SkeletonJoint2", format);

    attachment.mOffset = pData.get<float>("AttachmentOffset");
    attachment.mMirrored = pData.get<int>("Mirrored") != 0;
    attachment.mStiffness = pData.get<float>("AttachmentStiffness", 1.0f);
    attachment.mMassesKnown = pData.has("OriginalMasses");
    if (attachment.mMassesKnown) attachment.mMasses = pData.list<float>("OriginalMasses");

    const auto segment = std::find_if(pSegments.begin(), pSegments.end(), [&](const SegmentData& pSegment) { return pSegment.mName == attachment.mSegment; });
    if (segment == pSegments.end()) pData.child("Segment").fail("doesn't exist");

    // a mass point is used if both are given, as in the original software
    if (attachment.mMassPoint >= 0) readIndex(pData, "MassPoint", segment->mSprings.size() + 1);
    else readIndex(pData, "Spring", segment->mSprings.size());

    return attachment;
}

/// Skeletons are only listed in new files. In old ones, they can be recognised by their sensors.
int
countSkeletons(const SimulationData& pData)
{
    static const std::regex sensorName("Skeleton([0-9]{1,2})_.*");
    int count = 0;
    for (const SkeletonTrackData& skeleton : pData.mSkeletons) count = std::max(count, skeleton.mSkeletonId + 1);
    for (const SkeletonAttachmentData& attachment : pData.mSkeletonAttachments) count = std::max(count, attachment.mSkeleton + 1);
    for (const ActuatorData& sensor : pData.mSkeletonSensors)
    {
        std::smatch match;
        if (std::regex_match(sensor.mName, match, sensorName)) count = std::max(count, std::stoi(match[1]) + 1);
    }

    return count;
}

} // namespace

std::string
SerializeFormat::write(const CreatureData& pData)
{
    json data;
    writeCreatures(pData, data);
    return JsonWriter::toText(data);
}

std::string
SerializeFormat::write(const SimulationData& pData)
{
    json data;
    writeCreatures(pData.mCreatures, data);

    data["SimulationSettings"] = { { "SpringStepSize", pData.mStepSize }, { "SpringStepCount", pData.mStepCount } };

    json& settings = data["SpringSystem"]["Settings"];
    settings["Gravity"] = toJson(pData.mGravity);
    if (pData.mDampingKnown) settings["Damping"] = pData.mDamping;
    settings["ViscosityScale"] = pData.mViscosityScale;
    settings["PropulsionScale"] = pData.mPropulsionScale;
    settings["Medium"] = pData.mPhysicalMedium ? sPhysical : sOriginal;
    settings["MediumDrag"] = pData.mDrag;
    settings["MediumDragRatio"] = pData.mDragRatio;
    settings["Ground"] = {
        { "Active", pData.mGround.active() },
        { "Height", pData.mGround.height() },
        { "Up", toJson(pData.mGround.normal()) },
        { "Friction", pData.mGround.friction() } };
    if (pData.mSpace != SimulationData::Space::Unknown) settings["Planar"] = pData.mSpace == SimulationData::Space::Planar;

    data["BodySegmentSystem"].update(writeSegmentValues(pData.mSegmentDefaults));

    json& boundaries = data["Boundaries"] = json::array();
    for (size_t bI = 0; bI < pData.mBoundaries.size(); ++bI) boundaries.push_back({ { "Boundary", writeBoundary(pData.mBoundaries[bI], bI) } });

    json& attractions = data["PointAttractions"] = json::array();
    for (const AttractionData& attraction : pData.mAttractions)
    {
        attractions.push_back({ { "PointAttraction", {
            { "Name", attraction.mName },
            { "BodySegment", attraction.mSegment },
            { "MassPoint", attraction.mMassPoint },
            { "Position", toJson(attraction.mPosition) },
            { "Force", attraction.mForce } } } });
    }

    json sensors = json::array();
    for (const ActuatorData& sensor : pData.mSkeletonSensors) sensors.push_back({ { "SensorNeuron", writeActuator(sensor, false) } });
    for (const json& sensor : data["SensorNeurons"]) sensors.push_back(sensor);
    data["SensorNeurons"] = sensors;

    json& skeletons = data["Skeletons"] = json::array();
    for (const SkeletonTrackData& skeleton : pData.mSkeletons) skeletons.push_back({ { "Skeleton", writeSkeleton(skeleton) } });

    json& attachments = data["SkeletonAttachments"] = json::array();
    for (const SkeletonAttachmentData& attachment : pData.mSkeletonAttachments) attachments.push_back({ { "SkeletonAttachment", writeSkeletonAttachment(attachment) } });

    return JsonWriter::toText(data);
}

CreatureData
SerializeFormat::readCreature(const std::string& pText)
{
    const json data = JsonReader::parse(pText);
    return readCreatures(JsonReader(data, ""));
}

SimulationData
SerializeFormat::readSimulation(const std::string& pText, const std::string& pCreatureText)
{
    json data = JsonReader::parse(pText);
    JsonReader(data, "").child("SpringSystem").child("Settings"); // must exist
    json sensors = json::array();
    for (const JsonReader& sensor : JsonReader(data, "").children("SensorNeurons"))
    {
        if (sensor.child("SensorNeuron").get<std::string>("Name").compare(0, 8, "Skeleton") == 0) sensors.push_back(json::parse(sensor.text()));
    }

    const json creatures = JsonReader::parse(pCreatureText);
    readCreatures(JsonReader(creatures, "")); // everything exists
    for (const std::string key : { "NeuralNetwork", "MotorNeurons", "BodyNodes" }) data[key] = creatures[key];
    for (const std::string key : { "MassPoints", "Springs" }) data["SpringSystem"][key] = creatures["SpringSystem"][key];
    data["BodySegmentSystem"]["BodySegments"] = creatures["BodySegmentSystem"]["BodySegments"];
    for (const json& sensor : creatures["SensorNeurons"]) sensors.push_back(sensor);
    data["SensorNeurons"] = sensors;

    return readSimulation(data.dump());
}

SimulationData
SerializeFormat::readSimulation(const std::string& pText)
{
    const json data = JsonReader::parse(pText);
    const JsonReader reader(data, "");
    SimulationData simulation;

    const JsonReader stepSettings = reader.child("SimulationSettings");
    simulation.mStepSize = stepSettings.get<float>("SpringStepSize");
    simulation.mStepCount = stepSettings.get<int>("SpringStepCount");

    const JsonReader settings = reader.child("SpringSystem").child("Settings");
    simulation.mGravity = settings.vector<3>("Gravity");
    simulation.mDampingKnown = settings.has("Damping");
    if (simulation.mDampingKnown) simulation.mDamping = settings.get<float>("Damping");
    simulation.mViscosityScale = settings.get<float>("ViscosityScale");
    simulation.mPropulsionScale = settings.get<float>("PropulsionScale");
    const std::string medium = settings.get<std::string>("Medium", sOriginal);
    if (medium != sOriginal && medium != sPhysical) settings.child("Medium").fail("is unknown");
    simulation.mPhysicalMedium = medium == sPhysical;
    simulation.mDrag = settings.get<float>("MediumDrag", simulation.mDrag);
    simulation.mDragRatio = settings.get<float>("MediumDragRatio", simulation.mDragRatio);
    if (settings.has("Ground"))
    {
        const JsonReader ground = settings.child("Ground");
        simulation.mGround.setActive(ground.get<bool>("Active"));
        simulation.mGround.setHeight(ground.get<float>("Height"));
        simulation.mGround.setNormal(ground.vector<3>("Up"));
        simulation.mGround.setFriction(ground.get<float>("Friction"));
    }
    if (settings.has("Planar")) simulation.mSpace = settings.get<bool>("Planar") ? SimulationData::Space::Planar : SimulationData::Space::Spatial;

    readSegmentValues(reader.child("BodySegmentSystem"), simulation.mSegmentDefaults);

    for (const JsonReader& boundary : reader.objects("Boundaries", "Boundary")) simulation.mBoundaries.push_back(readBoundary(boundary));

    if (reader.has("PointAttractions"))
    {
        for (const JsonReader& attraction : reader.objects("PointAttractions", "PointAttraction"))
        {
            AttractionData attractionData;
            attractionData.mName = attraction.get<std::string>("Name");
            attractionData.mSegment = attraction.get<std::string>("BodySegment");
            attractionData.mMassPoint = attraction.get<unsigned int>("MassPoint");
            attractionData.mPosition = attraction.vector<3>("Position");
            attractionData.mForce = attraction.get<float>("Force");
            simulation.mAttractions.push_back(attractionData);
        }
    }

    simulation.mCreatures = readCreatures(reader);
    simulation.mSkeletonSensors = readActuators(reader, "SensorNeurons", "SensorNeuron", false, true);

    if (reader.has("Skeletons"))
    {
        for (const JsonReader& skeleton : reader.objects("Skeletons", "Skeleton")) simulation.mSkeletons.push_back(readSkeleton(skeleton));
    }
    if (reader.has("SkeletonAttachments"))
    {
        for (const JsonReader& attachment : reader.objects("SkeletonAttachments", "SkeletonAttachment")) simulation.mSkeletonAttachments.push_back(readSkeletonAttachment(attachment, simulation.mCreatures.mSegments, simulation.mSkeletons));
    }
    simulation.mSkeletonCount = countSkeletons(simulation);

    return simulation;
}
