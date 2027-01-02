/** \file dab_pl_serialize_tools.cpp
*/

#include "dab_pl_serialize_tools.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_json_writer.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <sstream>

using namespace dab;
using namespace dab::pl;
using nlohmann::json;

namespace
{

/// Skeletons are shared by all creatures, so their names never get a prefix.
bool
isSkeletonName(const std::string& pName)
{
    return pName.compare(0, 8, "Skeleton") == 0;
}

/// In older files, the sensor of the head measured the absolute direction of the bone, because the bone of the
/// neck was wrong. This range is useless for the angle between neck and head.
bool
isOldHeadSensor(const ActuatorData& pSensor)
{
    static const std::string ending = "_NeckHeadDirSensor";
    const std::string& name = pSensor.mName;
    return name.size() > ending.size() && name.compare(name.size() - ending.size(), ending.size(), ending) == 0
        && pSensor.mMinDirection.isApprox(Vectorf<3>(0.30995f, 0.0f, 0.0f), 1e-3f) && pSensor.mMaxDirection.isApprox(Vectorf<3>(1.48123f, 0.999604f, 0.0f), 1e-3f);
}

} // namespace

// files

std::string
SerializeTools::load(const std::string& pFileName)
{
    std::ifstream file(pFileName, std::ios::binary);
    std::stringstream text;
    if (file) text << file.rdbuf();
    if (!file || file.bad()) throw SerializeException("can't read " + pFileName);

    return text.str();
}

void
SerializeTools::save(const std::string& pText, const std::string& pFileName)
{
    std::ofstream file(pFileName, std::ios::binary);
    file << pText;
    file.close();
    if (!file) throw SerializeException("can't write " + pFileName);
}

void
SerializeTools::saveSimulation(const std::string& pFileName)
{
    save(serializeSimulation(), pFileName);
}

void
SerializeTools::restoreSimulation(const std::string& pFileName)
{
    deserializeSimulation(load(pFileName));
}

void
SerializeTools::saveCreature(const std::string& pSegmentName, const std::string& pFileName)
{
    save(serializeCreature(pSegmentName), pFileName);
}

void
SerializeTools::restoreCreature(const std::string& pFileName)
{
    deserializeCreature(load(pFileName));
}

void
SerializeTools::restoreCreature(const std::string& pFileName, const std::string& pCreatureName, const Vectorf<3>& pPosition, const Vectorf<3>& pDirection, float pScale)
{
    deserializeCreature(load(pFileName), pCreatureName, pPosition, pDirection, pScale);
}

void
SerializeTools::saveVisualization(const std::string& pFileName, const RenderSettings& pSettings)
{
    save(serializeVisualization(pSettings), pFileName);
}

RenderSettings
SerializeTools::restoreVisualization(const std::string& pFileName)
{
    return deserializeVisualization(load(pFileName));
}

// from the simulation to data

CreatureData
SerializeTools::gather(const std::vector<const BodySegment*>& pSegments, bool pAllNeurons)
{
    BodySimulation& bodySimulation = BodySimulation::get();
    CreatureData creatures;

    // all objects are saved in the order of the simulation, because it has a small effect on the movement

    std::map<const Spring*, int> springIndices;
    for (const BodySegment* segment : pSegments)
    {
        for (const DirSpring* spring : segment->springs()) springIndices[spring] = -1;
    }

    std::map<const MassPoint*, int> pointIndices;
    const auto pointIndex = [&](const MassPoint* pPoint)
    {
        const auto entry = pointIndices.insert({ pPoint, static_cast<int>(creatures.mMassPoints.size()) });
        if (entry.second)
        {
            MassPointData data;
            data.mMass = pPoint->mass();
            data.mPosition = pPoint->position();
            data.mVelocity = pPoint->velocity();
            creatures.mMassPoints.push_back(data);
        }
        return entry.first->second;
    };

    for (const Spring* simulationSpring : SpringSimulation::get().springs())
    {
        const auto entry = springIndices.find(simulationSpring);
        if (entry == springIndices.end()) continue;

        const DirSpring& spring = static_cast<const DirSpring&>(*simulationSpring);
        entry->second = static_cast<int>(creatures.mSprings.size());

        SpringData data;
        data.mMassPoint1 = pointIndex(spring.massPoint1());
        data.mMassPoint2 = pointIndex(spring.massPoint2());
        data.mRestLength = spring.restLength();
        data.mRestDirection = spring.restDir();
        data.mStiffness = spring.stiffness();
        data.mDirStiffness = spring.dirStiffness();
        data.mType = spring.type();
        data.mDamping = spring.damping();
        if (const AngleSpring* angleSpring = dynamic_cast<const AngleSpring*>(&spring))
        {
            data.mTwistKnown = true;
            data.mTwistStiffness = angleSpring->twistStiffness();
            data.mRestTwist = angleSpring->restTwist();
            data.mNormal = angleSpring->normal();
            data.mRollSpeed = angleSpring->rollSpeed();
        }
        creatures.mSprings.push_back(data);
    }

    std::map<const BodyNode*, int> nodeIndices;
    for (size_t sI = 0; sI < pSegments.size(); ++sI) nodeIndices[pSegments[sI]->node()] = static_cast<int>(sI);

    for (const BodySegment* segment : pSegments)
    {
        SegmentData data;
        data.mName = segment->mName;
        for (const DirSpring* spring : segment->springs()) data.mSprings.push_back(springIndices[spring]);
        data.mWidthProfile = segment->mWidthProfile;
        data.mRootPosition = segment->mRootPosition;
        data.mSpringType = segment->mSpringType;
        data.mSpringLength = segment->mSpringLength;
        data.mPointMass = segment->mPointMass;
        data.mSpringLengthStiffness = segment->mSpringLengthStiffness;
        data.mSpringDirStiffness = segment->mSpringDirStiffness;
        data.mSpringTwistStiffness = segment->mSpringTwistStiffness;
        data.mSpringDamping = segment->mSpringDamping;
        data.mWidth = segment->mWidth;
        data.mRootFixed = segment->mRootFixed;
        data.mTipFixed = segment->mTipFixed;

        const BodyNode* previousNode = segment->node()->previousNode();
        if (previousNode != nullptr)
        {
            data.mPreviousSegment = nodeIndices[previousNode];
            data.mAttachmentIndex = segment->node()->attachmentIndex();
        }

        for (const Boundary* boundary : bodySimulation.segmentBoundaries(segment->mName)) data.mBoundaries.insert(data.mBoundaries.begin(), boundary->name());

        creatures.mSegments.push_back(data);
    }

    // motors and sensors without a neuron or spring have no effect, and are left out

    const std::set<const BodySegment*> segmentSet(pSegments.begin(), pSegments.end());
    std::vector<const Neuron*> foundNeurons;
    const auto gatherActuator = [&](const auto& pActuator, ActuatorData& pData)
    {
        if (pActuator.neuron() == nullptr || pActuator.segment() == nullptr || pActuator.spring() == nullptr) return false;
        if (segmentSet.count(pActuator.segment()) == 0) return false;

        pData.mName = pActuator.name();
        pData.mNeuron = pActuator.neuron()->name();
        pData.mSegment = pActuator.segment()->name();
        pData.mSpring = pActuator.segment()->springIndex(pActuator.spring());
        pData.mEffectScale = pActuator.effectScale();
        foundNeurons.push_back(pActuator.neuron());
        return true;
    };
    const auto setDirection = [](const auto& pActuator, ActuatorData& pData)
    {
        pData.mType = ActuatorData::Type::Direction;
        pData.mMinDirection = pActuator.minDirection();
        pData.mMaxDirection = pActuator.maxDirection();
    };
    const auto setAngles = [](const auto& pActuator, ActuatorData& pData)
    {
        pData.mType = ActuatorData::Type::Angle;
        pData.mMinAngles = pActuator.minAngles();
        pData.mMaxAngles = pActuator.maxAngles();
    };
    const auto setLength = [](const auto& pActuator, ActuatorData& pData)
    {
        pData.mType = ActuatorData::Type::Length;
        pData.mMinLength = pActuator.minLength();
        pData.mMaxLength = pActuator.maxLength();
    };

    for (const MotorNeuron* motor : bodySimulation.motorNeurons())
    {
        ActuatorData data;
        if (!gatherActuator(*motor, data)) continue;

        data.mMinActivity = motor->minActivity();
        data.mMaxActivity = motor->maxActivity();

        if (const DirMotor* dirMotor = dynamic_cast<const DirMotor*>(motor)) setDirection(*dirMotor, data);
        else if (const AngleMotor* angleMotor = dynamic_cast<const AngleMotor*>(motor)) setAngles(*angleMotor, data);
        else if (const LengthMotor* lengthMotor = dynamic_cast<const LengthMotor*>(motor)) setLength(*lengthMotor, data);
        else throw SerializeException("motor " + motor->name() + " can't be saved because its type is unknown");

        creatures.mMotors.push_back(data);
    }

    for (const SensorNeuron* sensor : bodySimulation.sensorNeurons())
    {
        ActuatorData data;
        if (!gatherActuator(*sensor, data)) continue;

        if (const DirSensor* dirSensor = dynamic_cast<const DirSensor*>(sensor)) setDirection(*dirSensor, data);
        else if (const AngleSensor* angleSensor = dynamic_cast<const AngleSensor*>(sensor)) setAngles(*angleSensor, data);
        else if (const LengthSensor* lengthSensor = dynamic_cast<const LengthSensor*>(sensor)) setLength(*lengthSensor, data);
        else if (const TouchSensor* touchSensor = dynamic_cast<const TouchSensor*>(sensor))
        {
            data.mType = ActuatorData::Type::Touch;
            data.mMinTouch = touchSensor->minTouch();
            data.mMaxTouch = touchSensor->maxTouch();
        }
        else throw SerializeException("sensor " + sensor->name() + " can't be saved because its type is unknown");

        creatures.mSensors.push_back(data);
    }

    // find all neurons with a direct or indirect connection. The search doesn't continue at the neurons of
    // skeletons, because other creatures can be connected to them too.
    std::set<const Neuron*> neuronSet;
    if (pAllNeurons)
    {
        // Skeletons create their neurons themselves, so only those are saved that affect a creature or are affected by one
        std::set<const Neuron*> unusedNeurons;
        for (const auto& skeleton : bodySimulation.skeletons())
        {
            for (int jI = 0; jI < skeleton->format()->jointCount(); ++jI)
            {
                const Neuron* neuron = NeuralSimulation::get().neuron(Skeleton::neuronName(skeleton->id(), skeleton->format()->jointName(jI)));
                if (neuron != nullptr && neuron->inputConnections().empty() && neuron->outputConnections().empty()) unusedNeurons.insert(neuron);
            }
        }
        for (const Neuron* neuron : foundNeurons) unusedNeurons.erase(neuron);

        for (const Neuron* neuron : NeuralSimulation::get().neurons())
        {
            if (unusedNeurons.count(neuron) == 0) neuronSet.insert(neuron);
        }
    }
    while (!foundNeurons.empty())
    {
        const Neuron* neuron = foundNeurons.back();
        foundNeurons.pop_back();
        if (!neuronSet.insert(neuron).second || isSkeletonName(neuron->name())) continue;

        for (const NeuralConnection* connection : neuron->inputConnections()) foundNeurons.push_back(connection->neuron1());
        for (const NeuralConnection* connection : neuron->outputConnections()) foundNeurons.push_back(connection->neuron2());
    }

    for (const Neuron* neuron : NeuralSimulation::get().neurons())
    {
        if (neuronSet.count(neuron) == 0) continue;

        NeuronData data;
        data.mName = neuron->mName;
        data.mActivity = neuron->mActivity;
        data.mNextActivity = neuron->mBackupActivity;
        data.mMinActivity = neuron->mMinActivity;
        data.mMaxActivity = neuron->mMaxActivity;
        data.mGain = neuron->mGain;
        data.mDecay = neuron->mDecay;
        data.mFireThreshold = neuron->mFireThreshold;
        data.mFireDecay = neuron->mFireDecay;
        data.mRefractoryPeriod = neuron->mRefractoryPeriod;
        data.mCurrentRefractoryPeriod = neuron->mCurrentRefractoryPeriod;
        creatures.mNeurons.push_back(data);

        for (const NeuralConnection* connection : neuron->outputConnections())
        {
            if (neuronSet.count(connection->neuron2()) == 0) continue;

            ConnectionData connectionData;
            connectionData.mNeuron1 = neuron->name();
            connectionData.mNeuron2 = connection->neuron2()->name();
            connectionData.mScale = connection->scale();
            connectionData.mDelay = connection->delay();
            for (const NeuralSignal& signal : connection->signalQueue()) connectionData.mSignals.push_back({ signal.mDelay, signal.mValue });
            creatures.mConnections.push_back(connectionData);
        }
    }

    return creatures;
}

std::string
SerializeTools::serializeCreature(const std::string& pSegmentName) const
{
    return SerializeFormat::write(gatherCreature(pSegmentName));
}

CreatureData
SerializeTools::gatherCreature(const std::string& pSegmentName) const
{
    const BodySegment* segment = BodySimulation::get().bodySegment(pSegmentName);
    if (segment == nullptr)
    {
        const std::vector<BodySegment*> matches = BodySimulation::get().bodySegments(pSegmentName);
        if (matches.empty()) throw SerializeException("there is no body segment " + pSegmentName);
        segment = matches.front();
    }

    const BodyNode* root = segment->node();
    while (root->previousNode() != nullptr) root = root->previousNode();

    std::vector<const BodySegment*> segments;
    const std::function<void(const BodyNode*)> addSegments = [&](const BodyNode* pNode)
    {
        segments.push_back(pNode->bodySegment());
        for (const BodyNode* node : pNode->nextNodes()) addSegments(node);
    };
    addSegments(root);

    return gather(segments, false);
}

void
SerializeTools::gatherSkeletons(SimulationData& pData)
{
    const BodySimulation& bodySimulation = BodySimulation::get();

    for (const auto& skeleton : bodySimulation.skeletons())
    {
        SkeletonTrackData data(skeleton->format());
        data.mSkeletonId = skeleton->id();
        data.mValid = skeleton->active();
        for (int jI = 0; jI < skeleton->format()->jointCount(); ++jI) data.mPositions[jI] = skeleton->jointPosition(jI);
        pData.mSkeletons.push_back(data);
    }

    for (const SensorNeuron* sensor : bodySimulation.sensorNeurons())
    {
        const DirSensor* dirSensor = dynamic_cast<const DirSensor*>(sensor);
        if (dirSensor == nullptr || sensor->segment() != nullptr || sensor->neuron() == nullptr || !isSkeletonName(sensor->name())) continue;

        ActuatorData data;
        data.mName = sensor->name();
        data.mNeuron = sensor->neuron()->name();
        data.mSpring = -1;
        data.mMinDirection = dirSensor->minDirection();
        data.mMaxDirection = dirSensor->maxDirection();
        data.mEffectScale = sensor->effectScale();
        pData.mSkeletonSensors.push_back(data);
    }

    for (const SkeletonAttachment* attachment : bodySimulation.skeletonAttachments())
    {
        // an attachment to something that doesn't exist couldn't be loaded
        if (attachment->findPoints()[0] == nullptr) continue;
        if (bodySimulation.skeleton(attachment->skeletonIndex()) != nullptr && !attachment->valid()) continue;

        SkeletonAttachmentData data;
        data.mName = attachment->name();
        data.mSegment = attachment->segment()->name();
        data.mMassPoint = attachment->massPointIndex();
        data.mSpring = attachment->springIndex();
        data.mSkeleton = attachment->skeletonIndex();
        data.mJoint1 = attachment->joint1();
        data.mJoint2 = attachment->joint2();
        data.mOffset = attachment->offset();
        data.mMirrored = attachment->mirrored();
        data.mStiffness = attachment->stiffness();
        data.mMassesKnown = true;
        for (const SkeletonAttachment::HeldPoint& heldPoint : attachment->mHeldPoints)
        {
            if (heldPoint.mPoint != nullptr) data.mMasses.push_back(heldPoint.mOriginalMass);
        }
        pData.mSkeletonAttachments.push_back(data);
    }
}

SimulationData
SerializeTools::gatherSimulation() const
{
    const BodySimulation& bodySimulation = BodySimulation::get();
    const SpringSimulation& springSimulation = SpringSimulation::get();

    SimulationData data;
    data.mStepSize = bodySimulation.springStepSize();
    data.mStepCount = bodySimulation.springStepCount();
    data.mSpace = springSimulation.space() == SimulationSpace::Planar ? SimulationData::Space::Planar : SimulationData::Space::Spatial;
    data.mGravity = springSimulation.gravity();
    data.mDamping = springSimulation.damping();
    data.mViscosityScale = springSimulation.viscosityScale();
    data.mPropulsionScale = springSimulation.propulsionScale();
    data.mPhysicalMedium = springSimulation.medium() == Medium::Physical;
    data.mDrag = springSimulation.drag();
    data.mDragRatio = springSimulation.dragRatio();
    data.mGround = springSimulation.ground();

    data.mSegmentDefaults.mSpringType = BodySegment::sSpringType;
    data.mSegmentDefaults.mSpringLength = BodySegment::sSpringLength;
    data.mSegmentDefaults.mSpringLengthStiffness = BodySegment::sSpringLengthStiffness;
    data.mSegmentDefaults.mSpringDirStiffness = BodySegment::sSpringDirStiffness;
    data.mSegmentDefaults.mSpringTwistStiffness = BodySegment::sSpringTwistStiffness;
    data.mSegmentDefaults.mSpringDamping = BodySegment::sSpringDamping;
    data.mSegmentDefaults.mPointMass = BodySegment::sPointMass;
    data.mSegmentDefaults.mWidth = BodySegment::sWidth;

    for (const Boundary* boundary : bodySimulation.boundaries()) data.mBoundaries.push_back(*boundary);

    for (const PointAttraction* attraction : bodySimulation.pointAttractions())
    {
        if (attraction->segment() == nullptr) continue;

        AttractionData attractionData;
        attractionData.mName = attraction->name();
        attractionData.mSegment = attraction->segment()->name();
        attractionData.mMassPoint = attraction->massPointIndex();
        attractionData.mPosition = attraction->position();
        attractionData.mForce = attraction->force();
        data.mAttractions.push_back(attractionData);
    }

    gatherSkeletons(data);

    const std::vector<BodySegment*>& segments = bodySimulation.bodySegments();
    data.mCreatures = gather(std::vector<const BodySegment*>(segments.begin(), segments.end()), true);

    return data;
}

// from data to the simulation

void
SerializeTools::addPrefix(CreatureData& pCreature, const std::string& pPrefix)
{
    const auto add = [&pPrefix](std::string& pName)
    {
        if (!isSkeletonName(pName)) pName = pPrefix + pName;
    };

    for (NeuronData& neuron : pCreature.mNeurons) add(neuron.mName);
    for (ConnectionData& connection : pCreature.mConnections)
    {
        add(connection.mNeuron1);
        add(connection.mNeuron2);
    }
    for (SegmentData& segment : pCreature.mSegments) segment.mName = pPrefix + segment.mName;

    for (std::vector<ActuatorData>* actuators : { &pCreature.mMotors, &pCreature.mSensors })
    {
        for (ActuatorData& actuator : *actuators)
        {
            add(actuator.mName);
            add(actuator.mNeuron);
            actuator.mSegment = pPrefix + actuator.mSegment;
        }
    }
}

void
SerializeTools::transform(CreatureData& pCreature, const Vectorf<3>& pPosition, const Vectorf<3>& pDirection, float pScale)
{
    Vectorf<3> center = Vectorf<3>::Zero();
    for (const MassPointData& point : pCreature.mMassPoints) center += point.mPosition;
    if (!pCreature.mMassPoints.empty()) center /= static_cast<float>(pCreature.mMassPoints.size());

    Vectorf<3> direction = Vectorf<3>::Zero();
    for (const SpringData& spring : pCreature.mSprings)
    {
        direction += (pCreature.mMassPoints[spring.mMassPoint2].mPosition - pCreature.mMassPoints[spring.mMassPoint1].mPosition).normalized();
    }

    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();
    if (direction.norm() > 1.0e-4f && pDirection.norm() > 0.0f)
    {
        // directions in the x/y plane turn around z, so that flat creatures always stay flat and are never mirrored
        direction.normalize();
        const Vectorf<3> newDirection = pDirection.normalized();
        if (std::abs(direction.z()) < 1.0e-6f && std::abs(newDirection.z()) < 1.0e-6f) rotation = MathTools::refToPlanarDirection(newDirection) * MathTools::refToPlanarDirection(direction).transpose();
        else rotation = Eigen::Quaternionf::FromTwoVectors(direction, newDirection).toRotationMatrix();
    }

    for (MassPointData& point : pCreature.mMassPoints)
    {
        point.mPosition = pPosition + rotation * (point.mPosition - center) * pScale;
        point.mVelocity = rotation * point.mVelocity;
    }
    for (SegmentData& segment : pCreature.mSegments) segment.mRootPosition = pPosition + rotation * (segment.mRootPosition - center) * pScale;
    for (SpringData& spring : pCreature.mSprings)
    {
        spring.mRestLength *= pScale;
        spring.mNormal = rotation * spring.mNormal;
    }
}

void
SerializeTools::check(const CreatureData& pCreatures)
{
    const NeuralSimulation& neuralSimulation = NeuralSimulation::get();

    for (const SegmentData& segment : pCreatures.mSegments)
    {
        if (BodySimulation::get().bodySegment(segment.mName) != nullptr) throw SerializeException("there is a body segment " + segment.mName + " already");
    }

    std::set<std::string> neuronNames;
    for (const NeuronData& neuron : pCreatures.mNeurons)
    {
        neuronNames.insert(neuron.mName);
        if (!isSkeletonName(neuron.mName) && neuralSimulation.neuron(neuron.mName) != nullptr) throw SerializeException("there is a neuron " + neuron.mName + " already");
    }

    const auto checkNeuron = [&](const std::string& pName, const std::string& pUser)
    {
        if (neuronNames.count(pName) == 0 && neuralSimulation.neuron(pName) == nullptr) throw SerializeException("neuron " + pName + " doesn't exist, but is used by " + pUser);
    };
    for (const ConnectionData& connection : pCreatures.mConnections)
    {
        checkNeuron(connection.mNeuron1, "a connection to " + connection.mNeuron2);
        checkNeuron(connection.mNeuron2, "a connection from " + connection.mNeuron1);
    }
    for (const ActuatorData& motor : pCreatures.mMotors) checkNeuron(motor.mNeuron, motor.mName);
    for (const ActuatorData& sensor : pCreatures.mSensors) checkNeuron(sensor.mNeuron, sensor.mName);
}

void
SerializeTools::create(const CreatureData& pCreatures, bool pReplaceSkeletonNeurons)
{
    BodySimulation& bodySimulation = BodySimulation::get();
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();
    SpringSimulation& springSimulation = SpringSimulation::get();

    for (const NeuronData& data : pCreatures.mNeurons)
    {
        // the neurons of skeletons can exist already
        Neuron* neuron = neuralSimulation.neuron(data.mName);
        if (neuron != nullptr && !pReplaceSkeletonNeurons) continue;

        if (neuron == nullptr)
        {
            neuron = new Neuron(data.mName, data.mActivity, data.mMinActivity, data.mMaxActivity, data.mGain, data.mDecay, data.mFireThreshold, data.mFireDecay, data.mRefractoryPeriod);
        }
        else
        {
            neuron->mActivity = data.mActivity;
            neuron->mMinActivity = data.mMinActivity;
            neuron->mMaxActivity = data.mMaxActivity;
            neuron->mGain = data.mGain;
            neuron->mDecay = data.mDecay;
            neuron->mFireThreshold = data.mFireThreshold;
            neuron->mFireDecay = data.mFireDecay;
            neuron->mRefractoryPeriod = data.mRefractoryPeriod;
        }
        neuron->mBackupActivity = data.mNextActivity;
        neuron->mCurrentRefractoryPeriod = data.mCurrentRefractoryPeriod;
    }

    for (const ConnectionData& data : pCreatures.mConnections)
    {
        Neuron* neuron1 = neuralSimulation.neuron(data.mNeuron1);
        Neuron* neuron2 = neuralSimulation.neuron(data.mNeuron2);
        NeuralConnection* connection = neuron1->connect(neuron2, data.mScale, data.mDelay);
        if (connection == nullptr) continue;

        for (const std::pair<int, float>& signal : data.mSignals) connection->mSignalQueue.push_back({ signal.first, signal.second });
    }

    // only create what belongs to a segment, because nobody would delete the rest
    std::set<int> usedSprings;
    for (const SegmentData& segment : pCreatures.mSegments) usedSprings.insert(segment.mSprings.begin(), segment.mSprings.end());

    std::map<int, MassPoint*> massPoints;
    const auto massPoint = [&](int pIndex)
    {
        MassPoint*& point = massPoints[pIndex];
        if (point == nullptr)
        {
            const MassPointData& data = pCreatures.mMassPoints[pIndex];
            point = new MassPoint(data.mMass, data.mPosition);
            point->setVelocity(data.mVelocity);
        }
        return point;
    };

    std::map<int, DirSpring*> springs;
    for (int index : usedSprings)
    {
        const SpringData& data = pCreatures.mSprings[index];
        MassPoint* point1 = massPoint(data.mMassPoint1);
        MassPoint* point2 = massPoint(data.mMassPoint2);
        if (data.mType == SpringType::Angled) springs[index] = new AngleSpring(point1, point2, data.mRestLength, data.mStiffness, data.mRestDirection, data.mDirStiffness, data.mDamping);
        else springs[index] = new DirSpring(point1, point2, data.mRestLength, data.mStiffness, data.mRestDirection, data.mDirStiffness, data.mDamping);
        springSimulation.addSpring(springs[index]);
    }

    // The twist needs the frames of the previous springs, so all of them come first. If the twist is not known, the
    // springs are at rest the way they are.
    std::vector<std::pair<const SpringData*, AngleSpring*>> angleSprings;
    for (const auto& spring : springs)
    {
        if (AngleSpring* angleSpring = dynamic_cast<AngleSpring*>(spring.second)) angleSprings.push_back({ &pCreatures.mSprings[spring.first], angleSpring });
    }
    for (const auto& spring : angleSprings)
    {
        spring.second->setNormal(spring.first->mTwistKnown ? spring.first->mNormal : Vectorf<3>(AngleSpring::referenceFrame(spring.second->direction()).col(1)));
        spring.second->setRollSpeed(spring.first->mRollSpeed);
        spring.second->setTwistStiffness(spring.first->mTwistStiffness);
        spring.second->setRestTwist(spring.first->mRestTwist);
    }
    for (const auto& spring : angleSprings)
    {
        spring.second->updateRestDirection();
        if (!spring.first->mTwistKnown) spring.second->setRestTwist(spring.second->twist());
    }

    std::vector<BodySegment*> segments;
    for (const SegmentData& data : pCreatures.mSegments)
    {
        std::vector<DirSpring*> segmentSprings;
        for (int index : data.mSprings) segmentSprings.push_back(springs[index]);

        BodySegment* segment = new BodySegment(data.mName, segmentSprings, data.mWidthProfile);
        segment->mRootPosition = data.mRootPosition;
        segment->mSpringType = data.mSpringType;
        segment->mSpringLength = data.mSpringLength;
        segment->mPointMass = data.mPointMass;
        segment->mSpringLengthStiffness = data.mSpringLengthStiffness;
        segment->mSpringDirStiffness = data.mSpringDirStiffness;
        segment->mSpringTwistStiffness = data.mSpringTwistStiffness;
        segment->mSpringDamping = data.mSpringDamping;
        segment->mWidth = data.mWidth;
        // not fixRoot() and fixTip(), because the mass points have the right mass already
        segment->mRootFixed = data.mRootFixed;
        segment->mTipFixed = data.mTipFixed;
        segments.push_back(segment);

        for (auto boundary = data.mBoundaries.rbegin(); boundary != data.mBoundaries.rend(); ++boundary) bodySimulation.addBoundaryAssignment(data.mName, *boundary);
    }

    for (size_t sI = 0; sI < segments.size(); ++sI)
    {
        const SegmentData& data = pCreatures.mSegments[sI];
        if (data.mPreviousSegment >= 0) segments[data.mPreviousSegment]->node()->directAttach(segments[sI]->node(), data.mAttachmentIndex);
    }

    springSimulation.update();

    for (const ActuatorData& data : pCreatures.mMotors)
    {
        MotorNeuron* motor;
        if (data.mType == ActuatorData::Type::Direction)
        {
            DirMotor* dirMotor = new DirMotor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            dirMotor->setMinDirection(data.mMinDirection);
            dirMotor->setMaxDirection(data.mMaxDirection);
            motor = dirMotor;
        }
        else if (data.mType == ActuatorData::Type::Angle)
        {
            AngleMotor* angleMotor = new AngleMotor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            angleMotor->setMinAngles(data.mMinAngles);
            angleMotor->setMaxAngles(data.mMaxAngles);
            motor = angleMotor;
        }
        else
        {
            LengthMotor* lengthMotor = new LengthMotor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            lengthMotor->setMinLength(data.mMinLength);
            lengthMotor->setMaxLength(data.mMaxLength);
            motor = lengthMotor;
        }
        motor->setMinNeuralActivity(data.mMinActivity);
        motor->setMaxNeuralActivity(data.mMaxActivity);
        motor->setEffectScale(data.mEffectScale);
    }

    for (const ActuatorData& data : pCreatures.mSensors)
    {
        SensorNeuron* sensor;
        if (data.mType == ActuatorData::Type::Direction)
        {
            DirSensor* dirSensor = new DirSensor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            dirSensor->setMinDirection(data.mMinDirection);
            dirSensor->setMaxDirection(data.mMaxDirection);
            sensor = dirSensor;
        }
        else if (data.mType == ActuatorData::Type::Angle)
        {
            AngleSensor* angleSensor = new AngleSensor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            angleSensor->setMinAngles(data.mMinAngles);
            angleSensor->setMaxAngles(data.mMaxAngles);
            sensor = angleSensor;
        }
        else if (data.mType == ActuatorData::Type::Touch)
        {
            TouchSensor* touchSensor = new TouchSensor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            touchSensor->setMinTouch(data.mMinTouch);
            touchSensor->setMaxTouch(data.mMaxTouch);
            sensor = touchSensor;
        }
        else
        {
            LengthSensor* lengthSensor = new LengthSensor(data.mName, data.mNeuron, data.mSegment, data.mSpring);
            lengthSensor->setMinLength(data.mMinLength);
            lengthSensor->setMaxLength(data.mMaxLength);
            sensor = lengthSensor;
        }
        sensor->setEffectScale(data.mEffectScale);
    }
}

void
SerializeTools::createAttachments(const std::vector<SkeletonAttachmentData>& pAttachments)
{
    for (const SkeletonAttachmentData& data : pAttachments)
    {
        SkeletonAttachment* attachment;
        if (data.mMassPoint >= 0) attachment = new SkeletonAttachment(data.mName, data.mSegment, data.mMassPoint, data.mSkeleton, data.mJoint1);
        else attachment = new SkeletonAttachment(data.mName, data.mSegment, data.mSpring, data.mSkeleton, data.mJoint1, data.mJoint2, data.mOffset, data.mMirrored);
        attachment->setStiffness(data.mStiffness);

        const std::array<MassPoint*, 2> points = attachment->findPoints();
        std::vector<float> masses = data.mMasses;

        if (!data.mMassesKnown && points[0]->mass() == 0.0f)
        {
            // The original software saved the masses during the attachment, and the creature stayed fixed
            // after it. Use the mass of new points instead, unless the point is fixed for another reason.
            const BodySegment* segment = attachment->segment();
            for (const MassPoint* point : points)
            {
                const bool fixed = (segment->mRootFixed && point == segment->massPoint(0)) || (segment->mTipFixed && point == segment->massPoint(static_cast<unsigned int>(segment->springs().size())));
                masses.push_back(fixed ? 0.0f : segment->mPointMass);
            }
        }

        for (size_t pI = 0; pI < points.size() && pI < masses.size(); ++pI)
        {
            attachment->mHeldPoints[pI].mPoint = points[pI];
            attachment->mHeldPoints[pI].mOriginalMass = masses[pI];
        }
    }
}

void
SerializeTools::deserializeCreature(const std::string& pText)
{
    const CreatureData creature = SerializeFormat::readCreature(pText);
    check(creature);
    create(creature, false);
}

void
SerializeTools::deserializeCreature(const std::string& pText, const std::string& pCreatureName, const Vectorf<3>& pPosition, const Vectorf<3>& pDirection, float pScale)
{
    CreatureData creature = SerializeFormat::readCreature(pText);
    if (!pCreatureName.empty()) addPrefix(creature, pCreatureName + "_");
    transform(creature, pPosition, pDirection, pScale);
    check(creature);
    create(creature, false);
}

void
SerializeTools::applySegmentDefaults(const SegmentData& pDefaults)
{
    BodySegment::configureSpringType(pDefaults.mSpringType);
    BodySegment::configureSpringLength(pDefaults.mSpringLength);
    BodySegment::configureSpringLengthStiffness(pDefaults.mSpringLengthStiffness);
    BodySegment::configureSpringDirStiffness(pDefaults.mSpringDirStiffness);
    BodySegment::configureSpringTwistStiffness(pDefaults.mSpringTwistStiffness);
    BodySegment::configureSpringDamping(pDefaults.mSpringDamping);
    BodySegment::configurePointMass(pDefaults.mPointMass);
    BodySegment::configureWidth(pDefaults.mWidth);
}

std::string
SerializeTools::serializeSimulation() const
{
    return SerializeFormat::write(gatherSimulation());
}

void
SerializeTools::deserializeSimulation(const std::string& pText)
{
    restoreSimulation(SerializeFormat::readSimulation(pText));
}

void
SerializeTools::restoreSimulation(const SimulationData& data)
{
    check(data.mCreatures);

    BodySimulation& bodySimulation = BodySimulation::get();
    bodySimulation.setSpringSimStepSize(data.mStepSize);
    bodySimulation.setSpringSimStepCount(data.mStepCount);

    SpringSimulation& springSimulation = SpringSimulation::get();
    if (data.mSpace != SimulationData::Space::Unknown) springSimulation.setSpace(data.mSpace == SimulationData::Space::Planar ? SimulationSpace::Planar : SimulationSpace::Spatial);
    springSimulation.setGravity(data.mGravity);
    if (data.mDampingKnown) springSimulation.setDamping(data.mDamping);
    springSimulation.setViscosityScale(data.mViscosityScale);
    springSimulation.setPropulsionScale(data.mPropulsionScale);
    springSimulation.setMedium(data.mPhysicalMedium ? Medium::Physical : Medium::Original);
    springSimulation.setDrag(data.mDrag);
    springSimulation.setDragRatio(data.mDragRatio);
    springSimulation.ground() = data.mGround;

    applySegmentDefaults(data.mSegmentDefaults);

    for (const Boundary& boundary : data.mBoundaries) bodySimulation.addBoundary(boundary);

    // before the creatures, so that the sensors have the same order as before
    bodySimulation.addSkeletons(data.mSkeletonCount - static_cast<int>(bodySimulation.skeletons().size()));
    std::vector<std::shared_ptr<const SkeletonFormat>> formats(data.mSkeletonCount, SkeletonFormat::standard());
    for (const SkeletonTrackData& skeleton : data.mSkeletons) formats[skeleton.mSkeletonId] = skeleton.mFormat;
    for (size_t sI = 0; sI < formats.size(); ++sI) bodySimulation.skeleton(static_cast<unsigned int>(sI))->setFormat(formats[sI]);
    for (const ActuatorData& sensorData : data.mSkeletonSensors)
    {
        DirSensor* sensor = dynamic_cast<DirSensor*>(bodySimulation.sensorNeuron(sensorData.mName));
        if (sensor == nullptr || sensorData.mType != ActuatorData::Type::Direction) continue;

        sensor->setEffectScale(sensorData.mEffectScale);
        if (isOldHeadSensor(sensorData)) continue;
        sensor->setMinDirection(sensorData.mMinDirection);
        sensor->setMaxDirection(sensorData.mMaxDirection);
    }
    for (SkeletonTrackData skeleton : data.mSkeletons)
    {
        // the last position is also known if the person is not visible
        const bool active = skeleton.mValid;
        skeleton.mValid = true;
        bodySimulation.updateSkeleton(skeleton);
        skeleton.mValid = active;
        bodySimulation.updateSkeleton(skeleton);
    }

    create(data.mCreatures, true);
    createAttachments(data.mSkeletonAttachments);
    for (const AttractionData& attraction : data.mAttractions) new PointAttraction(attraction.mName, attraction.mSegment, attraction.mMassPoint, attraction.mPosition, attraction.mForce);
}

// visualization

namespace
{

json
writeStyle(const VisualStyle& pStyle, bool pSegment)
{
    json data = {
        { "Color", pStyle.mColor },
        { "TextureOffset", { pStyle.mTextureOffset.x(), pStyle.mTextureOffset.y() } },
        { "TextureScale", { pStyle.mTextureScale.x(), pStyle.mTextureScale.y() } },
        { "TextureColorScale", pStyle.mTextureColorScale },
        { "TextureAlphaScale", pStyle.mTextureAlphaScale } };
    if (pSegment)
    {
        data["WidthScale"] = pStyle.mWidthScale;
        data["TwistStripeScale"] = pStyle.mTwistStripeScale;
    }
    return data;
}

VisualStyle
readStyle(const JsonReader& pData, bool pSegment)
{
    VisualStyle style;
    style.mColor = pData.floats<4>("Color");
    style.mTextureOffset = pData.vector<2>("TextureOffset");
    style.mTextureScale = pData.vector<2>("TextureScale");
    style.mTextureColorScale = pData.get<float>("TextureColorScale");
    style.mTextureAlphaScale = pData.get<float>("TextureAlphaScale");
    if (pSegment)
    {
        style.mWidthScale = pData.get<float>("WidthScale");
        if (pData.has("TwistStripeScale")) style.mTwistStripeScale = pData.get<float>("TwistStripeScale"); // not in older files
    }
    return style;
}

json
writeImages(const ImageSettings& pImages)
{
    return { { "ImageFileNames", pImages.mFileNames }, { "ImageIndex", pImages.mSelectedIndex } };
}

ImageSettings
readImages(const JsonReader& pData)
{
    ImageSettings images;
    images.mFileNames = pData.list<std::string>("ImageFileNames");
    images.mSelectedIndex = pData.get<int>("ImageIndex");
    return images;
}

} // namespace

VisualizationData
SerializeTools::gatherVisualization(const RenderSettings& pSettings) const
{
    BodyVisualization& visualization = BodyVisualization::get();
    visualization.update(); // creates the visual segments of new creatures

    VisualizationData data;
    data.mSettings = pSettings;
    data.mLightKnown = true;
    data.mDefaultSegmentStyle = visualization.defaultSegmentStyle();
    data.mDefaultWingStyle = visualization.defaultWingStyle();
    data.mCrossSection = visualization.crossSection().points();
    for (const auto& segment : visualization.visualBodySegments()) data.mSegments.push_back({ segment->name(), segment->style() });
    for (const auto& wing : visualization.visualBodyWings()) data.mWings.push_back({ wing->segmentNames(), wing->style() });
    for (const auto& boundary : visualization.visualBoundaries())
    {
        RegionData region;
        region.mBoundary = boundary->boundaryName();
        region.mVisible = boundary->regionVisible();
        region.mColor = boundary->regionColor();
        data.mRegions.push_back(region);
    }

    return data;
}

std::string
SerializeTools::serializeVisualization(const RenderSettings& pSettings) const
{
    return write(gatherVisualization(pSettings));
}

std::string
SerializeTools::write(const VisualizationData& pData)
{
    const RenderSettings& pSettings = pData.mSettings;
    const GlowSettings& glow = pSettings.mGlow;
    const FocusSettings& focus = pSettings.mFocus;
    const LightSettings& light = pSettings.mLight;
    const std::array<float, 4> background = { { pSettings.mBackground[0], pSettings.mBackground[1], pSettings.mBackground[2], 1.0f } };

    json data;
    data["GLPanelSettings"] = {
        { "ViewScale", { pSettings.mViewScale.x(), pSettings.mViewScale.y(), pSettings.mViewScale.z() } },
        { "ViewTranslation", { pSettings.mViewTranslation.x(), pSettings.mViewTranslation.y(), pSettings.mViewTranslation.z() } },
        { "BackgroundColor", background },
        { "BGColor", background },
        { "FinalScale", glow.mFinalScale },
        { "HRSurfaceScale", glow.mSurfaceScale },
        { "HRLongWireScale", glow.mLongWireScale },
        { "HRTransWireScale", glow.mTransWireScale },
        { "HRLineWidthScale", glow.mLineWidthScale },
        { "BlurLrSurfaceScale", glow.mBlurSurfaceScale },
        { "BlurLrLongWireScale", glow.mBlurLongWireScale },
        { "BlurLrTransWireScale", glow.mBlurTransWireScale },
        { "LRLineWidthScale", glow.mBlurLineWidthScale },

        // expected by the original software. This version doesn't have these images.
        { "LRSurfaceScale", 0.0f },
        { "LRLongWireScale", 0.0f },
        { "LRTransWireScale", 0.0f },
        { "BlurHrSurfaceScale", 0.0f },
        { "BlurHrLongWireScale", 0.0f },
        { "BlurHrTransWireScale", 0.0f },
        { "RenderSkeletons", pSettings.mShowSkeletons },
        { "RenderCollisionContours", false },

        // not in files of the original software
        { "BlurRadius", glow.mBlurRadius },
        { "BlurPasses", glow.mBlurPasses },
        { "FocusEnabled", focus.mEnabled },
        { "FocusDistance", focus.mDistance },
        { "FocusRange", focus.mRange },
        { "FocusFalloff", focus.mFalloff },
        { "FocusMaxBlur", focus.mMaxBlur } };
    if (pData.mLightKnown)
    {
        data["LightSettings"] = {
            { "Position", { light.mPosition.x(), light.mPosition.y(), light.mPosition.z() } },
            { "DiffuseScale", light.mDiffuseScale },
            { "AmbientScale", light.mAmbientScale },
            { "SpecularScale", light.mSpecularScale },
            { "SpecularPow", light.mSpecularPow } };
    }

    json& body = data["BodyVisualizationSettings"];
    body["SegmentImages"] = writeImages(pSettings.mSegmentImages);
    body["WingImages"] = writeImages(pSettings.mWingImages);
    body["RefBodySegment"] = writeStyle(pData.mDefaultSegmentStyle, true);
    body["RefBodySegment"]["LineWidth"] = pSettings.mSegmentLineWidth;
    body["RefBodyWing"] = writeStyle(pData.mDefaultWingStyle, false);
    body["RefBodyWing"]["LineWidth"] = pSettings.mWingLineWidth;

    std::vector<float> crossSection;
    for (const Vectorf<3>& point : pData.mCrossSection) crossSection.insert(crossSection.end(), point.data(), point.data() + 3);
    body["BodySegmentCrossSection"] = crossSection;

    json& segments = body["BodySegments"] = json::array();
    for (const auto& segment : pData.mSegments)
    {
        json segmentData = writeStyle(segment.second, true);
        segmentData["BodySegment"] = segment.first;
        segments.push_back({ { "BodySegment", segmentData } });
    }

    json& wings = body["BodyWings"] = json::array();
    for (const auto& wing : pData.mWings)
    {
        json wingData = writeStyle(wing.second, false);
        wingData["BodySegments"] = wing.first;
        wings.push_back({ { "BodyWing", wingData } });
    }

    json& regions = body["BoundaryRegions"] = json::array(); // not in files of the original software
    for (const RegionData& region : pData.mRegions) regions.push_back({ { "Boundary", region.mBoundary }, { "Visible", region.mVisible }, { "Color", region.mColor } });

    return JsonWriter::toText(data);
}

RenderSettings
SerializeTools::deserializeVisualization(const std::string& pText)
{
    return applyVisualization(readVisualization(pText));
}

VisualizationData
SerializeTools::readVisualization(const std::string& pText)
{
    const json data = JsonReader::parse(pText);
    const JsonReader reader(data, "");

    VisualizationData result;
    RenderSettings& settings = result.mSettings;

    const JsonReader panel = reader.child("GLPanelSettings");
    const std::array<float, 4> background = panel.floats<4>("BGColor");
    std::copy(background.begin(), background.begin() + 3, settings.mBackground.begin());
    settings.mShowSkeletons = panel.get<bool>("RenderSkeletons", false);
    settings.mViewScale = panel.vector<3>("ViewScale");
    settings.mViewTranslation = panel.vector<3>("ViewTranslation");

    GlowSettings& glow = settings.mGlow;
    glow.mFinalScale = panel.get<float>("FinalScale");
    glow.mSurfaceScale = panel.get<float>("HRSurfaceScale");
    glow.mLongWireScale = panel.get<float>("HRLongWireScale");
    glow.mTransWireScale = panel.get<float>("HRTransWireScale");
    glow.mLineWidthScale = panel.get<float>("HRLineWidthScale");
    glow.mBlurSurfaceScale = panel.get<float>("BlurLrSurfaceScale");
    glow.mBlurLongWireScale = panel.get<float>("BlurLrLongWireScale");
    glow.mBlurTransWireScale = panel.get<float>("BlurLrTransWireScale");
    glow.mBlurLineWidthScale = panel.get<float>("LRLineWidthScale");
    glow.mBlurRadius = panel.get<int>("BlurRadius", glow.mBlurRadius);
    glow.mBlurPasses = panel.get<int>("BlurPasses", glow.mBlurPasses);

    FocusSettings& focus = settings.mFocus;
    focus.mEnabled = panel.get<bool>("FocusEnabled", focus.mEnabled);
    focus.mDistance = panel.get<float>("FocusDistance", focus.mDistance);
    focus.mRange = panel.get<float>("FocusRange", focus.mRange);
    focus.mFalloff = panel.get<float>("FocusFalloff", focus.mFalloff);
    focus.mMaxBlur = panel.get<float>("FocusMaxBlur", focus.mMaxBlur);

    result.mLightKnown = reader.has("LightSettings");
    if (result.mLightKnown)
    {
        const JsonReader light = reader.child("LightSettings");
        settings.mLight.mPosition = light.vector<3>("Position");
        settings.mLight.mDiffuseScale = light.get<float>("DiffuseScale");
        settings.mLight.mAmbientScale = light.get<float>("AmbientScale");
        settings.mLight.mSpecularScale = light.get<float>("SpecularScale");
        settings.mLight.mSpecularPow = light.get<float>("SpecularPow");
    }

    const JsonReader body = reader.child("BodyVisualizationSettings");
    settings.mSegmentImages = readImages(body.child("SegmentImages"));
    settings.mWingImages = readImages(body.child("WingImages"));
    settings.mSegmentLineWidth = body.child("RefBodySegment").get<float>("LineWidth");
    settings.mWingLineWidth = body.child("RefBodyWing").get<float>("LineWidth");

    result.mDefaultSegmentStyle = readStyle(body.child("RefBodySegment"), true);
    result.mDefaultWingStyle = readStyle(body.child("RefBodyWing"), false);

    const std::vector<float> coordinates = body.list<float>("BodySegmentCrossSection");
    if (coordinates.size() % 3 != 0) body.child("BodySegmentCrossSection").fail("must have three values for each point");
    for (size_t cI = 0; cI < coordinates.size(); cI += 3) result.mCrossSection.push_back(Vectorf<3>(coordinates[cI], coordinates[cI + 1], coordinates[cI + 2]));

    for (const JsonReader& segment : body.objects("BodySegments", "BodySegment")) result.mSegments.push_back({ segment.get<std::string>("BodySegment"), readStyle(segment, true) });

    for (const JsonReader& wing : body.objects("BodyWings", "BodyWing")) result.mWings.push_back({ wing.list<std::string>("BodySegments"), readStyle(wing, false) });

    if (body.has("BoundaryRegions"))
    {
        for (const JsonReader& data : body.children("BoundaryRegions"))
        {
            RegionData region;
            region.mBoundary = data.get<std::string>("Boundary");
            region.mVisible = data.get<bool>("Visible");
            region.mColor = data.floats<4>("Color");
            result.mRegions.push_back(region);
        }
    }

    return result;
}

RenderSettings
SerializeTools::applyVisualization(const VisualizationData& pData)
{
    BodyVisualization& visualization = BodyVisualization::get();
    visualization.update(); // creates the visual segments of new creatures
    visualization.defaultSegmentStyle() = pData.mDefaultSegmentStyle;
    visualization.defaultWingStyle() = pData.mDefaultWingStyle;
    visualization.setCrossSection(CrossSection(pData.mCrossSection));

    for (const auto& segment : pData.mSegments)
    {
        VisualBodySegment* visualSegment = visualization.visualBodySegment(segment.first);
        if (visualSegment != nullptr) visualSegment->style() = segment.second;
    }

    for (const auto& wing : pData.mWings)
    {
        std::vector<BodySegment*> wingSegments;
        for (const std::string& name : wing.first) wingSegments.push_back(BodySimulation::get().bodySegment(name));
        if (std::count(wingSegments.begin(), wingSegments.end(), nullptr) > 0) continue;

        VisualBodyWing* visualWing = visualization.addWing(wingSegments);
        if (visualWing != nullptr) visualWing->style() = wing.second;
    }

    for (const RegionData& region : pData.mRegions)
    {
        VisualBoundary* boundary = visualization.visualBoundary(region.mBoundary);
        if (boundary == nullptr) continue;
        boundary->setRegionVisible(region.mVisible);
        boundary->setRegionColor(region.mColor);
    }

    return pData.mSettings;
}
