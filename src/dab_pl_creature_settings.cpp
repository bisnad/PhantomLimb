/** \file dab_pl_creature_settings.cpp
*/

#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_angle_spring.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_touch_sensor.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

/// Whether a segment has a motor of this type for a spring that fulfills the condition.
template<typename Motor, typename Condition>
bool controls(const BodySegment& pSegment, const DirSpring* pSpring, Condition pCondition)
{
    for (const MotorNeuron* motor : pSegment.motorNeurons())
    {
        const Motor* typed = motor->spring() == pSpring ? dynamic_cast<const Motor*>(motor) : nullptr;
        if (typed != nullptr && typed->neuron() != nullptr && typed->effectScale() > 0.0f && pCondition(*typed)) return true;
    }

    return false;
}

bool isSkeletonName(const std::string& pName) { return pName.compare(0, 8, "Skeleton") == 0; }

/// The name of a part of the creature.
std::string fullName(const std::string& pCreatureName, const std::string& pName)
{
    return pCreatureName.empty() || isSkeletonName(pName) ? pName : pCreatureName + "_" + pName;
}

void removePrefix(std::string& pName, const std::string& pPrefix)
{
    if (pName.compare(0, pPrefix.size(), pPrefix) == 0) pName.erase(0, pPrefix.size());
}

template<typename Value>
Value mix(const Value& pFrom, const Value& pTo, float pMix) { return pFrom * (1.0f - pMix) + pTo * pMix; }

int mixInteger(int pFrom, int pTo, float pMix) { return static_cast<int>(std::lround(mix<float>(static_cast<float>(pFrom), static_cast<float>(pTo), pMix))); }

/// Changes the first settings. Both need the same structure, otherwise only the parts at the same place are mixed.
void mixData(CreatureData& pData, const CreatureData& pTo, float pMix)
{
    const auto value = [pMix](auto& pFrom, const auto& pTarget) { pFrom = mix(pFrom, pTarget, pMix); };

    std::map<std::string, const NeuronData*> neurons;
    for (const NeuronData& neuron : pTo.mNeurons) neurons[neuron.mName] = &neuron;
    for (NeuronData& neuron : pData.mNeurons)
    {
        const auto other = neurons.find(neuron.mName);
        if (other == neurons.end()) continue;
        const NeuronData& to = *other->second;
        value(neuron.mActivity, to.mActivity);
        value(neuron.mMinActivity, to.mMinActivity);
        value(neuron.mMaxActivity, to.mMaxActivity);
        value(neuron.mGain, to.mGain);
        value(neuron.mDecay, to.mDecay);
        value(neuron.mFireThreshold, to.mFireThreshold);
        value(neuron.mFireDecay, to.mFireDecay);
        neuron.mRefractoryPeriod = mixInteger(neuron.mRefractoryPeriod, to.mRefractoryPeriod, pMix);
    }

    std::map<std::pair<std::string, std::string>, const ConnectionData*> connections;
    for (const ConnectionData& connection : pTo.mConnections) connections[{ connection.mNeuron1, connection.mNeuron2 }] = &connection;
    for (ConnectionData& connection : pData.mConnections)
    {
        const auto other = connections.find({ connection.mNeuron1, connection.mNeuron2 });
        if (other == connections.end()) continue;
        value(connection.mScale, other->second->mScale);
        connection.mDelay = mixInteger(connection.mDelay, other->second->mDelay, pMix);
    }

    const auto actuators = [&](std::vector<ActuatorData>& pActuators, const std::vector<ActuatorData>& pOthers)
    {
        std::map<std::string, const ActuatorData*> others;
        for (const ActuatorData& actuator : pOthers) others[actuator.mName] = &actuator;
        for (ActuatorData& actuator : pActuators)
        {
            const auto other = others.find(actuator.mName);
            if (other == others.end() || other->second->mType != actuator.mType) continue;
            const ActuatorData& to = *other->second;
            value(actuator.mMinActivity, to.mMinActivity);
            value(actuator.mMaxActivity, to.mMaxActivity);
            value(actuator.mMinLength, to.mMinLength);
            value(actuator.mMaxLength, to.mMaxLength);
            value(actuator.mMinTouch, to.mMinTouch);
            value(actuator.mMaxTouch, to.mMaxTouch);
            actuator.mMinDirection = mix<Vectorf<3>>(actuator.mMinDirection, to.mMinDirection, pMix);
            actuator.mMaxDirection = mix<Vectorf<3>>(actuator.mMaxDirection, to.mMaxDirection, pMix);
            actuator.mMinAngles = mix<Vectorf<3>>(actuator.mMinAngles, to.mMinAngles, pMix);
            actuator.mMaxAngles = mix<Vectorf<3>>(actuator.mMaxAngles, to.mMaxAngles, pMix);
        }
    };
    actuators(pData.mMotors, pTo.mMotors);
    actuators(pData.mSensors, pTo.mSensors);

    std::map<std::string, const SegmentData*> segments;
    for (const SegmentData& segment : pTo.mSegments) segments[segment.mName] = &segment;
    std::set<int> mixedPoints; // neighbors share a point
    for (const SegmentData& segment : pData.mSegments)
    {
        const auto other = segments.find(segment.mName);
        if (other == segments.end()) continue;

        for (size_t sI = 0; sI < std::min(segment.mSprings.size(), other->second->mSprings.size()); ++sI)
        {
            SpringData& spring = pData.mSprings[segment.mSprings[sI]];
            const SpringData& to = pTo.mSprings[other->second->mSprings[sI]];
            value(spring.mRestLength, to.mRestLength);
            spring.mRestDirection = mix<Vectorf<3>>(spring.mRestDirection, to.mRestDirection, pMix);
            value(spring.mStiffness, to.mStiffness);
            value(spring.mDirStiffness, to.mDirStiffness);
            value(spring.mDamping, to.mDamping);
            value(spring.mTwistStiffness, to.mTwistStiffness);
            value(spring.mRestTwist, to.mRestTwist);
            spring.mTwistKnown = spring.mTwistKnown && to.mTwistKnown;
            if (mixedPoints.insert(spring.mMassPoint1).second) value(pData.mMassPoints[spring.mMassPoint1].mMass, pTo.mMassPoints[to.mMassPoint1].mMass);
            if (mixedPoints.insert(spring.mMassPoint2).second) value(pData.mMassPoints[spring.mMassPoint2].mMass, pTo.mMassPoints[to.mMassPoint2].mMass);
        }
    }
}

void applyData(const CreatureData& pData, const std::string& pCreatureName, bool pActivities = true)
{
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();
    BodySimulation& bodySimulation = BodySimulation::get();

    for (const NeuronData& data : pData.mNeurons)
    {
        Neuron* neuron = isSkeletonName(data.mName) ? nullptr : neuralSimulation.neuron(fullName(pCreatureName, data.mName));
        if (neuron == nullptr) continue;

        neuron->setMinActivity(data.mMinActivity);
        neuron->setMaxActivity(data.mMaxActivity);
        if (pActivities) neuron->setActivity(data.mActivity);
        neuron->setGain(data.mGain);
        neuron->setDecay(data.mDecay);
        neuron->setFireThreshold(data.mFireThreshold);
        neuron->setFireDecay(data.mFireDecay);
        neuron->setRefractoryPeriod(data.mRefractoryPeriod);
    }

    for (const ConnectionData& data : pData.mConnections)
    {
        NeuralConnection* connection = neuralSimulation.connection(fullName(pCreatureName, data.mNeuron1), fullName(pCreatureName, data.mNeuron2));
        if (connection == nullptr) continue;

        connection->setScale(data.mScale);
        connection->setDelay(data.mDelay);
    }

    for (const ActuatorData& data : pData.mMotors)
    {
        MotorNeuron* motor = bodySimulation.motorNeuron(fullName(pCreatureName, data.mName));
        if (motor == nullptr) continue;

        motor->setMinNeuralActivity(data.mMinActivity);
        motor->setMaxNeuralActivity(data.mMaxActivity);
        if (DirMotor* dirMotor = dynamic_cast<DirMotor*>(motor))
        {
            if (data.mType != ActuatorData::Type::Direction) continue;
            dirMotor->setMinDirection(data.mMinDirection);
            dirMotor->setMaxDirection(data.mMaxDirection);
        }
        else if (AngleMotor* angleMotor = dynamic_cast<AngleMotor*>(motor))
        {
            if (data.mType != ActuatorData::Type::Angle) continue;
            angleMotor->setMinAngles(data.mMinAngles);
            angleMotor->setMaxAngles(data.mMaxAngles);
        }
        else if (LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor))
        {
            if (data.mType != ActuatorData::Type::Length) continue;
            lengthMotor->setMinLength(data.mMinLength);
            lengthMotor->setMaxLength(data.mMaxLength);
        }
    }

    for (const ActuatorData& data : pData.mSensors)
    {
        SensorNeuron* sensor = isSkeletonName(data.mName) ? nullptr : bodySimulation.sensorNeuron(fullName(pCreatureName, data.mName));
        if (sensor == nullptr) continue;

        if (DirSensor* dirSensor = dynamic_cast<DirSensor*>(sensor))
        {
            if (data.mType != ActuatorData::Type::Direction) continue;
            dirSensor->setMinDirection(data.mMinDirection);
            dirSensor->setMaxDirection(data.mMaxDirection);
        }
        else if (AngleSensor* angleSensor = dynamic_cast<AngleSensor*>(sensor))
        {
            if (data.mType != ActuatorData::Type::Angle) continue;
            angleSensor->setMinAngles(data.mMinAngles);
            angleSensor->setMaxAngles(data.mMaxAngles);
        }
        else if (LengthSensor* lengthSensor = dynamic_cast<LengthSensor*>(sensor))
        {
            if (data.mType != ActuatorData::Type::Length) continue;
            lengthSensor->setMinLength(data.mMinLength);
            lengthSensor->setMaxLength(data.mMaxLength);
        }
        else if (TouchSensor* touchSensor = dynamic_cast<TouchSensor*>(sensor))
        {
            if (data.mType != ActuatorData::Type::Touch) continue;
            touchSensor->setMinTouch(data.mMinTouch);
            touchSensor->setMaxTouch(data.mMaxTouch);
        }
    }

    const auto setMass = [](MassPoint* pPoint, float pMass) { if (pPoint->mass() > 0.0f) pPoint->setMass(pMass); };
    for (const SegmentData& segmentData : pData.mSegments)
    {
        BodySegment* segment = bodySimulation.bodySegment(fullName(pCreatureName, segmentData.mName));
        if (segment == nullptr) continue;

        for (size_t sI = 0; sI < std::min(segmentData.mSprings.size(), segment->springs().size()); ++sI)
        {
            const SpringData& data = pData.mSprings[segmentData.mSprings[sI]];
            DirSpring* spring = segment->springs()[sI];
            // motors change these values in each step. Otherwise, springs would become shorter while settings are mixed
            if (!controls<LengthMotor>(*segment, spring, [](const LengthMotor& pMotor) { return pMotor.minLength() != pMotor.maxLength(); })) spring->setRestLength(data.mRestLength);
            const bool directed = controls<DirMotor>(*segment, spring, [&data](const DirMotor& pMotor)
            {
                for (int d = 0; d < 3; ++d)
                {
                    if (pMotor.minDirection()[d] == pMotor.maxDirection()[d] && std::abs(data.mRestDirection[d]) > 1e-6f) return false; // the motor ignores this axis
                }
                return true;
            });
            if (!directed && data.mRestDirection.norm() > 1e-6f) spring->setRestDir(data.mRestDirection); // opposite directions can cancel each other out
            spring->setStiffness(data.mStiffness);
            spring->setDirStiffness(data.mDirStiffness);
            spring->setDamping(data.mDamping);
            AngleSpring* angleSpring = dynamic_cast<AngleSpring*>(spring);
            if (angleSpring != nullptr && data.mType == SpringType::Angled && data.mTwistKnown)
            {
                angleSpring->setTwistStiffness(data.mTwistStiffness);
                angleSpring->setRestTwist(data.mRestTwist);
            }
            setMass(spring->massPoint1(), pData.mMassPoints[data.mMassPoint1].mMass);
            setMass(spring->massPoint2(), pData.mMassPoints[data.mMassPoint2].mMass);
        }
    }
}

/// The name of one of its segments.
std::string findSegment(const std::string& pCreatureName)
{
    const std::string prefix = pCreatureName + "_";
    const auto& segments = BodySimulation::get().bodySegments();
    const auto segment = std::find_if(segments.begin(), segments.end(), [&prefix](const BodySegment* pSegment) { return pSegment->name().compare(0, prefix.size(), prefix) == 0; });
    if (segment == segments.end()) throw SerializeException("there is no creature '" + pCreatureName + "'");

    return (*segment)->name();
}

void removePrefixes(CreatureData& pData, const std::string& pPrefix)
{
    for (NeuronData& neuron : pData.mNeurons) removePrefix(neuron.mName, pPrefix);
    for (ConnectionData& connection : pData.mConnections)
    {
        removePrefix(connection.mNeuron1, pPrefix);
        removePrefix(connection.mNeuron2, pPrefix);
    }
    for (ActuatorData& motor : pData.mMotors) removePrefix(motor.mName, pPrefix);
    for (ActuatorData& sensor : pData.mSensors) removePrefix(sensor.mName, pPrefix);
    for (SegmentData& segment : pData.mSegments) removePrefix(segment.mName, pPrefix);
}

/// The name of the creature and "_", if all names of segments contain it.
std::string commonPrefix(const CreatureData& pData)
{
    if (pData.mSegments.size() < 2) return ""; // it could also be a part of the name

    std::string prefix = pData.mSegments[0].mName;
    for (const SegmentData& segment : pData.mSegments)
    {
        size_t length = 0;
        while (length < std::min(prefix.size(), segment.mName.size()) && prefix[length] == segment.mName[length]) ++length;
        prefix.resize(length);
    }

    return prefix.substr(0, prefix.rfind('_') + 1); // empty if there is none
}

/// The values of a creature in the simulation. Names don't contain the name of the creature.
CreatureData readCreature(const std::string& pCreatureName)
{
    const std::string prefix = pCreatureName + "_";
    CreatureData data = SerializeTools::get().gatherCreature(findSegment(pCreatureName));
    removePrefixes(data, prefix);

    return data;
}

} // namespace

void
CreatureSettingsManager::store(const std::string& pSettingsName, const std::string& pFileName)
{
    CreatureData data = SerializeFormat::readCreature(SerializeTools::load(pFileName));
    removePrefixes(data, commonPrefix(data));
    mSettings[pSettingsName] = data;
}

void
CreatureSettingsManager::storeCreature(const std::string& pSettingsName, const std::string& pCreatureName)
{
    mSettings[pSettingsName] = readCreature(pCreatureName);
}

const CreatureData&
CreatureSettingsManager::settings(const std::string& pName) const
{
    const auto entry = mSettings.find(pName);
    if (entry == mSettings.end()) throw SerializeException("there are no creature settings '" + pName + "'");

    return entry->second;
}

void
CreatureSettingsManager::apply(const std::string& pSettingsName, const std::string& pCreatureName, float pMix) const
{
    const CreatureData& target = settings(pSettingsName);
    findSegment(pCreatureName); // makes sure that it exists
    if (pMix <= 0.0f) return;
    if (pMix >= 1.0f)
    {
        applyData(target, pCreatureName);
        return;
    }

    CreatureData data = readCreature(pCreatureName);
    mixData(data, target, pMix);
    applyData(data, pCreatureName);
}

void
CreatureSettingsManager::apply(const std::string& pSettingsName1, const std::string& pSettingsName2, const std::string& pCreatureName, float pMix) const
{
    CreatureData data = settings(pSettingsName1);
    mixData(data, settings(pSettingsName2), std::min(1.0f, std::max(0.0f, pMix)));
    findSegment(pCreatureName);
    applyData(data, pCreatureName);
}

void
CreatureSettingsManager::fade(const CreatureData& pFrom, const CreatureData& pTo, float pMix)
{
    const float mixFactor = std::min(1.0f, std::max(0.0f, pMix));
    CreatureData data = pFrom;
    mixData(data, pTo, mixFactor);
    applyData(data, "", false);

    // neurons that only keep their value, for example because a command has set it
    std::set<std::string> busyNeurons;
    for (const ConnectionData& connection : pTo.mConnections) busyNeurons.insert(connection.mNeuron2);
    for (const ActuatorData& sensor : pTo.mSensors) busyNeurons.insert(sensor.mNeuron);
    for (const NeuronData& target : pTo.mNeurons)
    {
        if (target.mGain != 0.0f || target.mDecay != 0.0f || isSkeletonName(target.mName)) busyNeurons.insert(target.mName);
    }
    for (const NeuronData& neuron : data.mNeurons)
    {
        Neuron* current = busyNeurons.count(neuron.mName) > 0 ? nullptr : NeuralSimulation::get().neuron(neuron.mName);
        if (current != nullptr) current->setActivity(neuron.mActivity);
    }
}
