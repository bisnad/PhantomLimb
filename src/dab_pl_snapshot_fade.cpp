/** \file dab_pl_snapshot_fade.cpp
*/

#include "dab_pl_snapshot_fade.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_motor_neuron.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_sensor_neuron.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <set>

using namespace dab;
using namespace dab::pl;

namespace
{

float mix(float pFrom, float pTo, float pMix) { return pFrom + (pTo - pFrom) * pMix; }

int mixInteger(int pFrom, int pTo, float pMix) { return static_cast<int>(std::lround(mix(static_cast<float>(pFrom), static_cast<float>(pTo), pMix))); }

template<int Dim>
Vectorf<Dim> mix(const Vectorf<Dim>& pFrom, const Vectorf<Dim>& pTo, float pMix) { return pFrom + (pTo - pFrom) * pMix; }

template<size_t Size>
std::array<float, Size> mix(const std::array<float, Size>& pFrom, const std::array<float, Size>& pTo, float pMix)
{
    std::array<float, Size> result;
    for (size_t i = 0; i < Size; ++i) result[i] = mix(pFrom[i], pTo[i], pMix);
    return result;
}

/// On at the end, off at the beginning.
bool mixSwitch(bool pFrom, bool pTo, float pMix) { return pTo && (pFrom || pMix >= 1.0f); }

VisualStyle mix(const VisualStyle& pFrom, const VisualStyle& pTo, float pMix)
{
    VisualStyle result;
    result.mColor = mix(pFrom.mColor, pTo.mColor, pMix);
    result.mTextureOffset = mix<2>(pFrom.mTextureOffset, pTo.mTextureOffset, pMix);
    result.mTextureScale = mix<2>(pFrom.mTextureScale, pTo.mTextureScale, pMix);
    result.mTextureColorScale = mix(pFrom.mTextureColorScale, pTo.mTextureColorScale, pMix);
    result.mTextureAlphaScale = mix(pFrom.mTextureAlphaScale, pTo.mTextureAlphaScale, pMix);
    result.mWidthScale = mix(pFrom.mWidthScale, pTo.mWidthScale, pMix);
    result.mTwistStripeScale = mix(pFrom.mTwistStripeScale, pTo.mTwistStripeScale, pMix);
    return result;
}

VisualStyle invisible(VisualStyle pStyle)
{
    pStyle.mColor[3] = 0.0f;
    return pStyle;
}

bool isSkeletonName(const std::string& pName) { return pName.compare(0, 8, "Skeleton") == 0; }

/// A tracker changes it all the time.
bool isOutline(const std::string& pName) { return pName.compare(0, 13, "trackBoundary") == 0; }

/// nullptr if there is none.
template<typename Type>
const Type* find(const std::vector<Type>& pList, const std::string& pName)
{
    const auto entry = std::find_if(pList.begin(), pList.end(), [&](const Type& pData) { return pData.mName == pName; });
    return entry == pList.end() ? nullptr : &*entry;
}

const Boundary* find(const std::vector<Boundary>& pList, const std::string& pName)
{
    const auto entry = std::find_if(pList.begin(), pList.end(), [&](const Boundary& pBoundary) { return pBoundary.name() == pName; });
    return entry == pList.end() ? nullptr : &*entry;
}

/// The mass points of a segment, from the root to the tip.
std::vector<int> points(const CreatureData& pData, const SegmentData& pSegment)
{
    std::vector<int> result;
    for (int spring : pSegment.mSprings)
    {
        if (result.empty()) result.push_back(pData.mSprings[spring].mMassPoint1);
        result.push_back(pData.mSprings[spring].mMassPoint2);
    }
    return result;
}

/// The mass points that are moved by an attachment, in its order.
std::vector<int> points(const CreatureData& pData, const SkeletonAttachmentData& pAttachment)
{
    const SegmentData* segment = find(pData.mSegments, pAttachment.mSegment);
    if (segment == nullptr) return {};
    if (pAttachment.mMassPoint >= 0)
    {
        const std::vector<int> all = points(pData, *segment);
        return pAttachment.mMassPoint < static_cast<int>(all.size()) ? std::vector<int>{ all[pAttachment.mMassPoint] } : std::vector<int>();
    }
    if (pAttachment.mSpring < 0 || pAttachment.mSpring >= static_cast<int>(segment->mSprings.size())) return {};

    const SpringData& spring = pData.mSprings[segment->mSprings[pAttachment.mSpring]];
    if (pAttachment.mMirrored) return { spring.mMassPoint2, spring.mMassPoint1 };
    return { spring.mMassPoint1, spring.mMassPoint2 };
}

/// Attached points have another mass for the time of the attachment. This sets the real one.
void restoreMasses(SimulationData& pData)
{
    for (const SkeletonAttachmentData& attachment : pData.mSkeletonAttachments)
    {
        const std::vector<int> attached = points(pData.mCreatures, attachment);
        for (size_t i = 0; i < std::min(attached.size(), attachment.mMasses.size()); ++i) pData.mCreatures.mMassPoints[attached[i]].mMass = attachment.mMasses[i];
    }
}

/// The parts of all creatures and how they are connected, but not their values.
std::vector<std::string> structure(const CreatureData& pData)
{
    std::vector<std::string> result;
    for (const SegmentData& segment : pData.mSegments)
    {
        std::string text = "segment " + segment.mName + " ";
        for (int spring : segment.mSprings) text += pData.mSprings[spring].mType == SpringType::Angled ? "a" : "d";
        if (segment.mPreviousSegment >= 0) text += " " + pData.mSegments[segment.mPreviousSegment].mName + " " + std::to_string(segment.mAttachmentIndex);
        result.push_back(text);
    }
    for (const NeuronData& neuron : pData.mNeurons)
    {
        if (!isSkeletonName(neuron.mName)) result.push_back("neuron " + neuron.mName);
    }
    for (const ConnectionData& connection : pData.mConnections) result.push_back("connection " + connection.mNeuron1 + " " + connection.mNeuron2);
    const auto actuators = [&](const std::string& pKind, const std::vector<ActuatorData>& pActuators)
    {
        for (const ActuatorData& actuator : pActuators)
        {
            result.push_back(pKind + actuator.mName + " " + actuator.mNeuron + " " + actuator.mSegment + " " + std::to_string(actuator.mSpring) + " " + std::to_string(static_cast<int>(actuator.mType)));
        }
    };
    actuators("motor ", pData.mMotors);
    actuators("sensor ", pData.mSensors);
    std::sort(result.begin(), result.end()); // the order has no meaning

    return result;
}

bool same(const SkeletonAttachmentData& pData1, const SkeletonAttachmentData& pData2)
{
    return pData1.mName == pData2.mName && pData1.mSegment == pData2.mSegment && pData1.mMassPoint == pData2.mMassPoint && pData1.mSpring == pData2.mSpring
        && pData1.mSkeleton == pData2.mSkeleton && pData1.mJoint1 == pData2.mJoint1 && pData1.mJoint2 == pData2.mJoint2 && pData1.mMirrored == pData2.mMirrored;
}

bool same(const SkeletonAttachmentData& pData, const SkeletonAttachment& pAttachment)
{
    SkeletonAttachmentData data;
    data.mName = pAttachment.name();
    data.mSegment = pAttachment.segment() == nullptr ? "" : pAttachment.segment()->name();
    data.mMassPoint = pAttachment.massPointIndex();
    data.mSpring = pAttachment.springIndex();
    data.mSkeleton = static_cast<int>(pAttachment.skeletonIndex());
    data.mJoint1 = pAttachment.joint1();
    data.mJoint2 = pAttachment.joint2();
    data.mMirrored = pAttachment.mirrored();
    return same(pData, data);
}

bool same(const AttractionData& pData1, const AttractionData& pData2)
{
    return pData1.mName == pData2.mName && pData1.mSegment == pData2.mSegment && pData1.mMassPoint == pData2.mMassPoint;
}

bool same(const AttractionData& pData, const PointAttraction& pAttraction)
{
    AttractionData data;
    data.mName = pAttraction.name();
    data.mSegment = pAttraction.segment() == nullptr ? "" : pAttraction.segment()->name();
    data.mMassPoint = pAttraction.massPointIndex();
    return same(pData, data);
}

/// Deletes the objects that don't belong to any of the data, and returns the data that have no object yet.
template<typename Object, typename Data>
std::vector<Data> removeOthers(const std::vector<Object*> pObjects, const std::vector<Data>& pData)
{
    std::vector<Data> missing = pData;
    for (Object* object : pObjects)
    {
        const auto entry = std::find_if(missing.begin(), missing.end(), [&](const Data& pEntry) { return same(pEntry, *object); });
        if (entry == missing.end()) delete object;
        else missing.erase(entry);
    }
    return missing;
}

template<typename Data>
const Data* findSame(const std::vector<Data>& pList, const Data& pData)
{
    const auto entry = std::find_if(pList.begin(), pList.end(), [&](const Data& pEntry) { return same(pEntry, pData); });
    return entry == pList.end() ? nullptr : &*entry;
}

} // namespace

SnapshotFade::SnapshotFade(const RenderSettings& pSettings, const SceneSnapshot& pTarget)
: mFrom(SceneSnapshot::gather(pSettings))
, mTo(pTarget)
{
    restoreMasses(mFrom.mSimulation);
    restoreMasses(mTo.mSimulation);

    prepareSimulation();
    if (structure(mFrom.mSimulation.mCreatures) != structure(mTo.mSimulation.mCreatures)) rebuildCreatures();
    prepareAttachments();
    preparePoints();
    prepareLook();
}

RenderSettings
SnapshotFade::update(float pMix)
{
    const float mixFactor = std::max(0.0f, std::min(pMix, 1.0f));
    updateSimulation(mixFactor);
    updateBoundaries(mixFactor);
    updateCreatures(mixFactor);
    return updateLook(mixFactor);
}

void
SnapshotFade::prepareSimulation()
{
    BodySimulation& simulation = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    const SimulationData& target = mTo.mSimulation;

    springs.setMedium(target.mPhysicalMedium ? Medium::Physical : Medium::Original);
    if (target.mSpace != SimulationData::Space::Unknown && target.mSpace != mFrom.mSimulation.mSpace) springs.setSpace(target.mSpace == SimulationData::Space::Planar ? SimulationSpace::Planar : SimulationSpace::Spatial);
    SerializeTools::applySegmentDefaults(target.mSegmentDefaults);

    const int missingSkeletons = target.mSkeletonCount - static_cast<int>(simulation.skeletons().size());
    if (missingSkeletons > 0) simulation.addSkeletons(missingSkeletons);

    for (const Boundary& boundary : mFrom.mSimulation.mBoundaries)
    {
        if (find(target.mBoundaries, boundary.name()) == nullptr) simulation.removeBoundary(boundary.name());
    }
    for (Boundary boundary : target.mBoundaries)
    {
        if (find(mFrom.mSimulation.mBoundaries, boundary.name()) != nullptr) continue;
        boundary.setActive(false); // until the end
        simulation.addBoundary(boundary);
    }
}

void
SnapshotFade::rebuildCreatures()
{
    BodySimulation& simulation = BodySimulation::get();
    const CreatureData& old = mFrom.mSimulation.mCreatures;
    const CreatureData& target = mTo.mSimulation.mCreatures;
    CreatureData creatures = target;

    std::vector<bool> placed(creatures.mSegments.size(), false);
    std::set<int> knownPoints;
    for (size_t index = 0; index < creatures.mSegments.size(); ++index)
    {
        const SegmentData& segment = creatures.mSegments[index];
        const SegmentData* oldSegment = find(old.mSegments, segment.mName);
        if (oldSegment == nullptr || oldSegment->mSprings.size() != segment.mSprings.size()) continue;

        const std::vector<int> oldPoints = points(old, *oldSegment), newPoints = points(creatures, segment);
        for (size_t i = 0; i < newPoints.size(); ++i)
        {
            creatures.mMassPoints[newPoints[i]].mPosition = old.mMassPoints[oldPoints[i]].mPosition;
            creatures.mMassPoints[newPoints[i]].mVelocity = old.mMassPoints[oldPoints[i]].mVelocity;
            knownPoints.insert(newPoints[i]);
        }
        for (size_t i = 0; i < segment.mSprings.size(); ++i)
        {
            creatures.mSprings[segment.mSprings[i]].mNormal = old.mSprings[oldSegment->mSprings[i]].mNormal;
            creatures.mSprings[segment.mSprings[i]].mRollSpeed = old.mSprings[oldSegment->mSprings[i]].mRollSpeed;
        }
        placed[index] = true;
    }

    // new segments move along with the one they are attached to
    const std::function<void(size_t)> place = [&](size_t pIndex)
    {
        if (placed[pIndex]) return;
        placed[pIndex] = true;
        const SegmentData& segment = creatures.mSegments[pIndex];
        if (segment.mPreviousSegment >= 0) place(segment.mPreviousSegment);

        const std::vector<int> segmentPoints = points(creatures, segment);
        if (segmentPoints.empty()) return;
        const Vectorf<3> offset = creatures.mMassPoints[segmentPoints[0]].mPosition - target.mMassPoints[segmentPoints[0]].mPosition;
        for (size_t i = 1; i < segmentPoints.size(); ++i)
        {
            if (knownPoints.insert(segmentPoints[i]).second) creatures.mMassPoints[segmentPoints[i]].mPosition += offset;
        }
    };
    for (size_t index = 0; index < creatures.mSegments.size(); ++index) place(index);

    for (NeuronData& neuron : creatures.mNeurons) // the rhythm goes on
    {
        const NeuronData* oldNeuron = find(old.mNeurons, neuron.mName);
        if (oldNeuron == nullptr) continue;
        neuron.mActivity = oldNeuron->mActivity;
        neuron.mNextActivity = oldNeuron->mNextActivity;
        neuron.mCurrentRefractoryPeriod = oldNeuron->mCurrentRefractoryPeriod;
    }

    simulation.removeMotorNeurons();
    simulation.removeSensorNeurons();
    simulation.removeBodySegments();
    const std::vector<Neuron*> neurons = NeuralSimulation::get().neurons();
    for (Neuron* neuron : neurons)
    {
        if (!isSkeletonName(neuron->name())) delete neuron; // the others belong to the skeletons
    }
    BodyVisualization::get().update(); // before new segments can have the same address
    SerializeTools::create(creatures, false);
}

void
SnapshotFade::prepareAttachments()
{
    BodySimulation& simulation = BodySimulation::get();
    const SimulationData& target = mTo.mSimulation;

    for (const SegmentData& segment : target.mCreatures.mSegments)
    {
        if (simulation.bodySegment(segment.mName) == nullptr) continue;
        std::vector<std::string> current;
        for (const Boundary* boundary : simulation.segmentBoundaries(segment.mName)) current.insert(current.begin(), boundary->name());
        if (current == segment.mBoundaries) continue;

        for (const std::string& name : current) simulation.removeBoundaryAssignment(segment.mName, name);
        for (auto name = segment.mBoundaries.rbegin(); name != segment.mBoundaries.rend(); ++name) simulation.addBoundaryAssignment(segment.mName, *name);
    }

    std::vector<SkeletonAttachmentData> attachments = removeOthers(simulation.skeletonAttachments(), target.mSkeletonAttachments);
    for (SkeletonAttachmentData& attachment : attachments)
    {
        attachment.mMassesKnown = true; // the points have their real mass
        attachment.mMasses.clear();
        attachment.mStiffness = 0.0f;
    }
    SerializeTools::createAttachments(attachments);

    for (const AttractionData& attraction : removeOthers(simulation.pointAttractions(), target.mAttractions))
    {
        new PointAttraction(attraction.mName, attraction.mSegment, attraction.mMassPoint, attraction.mPosition, 0.0f);
    }
}

void
SnapshotFade::preparePoints()
{
    CreatureData& old = mFrom.mSimulation.mCreatures;
    const CreatureData& target = mTo.mSimulation.mCreatures;

    std::set<int> attachedPoints;
    for (const SkeletonAttachmentData& attachment : mTo.mSimulation.mSkeletonAttachments)
    {
        for (int point : points(target, attachment)) attachedPoints.insert(point);
    }

    for (const SegmentData& data : target.mSegments)
    {
        BodySegment* segment = BodySimulation::get().bodySegment(data.mName);
        if (segment == nullptr) continue;

        const SegmentData* oldData = find(old.mSegments, data.mName);
        if (oldData != nullptr && oldData->mRootFixed != data.mRootFixed) segment->fixRoot(data.mRootFixed);
        if (oldData != nullptr && oldData->mTipFixed != data.mTipFixed) segment->fixTip(data.mTipFixed);
        // for springs that are added later
        segment->setSpringType(data.mSpringType);
        segment->setSpringLength(data.mSpringLength);
        segment->setPointMass(data.mPointMass);
        segment->setSpringLengthStiffness(data.mSpringLengthStiffness);
        segment->setSpringDirStiffness(data.mSpringDirStiffness);
        segment->setSpringTwistStiffness(data.mSpringTwistStiffness);
        segment->setSpringDamping(data.mSpringDamping);
        segment->setWidth(data.mWidth);

        const std::vector<int> newPoints = points(target, data);
        const std::vector<int> oldPoints = oldData != nullptr ? points(old, *oldData) : std::vector<int>();
        for (size_t i = 0; i < newPoints.size(); ++i)
        {
            MassPoint* point = segment->massPoint(static_cast<unsigned int>(i));
            if (point == nullptr) continue;
            MassPointData* oldPoint = oldPoints.size() == newPoints.size() ? &old.mMassPoints[oldPoints[i]] : nullptr;
            const MassPointData& newPoint = target.mMassPoints[newPoints[i]];

            // Very small masses would make the simulation unstable. So points become free or fixed at the beginning.
            if (newPoint.mMass == 0.0f && attachedPoints.count(newPoints[i]) == 0)
            {
                mFixedPoints.push_back({ data.mName, static_cast<unsigned int>(i), point->position(), newPoint.mPosition });
                point->setMass(0.0f);
                if (oldPoint != nullptr) oldPoint->mMass = 0.0f;
            }
            else if (oldPoint != nullptr && oldPoint->mMass == 0.0f)
            {
                point->setMass(newPoint.mMass);
                oldPoint->mMass = newPoint.mMass;
            }
        }
    }
}

void
SnapshotFade::prepareLook()
{
    BodyVisualization& visualization = BodyVisualization::get();
    const VisualizationData& target = mTo.mVisualization;

    visualization.update();
    visualization.defaultSegmentStyle() = target.mDefaultSegmentStyle;
    visualization.defaultWingStyle() = target.mDefaultWingStyle;
    visualization.setCrossSection(CrossSection(target.mCrossSection));

    const auto segments = [](const std::vector<std::string>& pNames)
    {
        std::vector<BodySegment*> result;
        for (const std::string& name : pNames) result.push_back(BodySimulation::get().bodySegment(name));
        return result;
    };
    std::vector<std::vector<std::string>> oldWings;
    for (const auto& wing : visualization.visualBodyWings()) oldWings.push_back(wing->segmentNames());
    for (const std::vector<std::string>& names : oldWings)
    {
        if (std::none_of(target.mWings.begin(), target.mWings.end(), [&](const auto& pWing) { return pWing.first == names; })) visualization.removeWing(segments(names));
    }
    for (const auto& wing : target.mWings)
    {
        const std::vector<BodySegment*> wingSegments = segments(wing.first);
        if (std::count(wingSegments.begin(), wingSegments.end(), nullptr) == 0) visualization.addWing(wingSegments); // if there is none yet
    }
}

void
SnapshotFade::updateSimulation(float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    const SimulationData& from = mFrom.mSimulation;
    const SimulationData& to = mTo.mSimulation;

    simulation.setSpringSimStepSize(mix(from.mStepSize, to.mStepSize, pMix));
    simulation.setSpringSimStepCount(mixInteger(from.mStepCount, to.mStepCount, pMix));
    springs.setGravity(mix<3>(from.mGravity, to.mGravity, pMix));
    springs.setDamping(mix(from.mDamping, to.mDamping, pMix));
    springs.setViscosityScale(mix(from.mViscosityScale, to.mViscosityScale, pMix));
    springs.setPropulsionScale(mix(from.mPropulsionScale, to.mPropulsionScale, pMix));
    springs.setDrag(mix(from.mDrag, to.mDrag, pMix));
    springs.setDragRatio(mix(from.mDragRatio, to.mDragRatio, pMix));

    Ground& ground = springs.ground();
    ground.setActive(mixSwitch(from.mGround.active(), to.mGround.active(), pMix));
    ground.setHeight(mix(from.mGround.height(), to.mGround.height(), pMix));
    ground.setNormal(mix<3>(from.mGround.normal(), to.mGround.normal(), pMix));
    ground.setFriction(mix(from.mGround.friction(), to.mGround.friction(), pMix));
}

void
SnapshotFade::updateBoundaries(float pMix) const
{
    for (const Boundary& to : mTo.mSimulation.mBoundaries)
    {
        Boundary* boundary = BodySimulation::get().boundary(to.name());
        if (boundary == nullptr) continue; // removed with an OSC command
        const Boundary* from = find(mFrom.mSimulation.mBoundaries, to.name());
        if (from == nullptr)
        {
            if (pMix >= 1.0f) boundary->setActive(to.active()); // has all other values already
            continue;
        }

        boundary->setOuterBoundary(mixSwitch(from->outerBoundary(), to.outerBoundary(), pMix));
        boundary->setCollisionActive(mixSwitch(from->collisionActive(), to.collisionActive(), pMix));
        boundary->setRepulsionActive(mixSwitch(from->repulsionActive(), to.repulsionActive(), pMix));
        boundary->setWrapActive(mixSwitch(from->wrapActive(), to.wrapActive(), pMix));
        boundary->setRepulsionDistance(mix(from->repulsionDistance(), to.repulsionDistance(), pMix));
        boundary->setRepulsionAmount(mix(from->repulsionAmount(), to.repulsionAmount(), pMix));
        boundary->setFriction(mix(from->friction(), to.friction(), pMix));
        boundary->setDepth(mix(from->minDepth(), to.minDepth(), pMix), mix(from->maxDepth(), to.maxDepth(), pMix));
        if (isOutline(to.name())) continue;

        boundary->setActive(mixSwitch(from->active(), to.active(), pMix));
        if (from->vertices() == to.vertices()) continue;
        if (from->vertices().size() == to.vertices().size())
        {
            std::vector<Vectorf<2>> vertices;
            for (size_t i = 0; i < to.vertices().size(); ++i) vertices.push_back(mix<2>(from->vertices()[i], to.vertices()[i], pMix));
            boundary->setVertices(vertices);
        }
        else if (pMix >= 1.0f) boundary->setVertices(to.vertices());
    }
}

void
SnapshotFade::updateCreatures(float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const CreatureData& from = mFrom.mSimulation.mCreatures;
    const CreatureData& to = mTo.mSimulation.mCreatures;
    CreatureSettingsManager::fade(from, to, pMix);

    const auto effectScales = [](const std::vector<ActuatorData>& pFrom, const std::vector<ActuatorData>& pTo, const auto& pSet)
    {
        std::map<std::string, float> scales;
        for (const ActuatorData& actuator : pFrom) scales[actuator.mName] = actuator.mEffectScale;
        for (const ActuatorData& actuator : pTo)
        {
            const auto scale = scales.find(actuator.mName);
            if (scale != scales.end() && scale->second != actuator.mEffectScale) pSet(actuator.mName, scale->second, actuator.mEffectScale);
        }
    };
    effectScales(from.mMotors, to.mMotors, [&](const std::string& pName, float pFrom, float pTo)
    {
        if (MotorNeuron* motor = simulation.motorNeuron(pName)) motor->setEffectScale(mix(pFrom, pTo, pMix));
    });
    effectScales(from.mSensors, to.mSensors, [&](const std::string& pName, float pFrom, float pTo)
    {
        if (SensorNeuron* sensor = simulation.sensorNeuron(pName)) sensor->setEffectScale(mix(pFrom, pTo, pMix));
    });

    std::map<std::string, const SegmentData*> oldSegments;
    for (const SegmentData& segment : from.mSegments) oldSegments[segment.mName] = &segment;
    for (const SegmentData& segment : to.mSegments)
    {
        const auto oldSegment = oldSegments.find(segment.mName);
        if (oldSegment == oldSegments.end() || oldSegment->second->mWidthProfile == segment.mWidthProfile || oldSegment->second->mWidthProfile.size() != segment.mWidthProfile.size()) continue;
        std::vector<float> widths;
        for (size_t i = 0; i < segment.mWidthProfile.size(); ++i) widths.push_back(mix(oldSegment->second->mWidthProfile[i], segment.mWidthProfile[i], pMix));
        if (BodySegment* current = simulation.bodySegment(segment.mName)) current->setWidthProfile(widths);
    }

    for (const FixedPoint& fixedPoint : mFixedPoints)
    {
        BodySegment* segment = simulation.bodySegment(fixedPoint.mSegment);
        MassPoint* point = segment != nullptr ? segment->massPoint(fixedPoint.mIndex) : nullptr;
        if (point == nullptr || fixedPoint.mStart == fixedPoint.mEnd) continue;
        point->setPosition(mix<3>(fixedPoint.mStart, fixedPoint.mEnd, pMix));
        point->setVelocity(Vectorf<3>::Zero());
    }

    for (const SkeletonAttachmentData& data : mTo.mSimulation.mSkeletonAttachments)
    {
        SkeletonAttachment* attachment = simulation.skeletonAttachment(data.mName);
        if (attachment == nullptr) continue;
        const SkeletonAttachmentData* old = findSame(mFrom.mSimulation.mSkeletonAttachments, data);
        attachment->setOffset(mix(old != nullptr ? old->mOffset : data.mOffset, data.mOffset, pMix));
        attachment->setStiffness(old != nullptr ? mix(old->mStiffness, data.mStiffness, pMix) : data.mStiffness * pMix * pMix * pMix); // gets there slowly
    }
    for (const AttractionData& data : mTo.mSimulation.mAttractions)
    {
        PointAttraction* attraction = simulation.pointAttraction(data.mName);
        if (attraction == nullptr) continue;
        const AttractionData* old = findSame(mFrom.mSimulation.mAttractions, data);
        attraction->setPosition(mix<3>(old != nullptr ? old->mPosition : data.mPosition, data.mPosition, pMix));
        attraction->setForce(mix(old != nullptr ? old->mForce : 0.0f, data.mForce, pMix));
    }
}

RenderSettings
SnapshotFade::updateLook(float pMix) const
{
    BodyVisualization& visualization = BodyVisualization::get();
    const VisualizationData& from = mFrom.mVisualization;
    const VisualizationData& to = mTo.mVisualization;

    std::map<std::string, const VisualStyle*> oldSegments;
    for (const auto& segment : from.mSegments) oldSegments[segment.first] = &segment.second;
    std::map<std::string, const VisualStyle*> newSegments;
    for (const auto& segment : to.mSegments) newSegments[segment.first] = &segment.second;
    for (const auto& segment : visualization.visualBodySegments())
    {
        const auto style = newSegments.find(segment->name());
        if (style == newSegments.end()) continue;
        const auto old = oldSegments.find(segment->name());
        segment->style() = mix(old != oldSegments.end() ? *old->second : invisible(*style->second), *style->second, pMix);
    }
    for (const auto& wing : to.mWings)
    {
        VisualBodyWing* visualWing = visualization.visualBodyWing(wing.first);
        if (visualWing == nullptr) continue;
        const auto old = std::find_if(from.mWings.begin(), from.mWings.end(), [&](const auto& pWing) { return pWing.first == wing.first; });
        visualWing->style() = mix(old != from.mWings.end() ? old->second : invisible(wing.second), wing.second, pMix);
    }
    for (const RegionData& region : to.mRegions)
    {
        VisualBoundary* boundary = visualization.visualBoundary(region.mBoundary);
        if (boundary == nullptr) continue;
        RegionData old = region;
        old.mVisible = false;
        for (const RegionData& candidate : from.mRegions)
        {
            if (candidate.mBoundary == region.mBoundary) old = candidate;
        }

        std::array<float, 4> start = old.mVisible ? old.mColor : region.mColor, end = region.mVisible ? region.mColor : start;
        if (!old.mVisible) start[3] = 0.0f;
        if (!region.mVisible) end[3] = 0.0f;
        boundary->setRegionVisible(region.mVisible || (old.mVisible && pMix < 1.0f));
        boundary->setRegionColor(pMix < 1.0f ? mix(start, end, pMix) : region.mColor);
    }

    // images and switches change at once
    RenderSettings result = to.mSettings;
    const auto fade = [pMix](float& pValue, float pFrom) { pValue = mix(pFrom, pValue, pMix); };
    const RenderSettings& old = from.mSettings;
    fade(result.mSegmentLineWidth, old.mSegmentLineWidth);
    fade(result.mWingLineWidth, old.mWingLineWidth);
    result.mBackground = mix(old.mBackground, to.mSettings.mBackground, pMix);

    fade(result.mGlow.mSurfaceScale, old.mGlow.mSurfaceScale);
    fade(result.mGlow.mLongWireScale, old.mGlow.mLongWireScale);
    fade(result.mGlow.mTransWireScale, old.mGlow.mTransWireScale);
    fade(result.mGlow.mLineWidthScale, old.mGlow.mLineWidthScale);
    fade(result.mGlow.mBlurSurfaceScale, old.mGlow.mBlurSurfaceScale);
    fade(result.mGlow.mBlurLongWireScale, old.mGlow.mBlurLongWireScale);
    fade(result.mGlow.mBlurTransWireScale, old.mGlow.mBlurTransWireScale);
    fade(result.mGlow.mBlurLineWidthScale, old.mGlow.mBlurLineWidthScale);
    fade(result.mGlow.mFinalScale, old.mGlow.mFinalScale);
    result.mGlow.mBlurRadius = mixInteger(old.mGlow.mBlurRadius, to.mSettings.mGlow.mBlurRadius, pMix);
    result.mGlow.mBlurPasses = mixInteger(old.mGlow.mBlurPasses, to.mSettings.mGlow.mBlurPasses, pMix);

    fade(result.mFocus.mDistance, old.mFocus.mDistance);
    fade(result.mFocus.mRange, old.mFocus.mRange);
    fade(result.mFocus.mFalloff, old.mFocus.mFalloff);
    fade(result.mFocus.mMaxBlur, old.mFocus.mMaxBlur);

    if (!to.mLightKnown) result.mLight = old.mLight;
    else
    {
        result.mLight.mPosition = mix<3>(old.mLight.mPosition, to.mSettings.mLight.mPosition, pMix);
        fade(result.mLight.mDiffuseScale, old.mLight.mDiffuseScale);
        fade(result.mLight.mAmbientScale, old.mLight.mAmbientScale);
        fade(result.mLight.mSpecularScale, old.mLight.mSpecularScale);
        fade(result.mLight.mSpecularPow, old.mLight.mSpecularPow);
    }

    return result;
}
