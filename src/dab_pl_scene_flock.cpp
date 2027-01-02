/** \file dab_pl_scene_flock.cpp
*/

#include "dab_pl_scene_flock.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

namespace
{

const char* const sWaitingArea = "boundary3";

/// All points of a creature. Empty if it is incomplete, because creatures can be removed with OSC commands.
std::vector<MassPoint*> creaturePoints(int pCreature, int pSegmentCount)
{
    std::vector<MassPoint*> points;
    for (int segmentIndex = 0; segmentIndex < pSegmentCount; ++segmentIndex)
    {
        BodySegment* segment = BodySimulation::get().bodySegment(Scene::segmentName(pCreature, segmentIndex));
        if (segment == nullptr) return {};

        // the first point of the other segments belongs to the previous segment
        for (unsigned int i = segmentIndex == 0 ? 0 : 1; i <= segment->springs().size(); ++i) points.push_back(segment->massPoint(i));
    }
    return points;
}

Vectorf<3> centerOf(const std::vector<MassPoint*>& pPoints)
{
    Vectorf<3> center = Vectorf<3>::Zero();
    for (const MassPoint* point : pPoints) center += point->position() / static_cast<float>(pPoints.size());
    return center;
}

} // namespace

void
FlockScene::measureWays(float pMix) const
{
    const bool begins = mWays.size() != static_cast<size_t>(creatureCount()) || pMix <= mLastMix;
    if (begins) mWays.assign(creatureCount(), Way());
    mLastMix = pMix;

    for (int index = 0; index < creatureCount(); ++index)
    {
        const std::vector<MassPoint*> points = creaturePoints(index, mSegmentCount);
        if (points.empty()) continue;

        const Vectorf<3> center = centerOf(points);
        const Vectorf<3> step = center - mWays[index].mCenter;
        // the weight is 0 at both ends, which removes the movements from side to side. Long steps are jumps to the other side of the
        // waiting area
        if (!begins && step.norm() < 0.2f) mWays[index].mSum += step * (1.0f - std::cos(6.2831853f * pMix));
        mWays[index].mCenter = center;
    }
}

void
FlockScene::aim() const
{
    const std::vector<float>& target = mSettings.numbers("Target");
    for (size_t index = 0; index < mWays.size(); ++index)
    {
        const std::vector<MassPoint*> points = creaturePoints(static_cast<int>(index), mSegmentCount);
        const Vectorf<3>& way = mWays[index].mSum;
        if (points.empty() || way.norm() < 1e-6f) continue;

        const Vectorf<3> center = centerOf(points);
        const Vectorf<3> wanted = Vectorf<3>(target[0], target[1], 0.0f) - center;
        const float angle = std::atan2(wanted.y(), wanted.x()) + mSettings.number("StartAngle") - std::atan2(way.y(), way.x());
        const Eigen::Matrix3f rotation = Eigen::AngleAxisf(angle, Vectorf<3>::UnitZ()).toRotationMatrix();
        for (MassPoint* point : points)
        {
            point->setPosition(center + rotation * (point->position() - center));
            point->setVelocity(rotation * point->velocity());
        }
    }
    mWays.clear();
    SpringSimulation::get().update();
}

void
FlockScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    mSettings.applyState(pFromState, pToState, pMix);
    mSettings.applySegments(pFromState, pToState, pMix);
    if (pMix < 1.0f)
    {
        if (pFromState == 0 && pToState == 1) measureWays(pMix);
        return;
    }
    if (simulation.boundary(sWaitingArea) == nullptr) return;
    if (pFromState == 0 && pToState == 1) aim(); // nobody sees this

    for (int index = 0; index < creatureCount(); ++index)
    {
        for (int segmentIndex = 0; segmentIndex < mSegmentCount; ++segmentIndex)
        {
            const std::string segment = segmentName(index, segmentIndex);
            if (simulation.bodySegment(segment) == nullptr) continue;

            const std::vector<Boundary*> boundaries = simulation.segmentBoundaries(segment);
            const bool waiting = std::any_of(boundaries.begin(), boundaries.end(), [](const Boundary* pBoundary) { return pBoundary->name() == sWaitingArea; });
            if (pToState == 0 && !waiting) simulation.addBoundaryAssignment(segment, sWaitingArea);
            else if (pToState == 1 && waiting) simulation.removeBoundaryAssignment(segment, sWaitingArea);
        }
    }
}

std::vector<SceneSettings::SpecialKey>
FlockScene::specialKeys() const
{
    return { { "Target", SceneSettings::SpecialKey::Type::Number, 2 }, { "StartAngle" } };
}

void
FlockScene::buildScene()
{
    BodySimulation& simulation = BodySimulation::get();
    if (simulation.boundary(sWaitingArea) == nullptr) throw SerializeException("scenes/" + fileName() + ": the flock needs a waiting area, " + sWaitingArea + " is missing");

    restoreCreatures(1);
    mWays.clear();
    mSegmentCount = 0;
    while (simulation.bodySegment(segmentName(0, mSegmentCount)) != nullptr) ++mSegmentCount;

    applyState(0, 0, 1.0f);

    // it takes a while until they really swim, and they could be released right away
    for (int step = 0; step < 330; ++step) simulation.update();
}
