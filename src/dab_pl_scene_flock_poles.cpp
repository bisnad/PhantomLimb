/** \file dab_pl_scene_flock_poles.cpp
*/

#include "dab_pl_scene_flock_poles.h"
#include "dab_pl_math_tools.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>
#include <random>

using namespace dab;
using namespace dab::pl;

namespace
{

const char* const sWaitingArea = "boundary3";

// The poles slowly turn to the left while they swim, so they begin with a direction that points to the right of their way.
const float sStartAngle = 0.4f; // y points downwards

/// Turns a creature a little around its center, until it swims towards the other end of the stage. The root is in front, so
/// the line from the last point to the root is the direction in which it swims. This line swings from side to side. Small
/// steps follow the average.
void aim(int pCreature)
{
    std::vector<MassPoint*> points;
    for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
    {
        BodySegment* segment = BodySimulation::get().bodySegment(Scene::segmentName(pCreature, segmentIndex));
        if (segment == nullptr) return; // creatures can be removed with OSC commands

        // the first point of the other segments belongs to the previous segment
        for (unsigned int i = segmentIndex == 0 ? 0 : 1; i <= segment->springs().size(); ++i) points.push_back(segment->massPoint(i));
    }

    Vectorf<3> center = Vectorf<3>::Zero();
    for (const MassPoint* point : points) center += point->position() / static_cast<float>(points.size());

    const Vectorf<3> direction = points.front()->position() - points.back()->position();
    const float wanted = sStartAngle + std::atan2(0.5f * Scene::height() - center.y(), Scene::width() - center.x());
    const float angle = 0.07f * MathTools::wrapAngle(wanted - std::atan2(direction.y(), direction.x()));
    const Eigen::Matrix3f rotation = Eigen::AngleAxisf(angle, Vectorf<3>::UnitZ()).toRotationMatrix();
    for (MassPoint* point : points)
    {
        point->setPosition(center + rotation * (point->position() - center));
        point->setVelocity(rotation * point->velocity());
    }
}

} // namespace

void
FlockPolesScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    if (pMix < 1.0f)
    {
        if (pFromState != 0 || pToState != 1) return;

        for (int index = 0; index < poleCount(); ++index) aim(index); // nobody sees this
        SpringSimulation::get().update();
        return;
    }
    if (simulation.boundary(sWaitingArea) == nullptr) return;

    for (int index = 0; index < poleCount(); ++index)
    {
        const std::string root = segmentName(index, 0);
        if (simulation.bodySegment(root) == nullptr) continue;

        const std::vector<Boundary*> boundaries = simulation.segmentBoundaries(root);
        const bool waiting = std::any_of(boundaries.begin(), boundaries.end(), [](const Boundary* pBoundary) { return pBoundary->name() == sWaitingArea; });
        if (waiting == (pToState == 0)) continue;

        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            const std::string segment = segmentName(index, segmentIndex);
            if (pToState == 0) simulation.addBoundaryAssignment(segment, sWaitingArea);
            else simulation.removeBoundaryAssignment(segment, sWaitingArea);
        }
    }
}

void
FlockPolesScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    tools.restoreSimulation(pDataFolder + "/softSim2.json");
    simulation.setSpringSimStepSize(0.0862f);
    SpringSimulation::get().setDamping(0.0065f);
    SpringSimulation::get().setPropulsionScale(0.0798f);
    SpringSimulation::get().setViscosityScale(0.1121f);

    addTrackBoundaries(true);

    // the first three have no effect, but can be switched on with OSC commands
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setActive(false);
    stage.setWrapActive(true);
    simulation.addBoundary(stage);
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setActive(false);
        boundary.setWrapActive(true);
        simulation.addBoundary(boundary);
    }
    // creatures that leave it at one side come back at the other one
    Boundary waitingArea = stageBoundary(sWaitingArea, -1.1f, -0.5f);
    waitingArea.setWrapActive(true);
    simulation.addBoundary(waitingArea);

    std::mt19937 generator(4); // the same places each time
    std::uniform_real_distribution<float> x(-1.1f, -0.5f), y(0.0f, height());
    for (int index = 0; index < poleCount(); ++index)
    {
        const float startX = x(generator); // the order of arguments isn't defined
        const float startY = y(generator);
        tools.restoreCreature(pDataFolder + "/poles/Generation64_Phenotype16.json", "creature" + std::to_string(index), Vectorf<3>(startX, startY, 0.0f), Vectorf<3>::UnitX(), 1.0f);
        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            if (simulation.bodySegment(segmentName(index, segmentIndex)) == nullptr) throw SerializeException("the flock needs poles with three segments");
            simulation.addBoundaryAssignment(segmentName(index, segmentIndex), "boundary0");
        }
    }

    applyState(0, 0, 1.0f);
}
