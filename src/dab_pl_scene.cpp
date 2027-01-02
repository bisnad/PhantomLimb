/** \file dab_pl_scene.cpp
*/

#include "dab_pl_scene.h"
#include "dab_pl_scene_hair.h"
#include "dab_pl_scene_hand.h"
#include "dab_pl_scene_humanoid.h"
#include "dab_pl_scene_pole_dance.h"
#include "dab_pl_scene_strings.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"

using namespace dab;
using namespace dab::pl;

namespace
{

const int sSkeletonCount = 4;
const int sTrackBoundaryCount = 10;

} // namespace

void
Scene::build(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    const int missingSkeletons = sSkeletonCount - static_cast<int>(simulation.skeletons().size());
    if (missingSkeletons > 0) simulation.addSkeletons(missingSkeletons);

    buildScene(pDataFolder);
}

std::string
Scene::segmentName(int pCreatureIndex, int pSegmentIndex)
{
    return "creature" + std::to_string(pCreatureIndex) + "_segment" + std::to_string(pSegmentIndex);
}

std::vector<std::unique_ptr<Scene>>
Scene::all()
{
    std::vector<std::unique_ptr<Scene>> scenes;
    scenes.push_back(std::make_unique<StringsScene>());
    scenes.push_back(std::make_unique<HairScene>());
    scenes.push_back(std::make_unique<PoleDanceScene>());
    scenes.push_back(std::make_unique<HandScene>());
    scenes.push_back(std::make_unique<HumanoidScene>());

    return scenes;
}

Boundary
Scene::stageBoundary(const std::string& pName, float pMinX, float pMaxX)
{
    Boundary boundary(pName, { Vectorf<2>(pMinX, 0.0f), Vectorf<2>(pMaxX, 0.0f), Vectorf<2>(pMaxX, height()), Vectorf<2>(pMinX, height()) });
    boundary.setDepth(0.0f, 1.0f);
    boundary.setCollisionActive(false);

    return boundary;
}

void
Scene::setMaxMotorLength(BodySegment& pSegment, float pMaxLength)
{
    for (MotorNeuron* motor : pSegment.motorNeurons())
    {
        LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
        if (lengthMotor != nullptr) lengthMotor->setMaxLength(pMaxLength);
    }
}

void
Scene::addTrackBoundaries(bool pObstacles)
{
    for (int index = 0; index < sTrackBoundaryCount; ++index)
    {
        Boundary boundary(trackBoundaryName(index), std::vector<Vectorf<2>>(4, Vectorf<2>(0.0f, 0.0f)));
        boundary.setActive(false);
        boundary.setOuterBoundary(!pObstacles);
        boundary.setRepulsionDistance(0.02f);
        boundary.setRepulsionAmount(0.1f);
        BodySimulation::get().addBoundary(boundary);
    }
}
