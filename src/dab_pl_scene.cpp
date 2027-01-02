/** \file dab_pl_scene.cpp
*/

#include "dab_pl_scene.h"
#include "dab_pl_scene_flock_forks.h"
#include "dab_pl_scene_flock_poles.h"
#include "dab_pl_scene_hair.h"
#include "dab_pl_scene_hand.h"
#include "dab_pl_scene_humanoid.h"
#include "dab_pl_scene_jelly.h"
#include "dab_pl_scene_letters.h"
#include "dab_pl_scene_monster.h"
#include "dab_pl_scene_pole_dance.h"
#include "dab_pl_scene_rain.h"
#include "dab_pl_scene_small_strings.h"
#include "dab_pl_scene_strings.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"

using namespace dab;
using namespace dab::pl;

namespace
{

const int sSkeletonCount = 4;
const int sTrackBoundaryCount = 10;

} // namespace

void
Scene::build(const std::string& pDataFolder)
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
    scenes.push_back(std::make_unique<JellyScene>());
    scenes.push_back(std::make_unique<SmallStringsScene>());
    scenes.push_back(std::make_unique<FlockPolesScene>());
    scenes.push_back(std::make_unique<FlockForksScene>());
    scenes.push_back(std::make_unique<RainScene>());
    scenes.push_back(std::make_unique<LettersScene>());
    scenes.push_back(std::make_unique<MonsterScene>());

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
Scene::straighten(const BodySegment& pSegment, float pMaxRestLength)
{
    for (MotorNeuron* motor : pSegment.motorNeurons()) motor->update(); // springs can still have older directions and lengths
    for (DirSpring* spring : pSegment.springs())
    {
        if (spring->restLength() > pMaxRestLength) continue;

        spring->update(); // the direction depends on the spring before
        spring->massPoint2()->setPosition(spring->massPoint1()->position() + spring->worldRestDir() * spring->restLength());
        spring->massPoint2()->setVelocity(spring->massPoint1()->velocity());
        spring->update();
    }
}

std::vector<Boundary>
Scene::trackBoundaries(bool pObstacles)
{
    std::vector<Boundary> boundaries;
    for (int index = 0; index < sTrackBoundaryCount; ++index)
    {
        Boundary boundary(trackBoundaryName(index), std::vector<Vectorf<2>>(4, Vectorf<2>(0.0f, 0.0f)));
        boundary.setActive(false);
        boundary.setOuterBoundary(!pObstacles);
        boundary.setRepulsionDistance(0.02f);
        boundary.setRepulsionAmount(0.1f);
        boundaries.push_back(boundary);
    }

    return boundaries;
}

void
Scene::addTrackBoundaries(bool pObstacles)
{
    for (const Boundary& boundary : trackBoundaries(pObstacles)) BodySimulation::get().addBoundary(boundary);
}
