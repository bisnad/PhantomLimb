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
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"

#include <algorithm>
#include <random>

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
    mSettings.load(pDataFolder, fileName(), specialKeys());

    BodySimulation& simulation = BodySimulation::get();
    const int missingSkeletons = sSkeletonCount - static_cast<int>(simulation.skeletons().size());
    if (missingSkeletons > 0) simulation.addSkeletons(missingSkeletons);

    mSettings.build();
    buildScene();
}

std::string
Scene::fileName() const
{
    std::string result = name();
    std::replace(result.begin(), result.end(), ' ', '_');
    return result + ".json";
}

int
Scene::creatureCount() const
{
    int result = 0;
    for (const SceneSettings::Creatures& creatures : mSettings.creatures()) result += creatures.mCount;
    return result;
}

float
Scene::segmentAlpha(const std::string& pSegmentName, int pState) const
{
    const float alpha = mSettings.segmentValue(pSegmentName, SceneSettings::Segments::Alpha, pState);
    return alpha < 0.0f ? 1.0f : alpha;
}

void
Scene::applyState(int pFromState, int pToState, float pMix) const
{
    mSettings.applyState(pFromState, pToState, pMix);
    mSettings.applySegments(pFromState, pToState, pMix);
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

Vectorf<3>
Scene::creaturePosition(int pCreatureIndex) const
{
    int index = pCreatureIndex;
    for (const SceneSettings::Creatures& creatures : mSettings.creatures())
    {
        if (index < creatures.mCount)
        {
            const Vectorf<2> position = creatures.mStart + (creatures.mEnd - creatures.mStart) * index / std::max(1, creatures.mCount - 1);
            return Vectorf<3>(position.x(), position.y(), 0.0f);
        }
        index -= creatures.mCount;
    }

    return Vectorf<3>::Zero();
}

void
Scene::restoreCreatures(int pSegmentCount)
{
    BodySimulation& simulation = BodySimulation::get();
    int index = 0;
    for (const SceneSettings::Creatures& creatures : mSettings.creatures())
    {
        std::mt19937 generator(creatures.mRandomSeed); // the same places each time
        std::uniform_real_distribution<float> x(creatures.mStart.x(), creatures.mEnd.x()), y(creatures.mStart.y(), creatures.mEnd.y());
        for (int i = 0; i < creatures.mCount; ++i, ++index)
        {
            Vectorf<3> position = Vectorf<3>::Zero();
            if (creatures.mRandom)
            {
                position.x() = x(generator);
                position.y() = y(generator);
            }
            else position = creaturePosition(index);
            SerializeTools::get().restoreCreature(creatures.mFile, "creature" + std::to_string(index), position, creatures.mDirection, creatures.mScale);

            for (int segmentIndex = 0; segmentIndex < pSegmentCount; ++segmentIndex)
            {
                const BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
                if (segment == nullptr || segment->springs().empty()) throw SerializeException("the creatures of this scene need " + std::to_string(pSegmentCount) + " segments: " + creatures.mFile);
            }
        }
    }

    mSettings.applySegments(0, 0, 1.0f, true);
    for (const BodySegment* segment : simulation.bodySegments())
    {
        for (const std::string& boundary : mSettings.segmentBoundaries(segment->name())) simulation.addBoundaryAssignment(segment->name(), boundary);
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
