/** \file dab_pl_scene_hair.cpp
*/

#include "dab_pl_scene_hair.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <random>

using namespace dab;
using namespace dab::pl;

std::vector<SceneSettings::SpecialKey>
HairScene::specialKeys() const
{
    return { { "Bend" }, { "RandomSeed" }, { "MoveDown" } };
}

void
HairScene::buildScene()
{
    restoreCreatures(3);

    std::mt19937 generator(static_cast<unsigned int>(mSettings.number("RandomSeed"))); // the same hair each time
    std::uniform_real_distribution<float> bend(-mSettings.number("Bend"), mSettings.number("Bend"));
    for (int index = 0; index < creatureCount(); ++index)
    {
        // the middle segment is the visible hair, and the other ones are very short
        for (DirSpring* spring : BodySimulation::get().bodySegment(segmentName(index, 1))->springs())
        {
            spring->setRestDir(Vectorf<3>(1.0f, bend(generator), 0.0f));
        }

        // fixed below the floor
        MassPoint* root = BodySimulation::get().bodySegment(segmentName(index, 0))->massPoint(0);
        root->setMass(0.0f);
        root->setPosition(root->position() + Vectorf<3>(0.0f, mSettings.number("MoveDown"), 0.0f));
    }
    SpringSimulation::get().update(); // with the new positions
}
