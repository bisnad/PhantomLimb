/** \file dab_pl_scene_rain.cpp
*/

#include "dab_pl_scene_rain.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <random>

using namespace dab;
using namespace dab::pl;

namespace
{

/// Turns a creature around its root.
void
rotate(int pCreatureIndex, float pAngle)
{
    BodySimulation& simulation = BodySimulation::get();
    const Eigen::Matrix3f rotation = Eigen::AngleAxisf(pAngle, Vectorf<3>::UnitZ()).toRotationMatrix();
    const std::string prefix = "creature" + std::to_string(pCreatureIndex) + "_";
    const Vectorf<3> root = simulation.bodySegment(Scene::segmentName(pCreatureIndex, 0))->massPoint(0)->position();
    for (BodySegment* segment : simulation.bodySegments())
    {
        if (segment->name().compare(0, prefix.size(), prefix) != 0) continue;

        for (DirSpring* spring : segment->springs()) // each point except the root is the end of one spring
        {
            MassPoint* point = spring->massPoint2();
            point->setPosition(root + rotation * (point->position() - root));
            point->setVelocity(Vectorf<3>::Zero());
        }
    }
}

} // namespace

void
RainScene::buildScene()
{
    restoreCreatures(1);
    for (const BodySegment* segment : BodySimulation::get().bodySegments()) straighten(*segment); // the springs in the file are much longer

    // each one gets its own direction
    std::mt19937 generator(mSettings.creatures()[0].mRandomSeed);
    generator.discard(2 * creatureCount()); // other numbers than those of the positions
    std::uniform_real_distribution<float> angle(0.0f, 6.2831853f);
    for (int index = 0; index < creatureCount(); ++index) rotate(index, angle(generator));
    SpringSimulation::get().update();
}
