/** \file dab_pl_scene_strings.cpp
*/

#include "dab_pl_scene_strings.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

std::vector<SceneSettings::SpecialKey>
StringsScene::specialKeys() const
{
    return { { "PullDown" } };
}

void
StringsScene::buildScene()
{
    restoreCreatures(3);

    BodySimulation& simulation = BodySimulation::get();
    for (BodySegment* segment : simulation.bodySegments())
    {
        // the length depends on the state
        for (MotorNeuron* motor : segment->motorNeurons())
        {
            if (dynamic_cast<LengthMotor*>(motor) != nullptr) motor->setEffectScale(0.0f);
        }
    }

    // both ends are fixed, and the lower one is pulled down
    for (int index = 0; index < creatureCount(); ++index)
    {
        simulation.bodySegment(segmentName(index, 0))->massPoint(0)->setMass(0.0f);
        MassPoint* end = simulation.bodySegment(segmentName(index, 2))->springs().back()->massPoint2();
        end->setMass(0.0f);
        end->setPosition(end->position() + Vectorf<3>(0.0f, mSettings.number("PullDown"), 0.0f));
    }
    SpringSimulation::get().update(); // with the new positions
}
