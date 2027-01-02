/** \file dab_pl_scene_strings.cpp
*/

#include "dab_pl_scene_strings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

void
StringsScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    // The original file "hairSim.json" is lost. An older version of this scene used this one.
    tools.restoreSimulation(pDataFolder + "/ultrastiffNoSwim.json");
    SpringSimulation::get().setGravity(Vectorf<3>::Zero());

    addTrackBoundaries(true);

    // they have no effect, but can be switched on with OSC commands
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setActive(false);
    stage.setWrapActive(true);
    stage.setRepulsionAmount(0.0001f);
    simulation.addBoundary(stage);
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setRepulsionDistance(0.02f);
        simulation.addBoundary(boundary);
    }

    const int count = 2 * stringCount();
    for (int index = 0; index < count; ++index)
    {
        const int half = index / stringCount();
        const float x = half + 0.05f + 0.9f * (index % stringCount()) / (stringCount() - 1);
        tools.restoreCreature(pDataFolder + "/pole.json", "creature" + std::to_string(index), Vectorf<3>(x, 0.0f, 0.0f), Vectorf<3>::UnitY(), 1.0f);

        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
            if (segment == nullptr || segment->springs().empty()) throw SerializeException("the strings need a pole with three segments");

            // the strings keep their length, and only bend by themselves
            for (MotorNeuron* motor : segment->motorNeurons())
            {
                if (dynamic_cast<LengthMotor*>(motor) != nullptr) motor->setEffectScale(0.0f);
            }
            for (DirSpring* spring : segment->springs()) spring->setRestLength(0.066f);
        }

        // both ends are fixed, and the lower one is pulled down
        simulation.bodySegment(segmentName(index, 0))->massPoint(0)->setMass(0.0f);
        const BodySegment* last = simulation.bodySegment(segmentName(index, 2));
        MassPoint* end = last->springs().back()->massPoint2();
        end->setMass(0.0f);
        end->setPosition(end->position() + Vectorf<3>(0.0f, 2.0f, 0.0f));

        simulation.addBoundaryAssignment(segmentName(index, 1), trackBoundaryName(5 * half));
    }
}
