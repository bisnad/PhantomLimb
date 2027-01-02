/** \file dab_pl_scene_hair.cpp
*/

#include "dab_pl_scene_hair.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <random>

using namespace dab;
using namespace dab::pl;

void
HairScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    SerializeTools& tools = SerializeTools::get();

    // The values are from the control patch of this scene ("Scene13_Hair_control"), which replaced the ones of the lost file
    // "hairSim.json". Gravity points upwards.
    tools.restoreSimulation(pDataFolder + "/simulations/ultrastiffNoSwim.json");
    simulation.setSpringSimStepSize(0.05f);
    simulation.setSpringSimStepCount(3);
    springs.setGravity(Vectorf<3>(0.0f, -0.00093f, 0.0f));
    springs.setDamping(0.071f);
    springs.setViscosityScale(0.0f);
    springs.setPropulsionScale(0.0f);

    addTrackBoundaries(true);
    for (int index = 0; index < 10; ++index)
    {
        Boundary* boundary = simulation.boundary(trackBoundaryName(index));
        boundary->setRepulsionActive(true);
        boundary->setRepulsionDistance(0.01f);
        boundary->setRepulsionAmount(0.0055f);
    }

    // the hair stays on the stage
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setCollisionActive(true);
    simulation.addBoundary(stage);
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setActive(false);
        simulation.addBoundary(boundary);
    }

    std::mt19937 generator(13); // the same hair each time
    std::uniform_real_distribution<float> bend(-0.2f, 0.2f);

    for (int index = 0; index < hairCount(); ++index)
    {
        const float x = 0.05f + 0.9f * index / (hairCount() - 1);
        tools.restoreCreature(pDataFolder + "/creatures/poles/pole.json", "creature" + std::to_string(index), Vectorf<3>(x, 0.0f, 0.0f), Vectorf<3>::UnitY(), 1.0f);

        // the middle segment is the visible hair, and the other ones are very short
        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
            if (segment == nullptr || segment->springs().empty()) throw SerializeException("the hair needs a pole with three segments");

            const bool middle = segmentIndex == 1;
            setMaxMotorLength(*segment, middle ? 0.108f : 0.001f);
            segment->setSpringLengthStiffness(-1, middle ? 0.389f : 1.0f);
            segment->setSpringDirStiffness(-1, middle ? 0.121f : 0.0f);
            segment->setSpringDamping(-1, middle ? 0.0135f : 0.1f);

            simulation.addBoundaryAssignment(segmentName(index, segmentIndex), trackBoundaryName(0));
            if (segmentIndex > 0) simulation.addBoundaryAssignment(segmentName(index, segmentIndex), "boundary0");
        }

        for (DirSpring* spring : simulation.bodySegment(segmentName(index, 1))->springs())
        {
            spring->setRestDir(Vectorf<3>(1.0f, bend(generator), 0.0f));
        }

        // fixed below the floor
        MassPoint* root = simulation.bodySegment(segmentName(index, 0))->massPoint(0);
        root->setMass(0.0f);
        root->setPosition(root->position() + Vectorf<3>(0.0f, 2.0f, 0.0f));
    }
}
