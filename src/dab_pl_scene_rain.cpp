/** \file dab_pl_scene_rain.cpp
*/

#include "dab_pl_scene_rain.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <random>

using namespace dab;
using namespace dab::pl;

namespace
{

struct RainState
{
    const char* mName;
    bool mPersons; ///< have an effect
    bool mWraps; ///< triangles that leave the stage come back at the other side
};

// the stages 1, 2 and 4 of the control patch. Stage 3 was the same as stage 1
const RainState sStates[] = {
    { "rain", false, true },
    { "persons", true, true },
    { "end", false, false } };

} // namespace

std::string RainScene::stateName(int pState) const { return sStates[pState].mName; }

void
RainScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const RainState& state = sStates[pMix < 1.0f ? pFromState : pToState];

    for (int index = 0; index < 2; ++index)
    {
        Boundary* boundary = simulation.boundary(trackBoundaryName(index));
        if (boundary == nullptr) continue;

        boundary->setCollisionActive(state.mPersons);
        boundary->setRepulsionActive(state.mPersons);
    }

    Boundary* stage = simulation.boundary("boundary0");
    if (stage != nullptr) stage->setWrapActive(state.mWraps);
}

void
RainScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();
    SpringSimulation& springs = SpringSimulation::get();

    // values from the presets of the control patch ("Scene5_Rain_control.xml"), which were the same in all stages
    tools.restoreSimulation(pDataFolder + "/simulations/ultrastiffSwimSim.json");
    simulation.setSpringSimStepCount(5);
    simulation.setSpringSimStepSize(0.052f);
    springs.setDamping(0.0357f);
    springs.setPropulsionScale(0.5f);
    springs.setViscosityScale(0.1014f);
    springs.setGravity(Vectorf<3>(-0.0000145f, 0.000903f, 0.0f)); // y points downwards

    addTrackBoundaries(true);
    for (int index = 0; index < 2; ++index)
    {
        simulation.boundary(trackBoundaryName(index))->setRepulsionDistance(0.0873f);
        simulation.boundary(trackBoundaryName(index))->setRepulsionAmount(0.5f);
    }

    simulation.addBoundary(stageBoundary("boundary0", 0.0f, width()));
    // they have no effect, but can be switched on with OSC commands
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setActive(false);
        simulation.addBoundary(boundary);
    }

    std::mt19937 generator(5); // the same places each time
    std::uniform_real_distribution<float> x(0.0f, width()), y(0.0f, height()), angle(0.0f, 6.2831853f);
    for (int index = 0; index < dropCount(); ++index)
    {
        const float startX = x(generator); // the order of arguments isn't defined
        const float startY = y(generator);
        tools.restoreCreature(pDataFolder + "/creatures/triangles/Generation14_Phenotype4.json", "creature" + std::to_string(index), Vectorf<3>(startX, startY, 0.0f), Vectorf<3>::UnitX(), 1.5f);
    }

    for (BodySegment* segment : simulation.bodySegments())
    {
        for (MotorNeuron* motor : segment->motorNeurons())
        {
            LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
            if (lengthMotor == nullptr) continue;

            lengthMotor->setMinLength(0.0f);
            lengthMotor->setMaxLength(0.0531f);
        }
        segment->setSpringLengthStiffness(-1, 0.563f);
        straighten(*segment); // the springs in the file are much longer
    }

    // each triangle gets its own direction
    for (int index = 0; index < dropCount(); ++index)
    {
        const Eigen::Matrix3f rotation = Eigen::AngleAxisf(angle(generator), Vectorf<3>::UnitZ()).toRotationMatrix();
        const std::string prefix = "creature" + std::to_string(index) + "_";
        const Vectorf<3> root = simulation.bodySegment(segmentName(index, 0))->massPoint(0)->position();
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
    springs.update();
    for (const char* boundary : { "boundary0", "trackBoundary0", "trackBoundary1" }) simulation.addBoundaryAssignment(boundary);

    applyState(0, 0, 1.0f);
}
