/** \file dab_pl_scene_monster.cpp
*/

#include "dab_pl_scene_monster.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

struct MonsterState
{
    const char* mName;
    float mFadeTime;
    float mWidth; ///< of the lines
    float mLength; ///< maximum for the motors
    float mStepSize;
};

// The first three are from the control patch ("Scene24_Monster_control_new", states 8 to 10 in "Scene24_Monster_visual.xml").
// The widths have the same proportions as there. The available creatures are only stable up to a step size of 0.045. The
// original used 0.0555, and had buttons for values around it, which are replaced by the state "wild".
const MonsterState sStates[] = {
    { "monster", 1.0f, 1.0f, 0.2f, 0.04f },
    { "thicker", 10.0f, 2.6f, 0.2f, 0.04f },
    { "very thick", 10.0f, 4.4f, 0.2f, 0.04f },
    { "wild", 5.0f, 4.4f, 0.2f, 0.05f },
    { "small", 5.0f, 0.5f, 0.1f, 0.04f } };

const std::string sCreature = "creature0";

} // namespace

int MonsterScene::stateCount() const { return static_cast<int>(sizeof(sStates) / sizeof(sStates[0])); }
std::string MonsterScene::stateName(int pState) const { return sStates[pState].mName; }
float MonsterScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }
float MonsterScene::widthScale(int pState) const { return sStates[pState].mWidth; }

void
MonsterScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const MonsterState& from = sStates[pFromState];
    const MonsterState& to = sStates[pToState];

    simulation.setSpringSimStepSize(from.mStepSize + (to.mStepSize - from.mStepSize) * pMix);
    const float length = from.mLength + (to.mLength - from.mLength) * pMix;
    for (BodySegment* segment : simulation.bodySegments()) setMaxMotorLength(*segment, length);
}

void
MonsterScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();
    SpringSimulation& springs = SpringSimulation::get();

    tools.restoreSimulation(pDataFolder + "/simulations/softSim2.json");
    simulation.setSpringSimStepCount(5);
    springs.setDamping(1.0f);
    springs.setPropulsionScale(1.0f);
    springs.setViscosityScale(0.6f);

    addTrackBoundaries(true);

    // only the first one is switched on. It pushes the creature back to the middle
    const float distances[] = { 0.28f, 0.2f, 0.0f };
    const float amounts[] = { 0.029f, 0.2f, 0.0001f };
    for (int index = 0; index < 3; ++index)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(index), index == 2 ? 1.0f : 0.0f, index == 1 ? 1.0f : width());
        boundary.setActive(index == 0);
        boundary.setCollisionActive(index == 0);
        boundary.setRepulsionActive(true);
        boundary.setRepulsionDistance(distances[index]);
        boundary.setRepulsionAmount(amounts[index]);
        simulation.addBoundary(boundary);
    }

    tools.restoreCreature(pDataFolder + "/creatures/monsters/Generation2_Phenotype5_Handpicked.json", sCreature, Vectorf<3>(0.55f, 0.55f, 0.0f), Vectorf<3>::UnitX(), 1.0f);
    BodySegment* root = simulation.bodySegment(segmentName(0, 0));
    if (root == nullptr) throw SerializeException("the monster has no segment0");
    for (BodySegment* segment : simulation.bodySegments())
    {
        // the springs in the middle only keep their lengths
        segment->setSpringDamping(-1, 0.3f);
        segment->setSpringLengthStiffness(-1, segment == root ? 0.12f : 0.362f);
        segment->setSpringDirStiffness(-1, segment == root ? 0.0f : 0.4718f);
        simulation.addBoundaryAssignment(segment->name(), "boundary0");
    }

    applyState(0, 0, 1.0f);
}
