/** \file dab_pl_scene_pole_dance.cpp
*/

#include "dab_pl_scene_pole_dance.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_skeleton_attachment.h"

using namespace dab;
using namespace dab::pl;

namespace
{

// from the control patch of this scene ("Scene16_PoleDance_control")
const char* const sJoints[][2] = {
    { "LeftElbow", "LeftHand" },
    { "LeftKnee", "RightShoulder" },
    { "Neck", "Head" },
    { "LeftShoulder", "RightShoulder" },
    { "RightKnee", "LeftHip" },
    { "RightElbow", "RightHand" },
    { "RightHip", "LeftElbow" },
    { "RightElbow", "LeftElbow" } };

struct PoleState
{
    const char* mName;
    const char* mFileName;
};

// The files of the original scene are lost. These are poles from a similar evolution.
const PoleState sStates[] = {
    { "still", nullptr },
    { "swinging", "Generation1_Phenotype7_Handpicked.json" },
    { "lively", "Generation0_Phenotype9_Handpicked.json" },
    { "trembling", "Generation100_Phenotype7.json" },
    { "lashing", "Generation64_Phenotype16.json" } };

std::string settingsName(int pState) { return "settings" + std::to_string(pState); }

} // namespace

std::string PoleDanceScene::stateName(int pState) const { return sStates[pState].mName; }

void
PoleDanceScene::applyState(int pFromState, int pToState, float pMix) const
{
    for (int index = 0; index < poleCount(); ++index)
    {
        const std::string creature = "creature" + std::to_string(index);
        if (BodySimulation::get().bodySegment(segmentName(index, 0)) == nullptr) continue; // can be removed with OSC commands

        if (pMix >= 1.0f) CreatureSettingsManager::get().apply(settingsName(pToState), creature);
        else CreatureSettingsManager::get().apply(settingsName(pFromState), settingsName(pToState), creature, pMix);
    }
}

const char* PoleDanceScene::startJoint(int pPoleIndex) { return sJoints[pPoleIndex][0]; }
const char* PoleDanceScene::endJoint(int pPoleIndex) { return sJoints[pPoleIndex][1]; }

void
PoleDanceScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    // the same values as in the original file "poleDanceSim.json"
    tools.restoreSimulation(pDataFolder + "/simulations/ultrastiffNoSwim.json");

    // creatures are not assigned to them, but this can be done with OSC commands
    addTrackBoundaries(true);
    for (int index = 0; index < 10; ++index) simulation.boundary(trackBoundaryName(index))->setRepulsionActive(true);
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setCollisionActive(true);
    simulation.addBoundary(stage);
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setCollisionActive(true);
        simulation.addBoundary(boundary);
    }

    for (int index = 0; index < poleCount(); ++index)
    {
        tools.restoreCreature(pDataFolder + "/creatures/poles/pole.json", "creature" + std::to_string(index), Vectorf<3>(-0.25f, 0.55f, 0.0f), Vectorf<3>::UnitY(), 1.0f);

        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
            if (segment == nullptr || segment->springs().empty()) throw SerializeException("the pole dance needs a pole with three segments");

            segment->setSpringDirStiffness(-1, 1.0f);
            segment->setSpringLengthStiffness(-1, 1.0f);
            segment->setSpringDamping(-1, 0.1f);
            segment->setPointMass(-1, 0.06f);
            for (DirSpring* spring : segment->springs()) spring->setRestDir(Vectorf<3>::UnitX());

            // Only the middle segment has a length of its own. In the original software, it began at 0, and its
            // length was controlled with a slider (up to 0.1).
            setMaxMotorLength(*segment, segmentIndex == 1 ? 0.03f : 0.001f);
        }

        // the first segment connects the joints, and the middle one continues in the same direction
        const std::string first = segmentName(index, 0);
        const std::string name = "skelAttachment";
        const unsigned int lastPoint = static_cast<unsigned int>(simulation.bodySegment(first)->springs().size());
        new SkeletonAttachment(name + std::to_string(3 * index), first, 0, 0, startJoint(index));
        new SkeletonAttachment(name + std::to_string(3 * index + 1), first, lastPoint, 0, endJoint(index));
        new SkeletonAttachment(name + std::to_string(3 * index + 2), segmentName(index, 1), 0, 0, startJoint(index), endJoint(index), 0.0f);
    }

    CreatureSettingsManager& settings = CreatureSettingsManager::get();
    settings.storeCreature(settingsName(0), "creature0");
    for (int state = 1; state < stateCount(); ++state) settings.store(settingsName(state), pDataFolder + "/creatures/poles/" + sStates[state].mFileName);
}
