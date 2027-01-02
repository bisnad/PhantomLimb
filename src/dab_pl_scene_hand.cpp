/** \file dab_pl_scene_hand.cpp
*/

#include "dab_pl_scene_hand.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

namespace
{

// "settings0" to "settings4". The evolved files of the original scene are lost. These are hands from a similar evolution.
const char* const sSettingsFiles[] = {
    "hand_base_soft.json",
    "Generation1_Phenotype28.json",
    "Generation4_Phenotype15.json",
    "Generation6_Phenotype29.json",
    "Generation1_Phenotype29_Handpicked.json" };

struct HandState
{
    const char* mName;
    float mFadeTime;
    const char* mSettings;
    bool mStiff; ///< stiff springs of a fixed length, instead of the ones in the settings
    bool mAttached; ///< to the hand of the dancer
    bool mFrontOnly; ///< stays in the front half
    float mStepCount;
    float mDamping;
    float mPropulsion;
};

// from the control patch of this scene ("Scene3_Hand_control"), where a slider faded to the states 2 and 3
const HandState sStates[] = {
    { "swimming", 1.0f, "settings3", false, false, true, 60.0f, 0.0445f, 0.257f },
    { "attached", 3.0f, "settings3", false, true, true, 2.0f, 0.0445f, 0.257f },
    { "stiff hand", 2.0f, "settings0", true, true, true, 70.0f, 0.0145f, 0.0f },
    { "soft hand", 0.05f, "settings0", true, true, false, 5.0f, 0.0145f, 0.0f } };

const std::string sCreature = "creature0";

std::string attachmentName(int pFinger) { return "skelAttachment" + std::to_string(pFinger); }

} // namespace

std::string HandScene::stateName(int pState) const { return sStates[pState].mName; }
float HandScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }

void
HandScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    if (simulation.bodySegment(segmentName(0, 0)) == nullptr) return; // can be removed with OSC commands
    const HandState& from = sStates[pFromState];
    const HandState& to = sStates[pToState];
    const bool finished = pMix >= 1.0f;

    // if the creature attaches itself, it slows down in the first half of the fade
    const bool attaches = to.mAttached && !from.mAttached;
    const float mix = attaches ? std::min(1.0f, 2.0f * pMix) : pMix;
    const auto value = [mix](float pFrom, float pTo) { return pFrom + (pTo - pFrom) * mix; };
    simulation.setSpringSimStepCount(std::max(1, static_cast<int>(std::lround(value(from.mStepCount, to.mStepCount)))));
    SpringSimulation::get().setDamping(value(from.mDamping, to.mDamping));
    SpringSimulation::get().setPropulsionScale(value(from.mPropulsion, to.mPropulsion));

    if (finished)
    {
        CreatureSettingsManager::get().apply(to.mSettings, sCreature);
        for (int segmentIndex = 0; segmentIndex <= fingerCount() && to.mStiff; ++segmentIndex)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(0, segmentIndex));
            if (segment == nullptr) continue;
            segment->setSpringLengthStiffness(-1, 1.0f);
            segment->setSpringDirStiffness(-1, 1.0f);
            setMaxMotorLength(*segment, 0.0787f);
        }

        for (int segmentIndex = 0; segmentIndex <= fingerCount(); ++segmentIndex)
        {
            const std::string segment = segmentName(0, segmentIndex);
            if (simulation.bodySegment(segment) == nullptr) continue;
            simulation.removeBoundaryAssignment(segment, "boundary1");
            if (to.mFrontOnly) simulation.addBoundaryAssignment(segment, "boundary1");
        }
    }

    // all fingers begin at the hand of the dancer, and continue the lower arm
    for (int finger = 1; finger <= fingerCount(); ++finger)
    {
        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(finger));
        if (!to.mAttached)
        {
            delete attachment;
            continue;
        }
        if (attaches && !finished && pMix <= 0.5f) continue;
        if (attachment == nullptr)
        {
            if (simulation.bodySegment(segmentName(0, finger)) == nullptr) continue;
            attachment = new SkeletonAttachment(attachmentName(finger), segmentName(0, finger), 0, 0, "LeftElbow", "LeftHand", 0.0f);
        }

        // gets there slowly
        const float progress = attaches && !finished ? 2.0f * pMix - 1.0f : 1.0f;
        attachment->setStiffness(progress * progress * progress);
    }
}

void
HandScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    tools.restoreSimulation(pDataFolder + "/simulations/softSim2.json");
    simulation.setSpringSimStepSize(0.06f);
    SpringSimulation::get().setViscosityScale(0.0f);

    addTrackBoundaries(false);

    // the creature is pushed away from the walls
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setCollisionActive(true);
    stage.setRepulsionActive(true);
    stage.setRepulsionDistance(0.5f);
    stage.setRepulsionAmount(0.0002f);
    simulation.addBoundary(stage);
    Boundary front = stageBoundary("boundary1", 0.0f, 1.0f);
    front.setCollisionActive(true);
    front.setRepulsionActive(true);
    front.setRepulsionDistance(0.398f);
    front.setRepulsionAmount(0.001f);
    simulation.addBoundary(front);
    Boundary back = stageBoundary("boundary2", 1.0f, 2.0f);
    back.setActive(false);
    simulation.addBoundary(back);

    const std::string folder = pDataFolder + "/creatures/hands/";
    tools.restoreCreature(folder + sSettingsFiles[0], sCreature, Vectorf<3>(0.55f, 0.55f, 0.0f), Vectorf<3>::UnitX(), 1.0f);
    for (int segmentIndex = 0; segmentIndex <= fingerCount(); ++segmentIndex)
    {
        if (simulation.bodySegment(segmentName(0, segmentIndex)) == nullptr) throw SerializeException("the hand needs seven segments");
        simulation.addBoundaryAssignment(segmentName(0, segmentIndex), "boundary0");
    }

    int index = 0;
    for (const char* file : sSettingsFiles) CreatureSettingsManager::get().store("settings" + std::to_string(index++), folder + file);

    applyState(0, 0, 1.0f);
}
