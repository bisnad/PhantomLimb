/** \file dab_pl_scene_hand.cpp
*/

#include "dab_pl_scene_hand.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_skeleton_attachment.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sCreature = "creature0";

std::string attachmentName(int pFinger) { return "skelAttachment" + std::to_string(pFinger); }

} // namespace

std::vector<SceneSettings::SpecialKey>
HandScene::specialKeys() const
{
    using Type = SceneSettings::SpecialKey::Type;
    return { { "Joints", Type::Text, 2 }, { "Attached", Type::Switch }, { "FrontOnly", Type::Switch } };
}

void
HandScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    if (simulation.bodySegment(segmentName(0, 0)) == nullptr) return; // can be removed with OSC commands
    const bool finished = pMix >= 1.0f;
    const bool attached = mSettings.on("Attached", pToState);

    // if the creature attaches itself, it slows down in the first half of the fade
    const bool attaches = attached && !mSettings.on("Attached", pFromState);
    mSettings.applyState(pFromState, pToState, attaches ? std::min(1.0f, 2.0f * pMix) : pMix);

    if (finished)
    {
        CreatureSettingsManager::get().apply(mSettings.states()[pToState].mCreatureSettings, sCreature);
        for (int segmentIndex = 0; segmentIndex <= fingerCount(); ++segmentIndex)
        {
            const std::string segment = segmentName(0, segmentIndex);
            if (simulation.bodySegment(segment) == nullptr) continue;
            simulation.removeBoundaryAssignment(segment, "boundary1");
            if (mSettings.on("FrontOnly", pToState)) simulation.addBoundaryAssignment(segment, "boundary1");
        }
    }
    mSettings.applySegments(pFromState, pToState, pMix, finished); // replaces a part of the settings

    // all fingers begin at the hand of the dancer, and continue the lower arm
    const std::vector<std::string>& joints = mSettings.texts("Joints", pToState);
    for (int finger = 1; finger <= fingerCount(); ++finger)
    {
        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(finger));
        if (!attached)
        {
            delete attachment;
            continue;
        }
        if (attaches && !finished && pMix <= 0.5f) continue;
        if (attachment == nullptr)
        {
            if (simulation.bodySegment(segmentName(0, finger)) == nullptr) continue;
            attachment = new SkeletonAttachment(attachmentName(finger), segmentName(0, finger), 0, 0, joints[0], joints[1], 0.0f);
        }

        // gets there slowly
        const float progress = attaches && !finished ? 2.0f * pMix - 1.0f : 1.0f;
        attachment->setStiffness(progress * progress * progress);
    }
}

void
HandScene::buildScene()
{
    restoreCreatures(fingerCount() + 1);
    for (const auto& settings : mSettings.creatureSettings()) CreatureSettingsManager::get().store(settings.first, settings.second);
    applyState(0, 0, 1.0f);
}
