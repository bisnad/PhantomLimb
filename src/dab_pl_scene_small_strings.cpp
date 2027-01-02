/** \file dab_pl_scene_small_strings.cpp
*/

#include "dab_pl_scene_small_strings.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_skeleton_attachment.h"

using namespace dab;
using namespace dab::pl;

namespace
{

std::string attachmentName(int pIndex) { return "skelAttachment" + std::to_string(pIndex); }

} // namespace

std::vector<SceneSettings::SpecialKey>
SmallStringsScene::specialKeys() const
{
    using Type = SceneSettings::SpecialKey::Type;
    return { { "Height" }, { "FreeMass" }, { "Joint", Type::Text }, { "Attached", Type::Switch }, { "PersonActive", Type::Switch }, { "Swims", Type::Switch } };
}

void
SmallStringsScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const bool finished = pMix >= 1.0f;
    const bool swims = mSettings.on("Swims", pToState);
    mSettings.applyState(pFromState, pToState, pMix);

    for (int index = 0; index < creatureCount() && finished; ++index)
    {
        if (simulation.bodySegment(segmentName(index, 0)) == nullptr) continue; // can be removed with OSC commands
        CreatureSettingsManager::get().apply(mSettings.states()[pToState].mCreatureSettings, "creature" + std::to_string(index));
    }
    mSettings.applySegments(pFromState, pToState, pMix, finished); // replaces a part of the settings

    for (int index = 0; index < creatureCount(); ++index)
    {
        BodySegment* segments[3];
        bool complete = true;
        for (int i = 0; i < 3; ++i) complete = (segments[i] = simulation.bodySegment(segmentName(index, i))) != nullptr && complete;
        if (!complete) continue;

        for (BodySegment* segment : segments)
        {
            for (MotorNeuron* motor : segment->motorNeurons())
            {
                if (dynamic_cast<DirMotor*>(motor) != nullptr) motor->setEffectScale(swims && finished ? 1.0f : 0.0f);
            }
        }

        // the ends of a string are fixed above each other
        MassPoint* ends[2] = { segments[0]->massPoint(0), segments[2]->springs().back()->massPoint2() };
        for (int i = 0; i < 2; ++i)
        {
            if (swims)
            {
                if (finished) ends[i]->setMass(mSettings.number("FreeMass"));
                continue;
            }
            const Vectorf<3> home = creaturePosition(index) + Vectorf<3>(0.0f, i == 1 ? mSettings.number("Height") : 0.0f, 0.0f);
            ends[i]->setMass(0.0f);
            ends[i]->setPosition(ends[i]->position() + (home - ends[i]->position()) * pMix); // can have swum away
        }

        if (mSettings.on("PersonActive", pToState)) simulation.addBoundaryAssignment(segmentName(index, 1), trackBoundaryName(0));
        else simulation.removeBoundaryAssignment(segmentName(index, 1), trackBoundaryName(0));

        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(index));
        if (!mSettings.on("Attached", pToState)) delete attachment;
        else
        {
            if (attachment == nullptr) attachment = new SkeletonAttachment(attachmentName(index), segmentName(index, 0), 2, 0, mSettings.texts("Joint")[0]);
            attachment->setStiffness(mSettings.on("Attached", pFromState) ? 1.0f : pMix * pMix * pMix); // gets there slowly
        }
    }
}

void
SmallStringsScene::buildScene()
{
    restoreCreatures(3);
    for (BodySegment* segment : BodySimulation::get().bodySegments())
    {
        // the length depends on the state
        for (MotorNeuron* motor : segment->motorNeurons())
        {
            if (dynamic_cast<LengthMotor*>(motor) != nullptr) motor->setEffectScale(0.0f);
        }
    }

    for (const auto& settings : mSettings.creatureSettings()) CreatureSettingsManager::get().store(settings.first, settings.second);
    applyState(0, 0, 1.0f);
}
