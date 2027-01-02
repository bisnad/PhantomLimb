/** \file dab_pl_scene_pole_dance.cpp
*/

#include "dab_pl_scene_pole_dance.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_skeleton_attachment.h"

using namespace dab;
using namespace dab::pl;

std::vector<SceneSettings::SpecialKey>
PoleDanceScene::specialKeys() const
{
    return { { "StartJoints", SceneSettings::SpecialKey::Type::Text, -1 }, { "EndJoints", SceneSettings::SpecialKey::Type::Text, -1 } };
}

void
PoleDanceScene::applyState(int pFromState, int pToState, float pMix) const
{
    mSettings.applyState(pFromState, pToState, pMix);

    const std::string& from = mSettings.states()[pFromState].mCreatureSettings;
    const std::string& to = mSettings.states()[pToState].mCreatureSettings;
    for (int index = 0; index < creatureCount(); ++index)
    {
        const std::string creature = "creature" + std::to_string(index);
        if (BodySimulation::get().bodySegment(segmentName(index, 0)) == nullptr) continue; // can be removed with OSC commands

        if (pMix >= 1.0f) CreatureSettingsManager::get().apply(to, creature);
        else CreatureSettingsManager::get().apply(from, to, creature, pMix);
    }
}

void
PoleDanceScene::buildScene()
{
    const size_t count = static_cast<size_t>(creatureCount());
    if (mSettings.texts("StartJoints").size() != count || mSettings.texts("EndJoints").size() != count)
    {
        throw SerializeException("scenes/" + fileName() + ": StartJoints and EndJoints must have one value for each creature");
    }
    restoreCreatures(3);

    for (BodySegment* segment : BodySimulation::get().bodySegments())
    {
        for (DirSpring* spring : segment->springs()) spring->setRestDir(Vectorf<3>::UnitX());
    }

    for (int index = 0; index < creatureCount(); ++index)
    {
        // the first segment connects the joints, and the middle one continues in the same direction
        const std::string first = segmentName(index, 0);
        const std::string name = "skelAttachment";
        const unsigned int lastPoint = static_cast<unsigned int>(BodySimulation::get().bodySegment(first)->springs().size());
        new SkeletonAttachment(name + std::to_string(3 * index), first, 0, 0, startJoint(index));
        new SkeletonAttachment(name + std::to_string(3 * index + 1), first, lastPoint, 0, endJoint(index));
        new SkeletonAttachment(name + std::to_string(3 * index + 2), segmentName(index, 1), 0, 0, startJoint(index), endJoint(index), 0.0f);
    }

    CreatureSettingsManager& manager = CreatureSettingsManager::get();
    manager.storeCreature("settings0", "creature0"); // with the values of the scene
    for (const auto& settings : mSettings.creatureSettings()) manager.store(settings.first, settings.second);
}
