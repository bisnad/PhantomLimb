/** \file dab_pl_scene_jelly.cpp
*/

#include "dab_pl_scene_jelly.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sCreature = "creature0";

std::string attachmentName(int pTentacle) { return "skelAttachment" + std::to_string(pTentacle + 1); }

/// Each part keeps one spring, and the tentacles at its end. The last one has two springs.
void breakSpine()
{
    BodySimulation& simulation = BodySimulation::get();
    for (int part = 1; part < JellyScene::spinePartCount(); ++part)
    {
        BodySegment* segment = simulation.bodySegment(JellyScene::spineName(part - 1));
        if (segment == nullptr || simulation.bodySegment(JellyScene::spineName(part)) != nullptr) continue;
        if (segment->fracture(1, JellyScene::spineName(part)) != nullptr) simulation.addBoundaryAssignment(JellyScene::spineName(part), "boundary1");
    }
}

void joinSpine()
{
    BodySimulation& simulation = BodySimulation::get();
    for (int part = JellyScene::spinePartCount() - 1; part > 0; --part)
    {
        BodySegment* segment = simulation.bodySegment(JellyScene::spineName(part - 1));
        BodySegment* next = simulation.bodySegment(JellyScene::spineName(part));
        if (segment != nullptr && next != nullptr) segment->join(next);
    }
}

} // namespace

std::vector<SceneSettings::SpecialKey>
JellyScene::specialKeys() const
{
    using Type = SceneSettings::SpecialKey::Type;
    return { { "Joints", Type::Text, 2 }, { "Broken", Type::Switch }, { "Attached", Type::Switch } };
}

std::string JellyScene::tentacleName(int pIndex) { return sCreature + "_sideSegment_" + std::to_string(pIndex + 1); }

std::string
JellyScene::spineName(int pPart)
{
    const std::string name = sCreature + "_centerSegment";
    return pPart == 0 ? name : name + "_" + std::to_string(pPart);
}

void
JellyScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    mSettings.applyState(pFromState, pToState, pMix);
    mSettings.applySegments(pFromState, pToState, pMix);

    if (mSettings.on("Broken", pToState)) breakSpine();
    else joinSpine();

    const bool attached = mSettings.on("Attached", pToState);
    const std::vector<std::string>& joints = mSettings.texts("Joints", pToState);
    for (int tentacle = 0; tentacle < tentacleCount(); ++tentacle)
    {
        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(tentacle));
        if (attachment != nullptr && (!attached || attachment->joint1() != joints[0] || attachment->joint2() != joints[1]))
        {
            delete attachment;
            attachment = nullptr;
        }
        if (!attached || simulation.bodySegment(tentacleName(tentacle)) == nullptr) continue;

        // the second spring is attached, the first one still connects the spine
        if (attachment == nullptr) attachment = new SkeletonAttachment(attachmentName(tentacle), tentacleName(tentacle), 1, 0, joints[0], joints[1], 0.0f);
        attachment->setStiffness(pFromState == pToState ? 1.0f : pMix * pMix * pMix); // gets there slowly
    }
}

void
JellyScene::buildScene()
{
    restoreCreatures(0);
    if (BodySimulation::get().bodySegment(spineName()) == nullptr) throw SerializeException("the jellyfish has no spine");
    for (const BodySegment* segment : BodySimulation::get().bodySegments()) straighten(*segment); // in the file, all tentacles are still at the same place

    // the patch moved the creature here. Before, the center depended on the wrong places of the tentacles
    const std::vector<MassPoint*>& points = SpringSimulation::get().massPoints();
    Vectorf<3> center = Vectorf<3>::Zero();
    for (const MassPoint* point : points) center += point->position() / static_cast<float>(points.size());
    for (MassPoint* point : points) point->setPosition(point->position() + creaturePosition(0) - center);
    SpringSimulation::get().update();

    applyState(0, 0, 1.0f);
}
