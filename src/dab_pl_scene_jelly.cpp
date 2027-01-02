/** \file dab_pl_scene_jelly.cpp
*/

#include "dab_pl_scene_jelly.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

struct JellyState
{
    const char* mName;
    float mFadeTime;
    bool mBroken;
    const char* mJoint1; ///< the tentacles continue the bone between these joints, nullptr: they are free
    const char* mJoint2;
    float mDamping;
    float mPropulsion;
    float mViscosity;
};

// From the control patch of this scene ("Scene9_Jelly_control"). It doesn't say which foot and hand.
const JellyState sStates[] = {
    { "jellyfish", 1.0f, false, nullptr, nullptr, 0.1006f, 0.1f, 0.1f },
    { "broken", 0.5f, true, nullptr, nullptr, 0.2458f, 0.4032f, 0.1419f },
    { "foot", 1.0f, true, "LeftKnee", "LeftFoot", 0.2458f, 0.4032f, 0.1419f },
    { "hand", 1.0f, true, "LeftElbow", "LeftHand", 0.2458f, 0.4032f, 0.1419f },
    { "head", 1.0f, true, "Neck", "Head", 0.2458f, 0.4032f, 0.1419f } };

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

int JellyScene::stateCount() const { return static_cast<int>(sizeof(sStates) / sizeof(sStates[0])); }
std::string JellyScene::stateName(int pState) const { return sStates[pState].mName; }
float JellyScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }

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
    SpringSimulation& springSimulation = SpringSimulation::get();
    const JellyState& from = sStates[pFromState];
    const JellyState& to = sStates[pToState];

    const auto value = [pMix](float pFrom, float pTo) { return pFrom + (pTo - pFrom) * pMix; };
    springSimulation.setDamping(value(from.mDamping, to.mDamping));
    springSimulation.setPropulsionScale(value(from.mPropulsion, to.mPropulsion));
    springSimulation.setViscosityScale(value(from.mViscosity, to.mViscosity));

    if (to.mBroken) breakSpine();
    else joinSpine();

    for (int tentacle = 0; tentacle < tentacleCount(); ++tentacle)
    {
        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(tentacle));
        if (attachment != nullptr && (to.mJoint2 == nullptr || attachment->joint2() != to.mJoint2))
        {
            delete attachment;
            attachment = nullptr;
        }
        if (to.mJoint2 == nullptr || simulation.bodySegment(tentacleName(tentacle)) == nullptr) continue;

        // the second spring is attached, the first one still connects the spine
        if (attachment == nullptr) attachment = new SkeletonAttachment(attachmentName(tentacle), tentacleName(tentacle), 1, 0, to.mJoint1, to.mJoint2, 0.0f);
        attachment->setStiffness(pFromState == pToState ? 1.0f : pMix * pMix * pMix); // gets there slowly
    }
}

void
JellyScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    tools.restoreSimulation(pDataFolder + "/simulations/softSwimSim.json");

    addTrackBoundaries(false);

    for (int index = 0; index < 3; ++index)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(index), index == 2 ? 1.0f : 0.0f, index == 1 ? 1.0f : width());
        boundary.setCollisionActive(true);
        boundary.setRepulsionActive(true);
        boundary.setRepulsionDistance(0.001f);
        boundary.setRepulsionAmount(0.0f);
        simulation.addBoundary(boundary);
    }

    // the size is larger than in the file
    tools.restoreCreature(pDataFolder + "/creatures/jellies/Jelly.json", sCreature, Vectorf<3>(0.5f, 0.5f, 0.0f), Vectorf<3>::UnitY(), 1.5f);
    if (simulation.bodySegment(spineName()) == nullptr) throw SerializeException("the jellyfish has no spine");
    for (BodySegment* segment : simulation.bodySegments())
    {
        segment->setSpringDirStiffness(-1, 0.27f);
        straighten(*segment); // in the file, all tentacles are still at the same place
        simulation.addBoundaryAssignment(segment->name(), "boundary1");
    }

    // the patch moved the creature here. Before, the center depended on the wrong places of the tentacles
    const std::vector<MassPoint*>& points = SpringSimulation::get().massPoints();
    Vectorf<3> center = Vectorf<3>::Zero();
    for (const MassPoint* point : points) center += point->position() / static_cast<float>(points.size());
    for (MassPoint* point : points) point->setPosition(point->position() + Vectorf<3>(0.5f, 0.5f, 0.0f) - center);
    SpringSimulation::get().update();

    applyState(0, 0, 1.0f);
}
