/** \file dab_pl_scene_small_strings.cpp
*/

#include "dab_pl_scene_small_strings.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

struct SmallStringsState
{
    const char* mName;
    float mFadeTime;
    bool mHead; ///< attached to the head
    bool mPerson; ///< the outline of the person has an effect
    bool mSwims; ///< the ends are free, and the motors have an effect
    float mLength; ///< of each spring in the middle segment. The springs of the other segments have no length
    float mDirStiffness; ///< of the middle segment
    float mEndLengthStiffness; ///< of the segments at the ends
    float mEndDirStiffness;
    float mAlpha; ///< of the middle segment
    float mEndAlpha;
    bool mCollisions;
    bool mInside; ///< the strings stay inside of the person
    float mRepulsionDistance;
    float mRepulsionAmount;
    float mDamping;
    float mPropulsion;
    float mViscosity;
};

// from the control patch of this scene ("Scene11_SmallStrings_control", states 1 to 10)
const SmallStringsState sStates[] = {
    { "point", 1.0f, true, false, false, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, true, true, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f },
    { "two points", 1.0f, false, true, false, 0.0f, 0.0f, 0.0153f, 1.0f, 1.0f, 0.0f, true, true, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f },
    { "filling", 1.0f, false, true, false, 0.00721f, 0.0f, 1.0f, 1.0f, 0.568f, 0.0f, true, true, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f },
    { "strings", 4.0f, false, true, false, 0.00327f, 0.0f, 0.0379f, 1.0f, 0.549f, 0.617f, true, true, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f },
    { "no interaction", 4.0f, false, true, false, 0.000126f, 0.0f, 1.0f, 1.0f, 0.575f, 0.618f, false, false, 0.0057f, 0.0f, 0.1f, 0.0f, 0.0f },
    { "slight repulsion", 1.0f, false, true, false, 0.000126f, 0.0f, 1.0f, 1.0f, 0.575f, 0.618f, false, false, 0.0057f, 0.0004f, 0.1f, 0.0f, 0.0f },
    { "strong repulsion", 1.0f, false, true, false, 0.00276f, 0.0f, 0.0476f, 1.0f, 0.575f, 0.618f, true, false, 0.012f, 0.1f, 0.1f, 0.0f, 0.0f },
    { "curly", 2.0f, false, true, false, 0.00967f, 0.0f, 0.0476f, 1.0f, 0.549f, 0.618f, true, false, 0.012f, 0.1056f, 0.1f, 0.0f, 0.0f },
    { "moving strings", 2.0f, false, true, false, 0.01132f, 0.0522f, 0.964f, 0.409f, 0.506f, 0.618f, true, false, 0.012f, 0.114f, 0.1f, 0.1657f, 0.12f },
    { "creatures", 2.0f, false, false, true, 0.01132f, 0.0522f, 0.964f, 0.409f, 0.506f, 0.341f, true, false, 0.012f, 0.114f, 0.035f, 0.2228f, 0.2112f } };

// "settings0" and following. The evolved files of the original scene are lost. These are poles from a similar evolution.
const char* const sSettingsFiles[] = {
    "poles/pole.json",
    "poles/Generation1_Phenotype7_Handpicked.json",
    "poles/Generation0_Phenotype9_Handpicked.json",
    "poles/Generation100_Phenotype7.json",
    "poles/Generation64_Phenotype16.json" };

const char* const sCreatureSettings = "settings2"; // as in the patch

std::string creatureName(int pIndex) { return "creature" + std::to_string(pIndex); }
std::string attachmentName(int pIndex) { return "skelAttachment" + std::to_string(pIndex); }

/// Where the ends of a string are fixed.
Vectorf<3> home(int pIndex, bool pLowerEnd)
{
    return Vectorf<3>(0.4f + 0.2f * pIndex / (SmallStringsScene::stringCount() - 1), pLowerEnd ? 1.07f : 1.0f, 0.0f);
}

} // namespace

int SmallStringsScene::stateCount() const { return static_cast<int>(sizeof(sStates) / sizeof(sStates[0])); }
std::string SmallStringsScene::stateName(int pState) const { return sStates[pState].mName; }
float SmallStringsScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }

float
SmallStringsScene::segmentAlpha(const std::string& pSegmentName, int pState) const
{
    const std::string ending = "_segment1";
    const bool middle = pSegmentName.size() > ending.size() && pSegmentName.compare(pSegmentName.size() - ending.size(), ending.size(), ending) == 0;
    return middle ? sStates[pState].mAlpha : sStates[pState].mEndAlpha;
}

void
SmallStringsScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const SmallStringsState& from = sStates[pFromState];
    const SmallStringsState& to = sStates[pToState];
    const auto mix = [pMix](float pFrom, float pTo) { return pFrom + (pTo - pFrom) * pMix; };
    // as in the original software, something is switched on at the end of the fade, and switched off at the beginning
    const auto both = [pMix](bool pFrom, bool pTo) { return pMix >= 1.0f ? pTo : pMix <= 0.0f ? pFrom : pFrom && pTo; };

    SpringSimulation::get().setDamping(mix(from.mDamping, to.mDamping));
    SpringSimulation::get().setPropulsionScale(mix(from.mPropulsion, to.mPropulsion));
    SpringSimulation::get().setViscosityScale(mix(from.mViscosity, to.mViscosity));

    for (int index = 0; index < 10; ++index)
    {
        Boundary* boundary = simulation.boundary(trackBoundaryName(index));
        if (boundary == nullptr) continue;

        boundary->setCollisionActive(both(from.mCollisions, to.mCollisions));
        boundary->setOuterBoundary(both(from.mInside, to.mInside));
        boundary->setRepulsionActive(true);
        boundary->setRepulsionDistance(mix(from.mRepulsionDistance, to.mRepulsionDistance));
        boundary->setRepulsionAmount(mix(from.mRepulsionAmount, to.mRepulsionAmount));
    }

    for (int index = 0; index < stringCount(); ++index)
    {
        BodySegment* segments[3];
        bool complete = true;
        for (int i = 0; i < 3; ++i) complete = (segments[i] = simulation.bodySegment(segmentName(index, i))) != nullptr && complete;
        if (!complete) continue; // creatures can be removed with OSC commands

        if (pMix >= 1.0f) CreatureSettingsManager::get().apply(to.mSwims ? sCreatureSettings : "settings0", creatureName(index));

        for (int i = 0; i < 3; ++i)
        {
            BodySegment& segment = *segments[i];
            const bool middle = i == 1;
            segment.setSpringLength(-1, middle ? mix(from.mLength, to.mLength) : 0.0f);
            segment.setSpringLengthStiffness(-1, middle ? 2.0f : mix(from.mEndLengthStiffness, to.mEndLengthStiffness));
            segment.setSpringDirStiffness(-1, middle ? mix(from.mDirStiffness, to.mDirStiffness) : mix(from.mEndDirStiffness, to.mEndDirStiffness));
            segment.setSpringDamping(-1, middle ? 0.0194f : 0.3f);
            for (MotorNeuron* motor : segment.motorNeurons())
            {
                if (dynamic_cast<DirMotor*>(motor) != nullptr) motor->setEffectScale(to.mSwims && pMix >= 1.0f ? 1.0f : 0.0f);
            }
        }

        MassPoint* ends[2] = { segments[0]->massPoint(0), segments[2]->springs().back()->massPoint2() };
        for (int i = 0; i < 2; ++i)
        {
            if (to.mSwims)
            {
                if (pMix >= 1.0f) ends[i]->setMass(0.1f);
                continue;
            }
            ends[i]->setMass(0.0f);
            ends[i]->setPosition(ends[i]->position() + (home(index, i == 1) - ends[i]->position()) * pMix); // can have swum away
        }

        if (to.mPerson) simulation.addBoundaryAssignment(segmentName(index, 1), trackBoundaryName(0));
        else simulation.removeBoundaryAssignment(segmentName(index, 1), trackBoundaryName(0));

        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(index));
        if (!to.mHead) delete attachment;
        else
        {
            if (attachment == nullptr) attachment = new SkeletonAttachment(attachmentName(index), segmentName(index, 0), 2, 0, "Head");
            attachment->setStiffness(from.mHead ? 1.0f : pMix * pMix * pMix); // gets there slowly
        }
    }
}

void
SmallStringsScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    tools.restoreSimulation(pDataFolder + "/simulations/softSim2.json");

    addTrackBoundaries(true);

    // they have no effect, but can be switched on with OSC commands
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setWrapActive(true);
    stage.setRepulsionAmount(0.0001f);
    simulation.addBoundary(stage);
    Boundary front = stageBoundary("boundary1", 0.0f, 1.0f);
    front.setRepulsionDistance(0.2f);
    front.setRepulsionAmount(0.2f);
    simulation.addBoundary(front);
    Boundary back = stageBoundary("boundary2", 1.0f, 2.0f);
    back.setActive(false);
    simulation.addBoundary(back);

    for (int index = 0; index < stringCount(); ++index)
    {
        tools.restoreCreature(pDataFolder + "/creatures/" + sSettingsFiles[0], creatureName(index), home(index, false), Vectorf<3>::UnitX(), 0.0001f);
        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
            if (segment == nullptr || segment->springs().size() < 2) throw SerializeException("the strings need a pole with three segments");

            // the length depends on the state
            for (MotorNeuron* motor : segment->motorNeurons())
            {
                if (dynamic_cast<LengthMotor*>(motor) != nullptr) motor->setEffectScale(0.0f);
            }
        }
        simulation.addBoundaryAssignment(segmentName(index, 1), "boundary1");
    }

    int index = 0;
    for (const char* file : sSettingsFiles) CreatureSettingsManager::get().store("settings" + std::to_string(index++), pDataFolder + "/creatures/" + file);

    applyState(0, 0, 1.0f);
}
