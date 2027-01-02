/** \file dab_pl_scene_strings.cpp
*/

#include "dab_pl_scene_strings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

struct SegmentState
{
    float mLength; ///< of each spring
    float mLengthStiffness;
    float mDirStiffness;
    float mDamping;
};

struct StringsState
{
    const char* mName;
    float mFadeTime;
    SegmentState mSegments[3]; ///< the long one is in the middle
    bool mCollisions;
    bool mInside; ///< the strings stay inside of the persons
    float mRepulsionDistance;
    float mRepulsionAmount;
    float mGravity; ///< downwards
};

// from the control patch of this scene ("Scene8_Strings_control" and the states 1 to 5 in "Scene8_Strings_v2_control.xml")
const StringsState sStates[] = {
    { "straight", 4.0f, { { 0.0f, 1.0f, 1.0f, 0.3f }, { 0.0f, 0.157f, 0.0f, 0.3f }, { 0.0f, 1.0f, 1.0f, 0.3f } },
        false, false, 0.0085f, 0.0015f, 0.0f },
    { "floating", 4.0f, { { 0.0f, 0.0452f, 1.0f, 0.3f }, { 0.0168f, 1.0f, 0.0f, 0.3f }, { 0.00045f, 0.0419f, 1.0f, 0.3f } },
        true, false, 0.01f, 0.0239f, 0.0f },
    { "lifted up", 4.0f, { { 0.153f, 0.0948f, 0.697f, 0.3f }, { 0.0616f, 1.0f, 0.0f, 0.3f }, { 0.127f, 0.0463f, 0.701f, 0.3f } },
        true, false, 0.0095f, 0.016f, 0.0f },
    { "amoeba", 0.05f, { { 0.458f, 0.194f, 0.0935f, 0.3f }, { 0.126f, 1.0f, 0.0f, 0.3f }, { 1.019f, 0.0548f, 0.106f, 0.3f } },
        true, true, 0.0085f, 0.0002f, 0.0f },
    { "falling", 0.5f, { { 0.458f, 0.0f, 0.0f, 0.3f }, { 0.126f, 0.0f, 0.0f, 0.3f }, { 1.155f, 0.0f, 0.0f, 0.03f } },
        true, true, 0.0085f, 0.0002f, 0.001f } };

} // namespace

std::string StringsScene::stateName(int pState) const { return sStates[pState].mName; }
float StringsScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }

void
StringsScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const StringsState& from = sStates[pFromState];
    const StringsState& to = sStates[pToState];
    const auto mix = [pMix](float pFrom, float pTo) { return pFrom + (pTo - pFrom) * pMix; };
    // as in the original software, something is switched on at the end of the fade, and switched off at the beginning
    const auto both = [pMix](bool pFrom, bool pTo) { return pMix >= 1.0f ? pTo : pMix <= 0.0f ? pFrom : pFrom && pTo; };

    for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
    {
        const SegmentState& segmentFrom = from.mSegments[segmentIndex];
        const SegmentState& segmentTo = to.mSegments[segmentIndex];
        for (int index = 0; index < 2 * stringCount(); ++index)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
            if (segment == nullptr) continue; // creatures can be removed with OSC commands

            segment->setSpringLength(-1, mix(segmentFrom.mLength, segmentTo.mLength));
            segment->setSpringLengthStiffness(-1, mix(segmentFrom.mLengthStiffness, segmentTo.mLengthStiffness));
            segment->setSpringDirStiffness(-1, mix(segmentFrom.mDirStiffness, segmentTo.mDirStiffness));
            segment->setSpringDamping(-1, mix(segmentFrom.mDamping, segmentTo.mDamping));
        }
    }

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

    SpringSimulation::get().setGravity(Vectorf<3>(0.0f, mix(from.mGravity, to.mGravity), 0.0f));
}

void
StringsScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    // The original file "hairSim.json" is lost. An older version of this scene used this one.
    tools.restoreSimulation(pDataFolder + "/simulations/ultrastiffNoSwim.json");

    addTrackBoundaries(true);

    // they have no effect, but can be switched on with OSC commands
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setActive(false);
    stage.setWrapActive(true);
    stage.setRepulsionAmount(0.0001f);
    simulation.addBoundary(stage);
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setRepulsionDistance(0.02f);
        simulation.addBoundary(boundary);
    }

    const int count = 2 * stringCount();
    for (int index = 0; index < count; ++index)
    {
        const int half = index / stringCount();
        const float x = half + 0.05f + 0.9f * (index % stringCount()) / (stringCount() - 1);
        tools.restoreCreature(pDataFolder + "/creatures/poles/pole.json", "creature" + std::to_string(index), Vectorf<3>(x, 0.0f, 0.0f), Vectorf<3>::UnitY(), 1.0f);

        for (int segmentIndex = 0; segmentIndex < 3; ++segmentIndex)
        {
            BodySegment* segment = simulation.bodySegment(segmentName(index, segmentIndex));
            if (segment == nullptr || segment->springs().empty()) throw SerializeException("the strings need a pole with three segments");

            // the length depends on the state
            for (MotorNeuron* motor : segment->motorNeurons())
            {
                if (dynamic_cast<LengthMotor*>(motor) != nullptr) motor->setEffectScale(0.0f);
            }
        }

        // both ends are fixed, and the lower one is pulled down
        simulation.bodySegment(segmentName(index, 0))->massPoint(0)->setMass(0.0f);
        const BodySegment* last = simulation.bodySegment(segmentName(index, 2));
        MassPoint* end = last->springs().back()->massPoint2();
        end->setMass(0.0f);
        end->setPosition(end->position() + Vectorf<3>(0.0f, 2.0f, 0.0f));

        simulation.addBoundaryAssignment(segmentName(index, 1), trackBoundaryName(5 * half));
    }

    applyState(0, 0, 1.0f);
}
