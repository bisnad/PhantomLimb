/** \file dab_pl_scene_letters.cpp
*/

#include "dab_pl_scene_letters.h"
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

struct LettersState
{
    const char* mName;
    float mFadeTime;
    bool mFirst; ///< the first letter is visible
    bool mOthers;
    bool mTop; ///< the first letter is in its place in the second row
    float mLength; ///< maximum for the motors
};

// from the control patch of this scene ("Scene10_Letters", and the states 1 to 5 in "Scene10_Letters_control.xml")
const LettersState sStates[] = {
    { "first letter", 1.0f, true, false, false, 0.58f },
    { "letter moves up", 5.0f, true, false, true, 0.58f },
    { "all letters", 4.0f, true, true, true, 0.58f },
    { "small letters", 20.0f, true, true, true, 0.01f },
    { "gone", 5.0f, false, false, true, 0.01f } };

const int sFirstLetter = 7;
const float sBoxWidth = 0.1f;
const float sBoxHeight = 0.2f;

std::string creatureName(int pLetter) { return "creature" + std::to_string(pLetter); }

/// The upper left corner of a box.
Vectorf<2> boxCorner(int pLetter, bool pTop)
{
    if (pLetter == sFirstLetter && !pTop) return Vectorf<2>(1.603f, 1.283f);
    return Vectorf<2>(1.15f + 0.2f * (pLetter % 4), pLetter < 4 ? 0.1f : 0.4f);
}

std::vector<Vectorf<2>> boxVertices(const Vectorf<2>& pCorner)
{
    return { pCorner, pCorner + Vectorf<2>(sBoxWidth, 0.0f), pCorner + Vectorf<2>(sBoxWidth, sBoxHeight), pCorner + Vectorf<2>(0.0f, sBoxHeight) };
}

} // namespace

int LettersScene::stateCount() const { return static_cast<int>(sizeof(sStates) / sizeof(sStates[0])); }
std::string LettersScene::stateName(int pState) const { return sStates[pState].mName; }
float LettersScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }

float
LettersScene::segmentAlpha(const std::string& pSegmentName, int pState) const
{
    const std::string first = creatureName(sFirstLetter) + "_";
    const bool isFirst = pSegmentName.compare(0, first.size(), first) == 0;
    return (isFirst ? sStates[pState].mFirst : sStates[pState].mOthers) ? 1.0f : 0.0f;
}

// the original lines were about five times thinner than in other scenes, and vanished in the end
float LettersScene::widthScale(int pState) const { return sStates[pState].mFirst ? 0.3f : 0.0f; }

void
LettersScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    const LettersState& from = sStates[pFromState];
    const LettersState& to = sStates[pToState];

    const float length = from.mLength + (to.mLength - from.mLength) * pMix;
    for (BodySegment* segment : simulation.bodySegments()) setMaxMotorLength(*segment, length);

    Boundary* box = simulation.boundary(boxName(sFirstLetter));
    if (box != nullptr)
    {
        const Vectorf<2> start = boxCorner(sFirstLetter, from.mTop);
        box->setVertices(boxVertices(start + (boxCorner(sFirstLetter, to.mTop) - start) * pMix));
    }
}

void
LettersScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();
    SpringSimulation& springs = SpringSimulation::get();

    // values from the presets of the control patch, which are the same in all states
    tools.restoreSimulation(pDataFolder + "/simulations/softSim2.json");
    simulation.setSpringSimStepCount(5);
    simulation.setSpringSimStepSize(0.02f);
    springs.setDamping(0.0f);
    springs.setPropulsionScale(1.0f);
    springs.setViscosityScale(0.1645f);

    addTrackBoundaries(true);

    // they have no effect, but can be switched on with OSC commands
    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setActive(false);
    stage.setWrapActive(true);
    simulation.addBoundary(stage);
    for (int half = 0; half < 2; ++half)
    {
        Boundary boundary = stageBoundary("boundary" + std::to_string(half + 1), static_cast<float>(half), half + 1.0f);
        boundary.setActive(false);
        boundary.setWrapActive(true);
        simulation.addBoundary(boundary);
    }

    for (int letter = 0; letter < letterCount(); ++letter)
    {
        const Vectorf<2> corner = boxCorner(letter, sStates[0].mTop);
        Boundary box = stageBoundary(boxName(letter), 0.0f, 1.0f);
        box.setVertices(boxVertices(corner));
        box.setCollisionActive(true);
        box.setDepth(0.0f, 0.02f); // flat, so that the letters are easy to see
        simulation.addBoundary(box);

        const Vectorf<3> center(corner.x() + 0.5f * sBoxWidth, corner.y() + 0.5f * sBoxHeight, 0.0f);
        tools.restoreCreature(pDataFolder + "/creatures/stars/Generation48_Phenotype0.json", creatureName(letter), center, Vectorf<3>::UnitX(), 0.1f); // fits into the box
        for (BodySegment* segment : simulation.bodySegments())
        {
            if (segment->name().compare(0, creatureName(letter).size() + 1, creatureName(letter) + "_") != 0) continue;

            segment->setSpringLengthStiffness(-1, 0.6097f);
            segment->setSpringDirStiffness(-1, 0.2637f);
            for (MotorNeuron* motor : segment->motorNeurons())
            {
                LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
                if (lengthMotor != nullptr) lengthMotor->setMinLength(0.0f);
            }
            simulation.addBoundaryAssignment(segment->name(), boxName(letter));
        }
    }

    applyState(0, 0, 1.0f);
}
