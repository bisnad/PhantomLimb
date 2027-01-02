/** \file dab_pl_scene_humanoid.cpp
*/

#include "dab_pl_scene_humanoid.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sCreature = "creature0";

// The values are from the control patch of this scene ("Scene19_Humanoid_control").

const int sSegmentCount = 5; // spine, left arm, right arm, left leg, right leg
const int sSpringCount = 4;

const float sLengths[sSegmentCount][sSpringCount] = {
    { 0.03f, 0.03f, 0.1f, 0.1f },
    { 0.04f, 0.1f, 0.1f, 0.01f },
    { 0.04f, 0.1f, 0.1f, 0.01f },
    { 0.03f, 0.11f, 0.11f, 0.03f },
    { 0.03f, 0.11f, 0.11f, 0.03f } };

// Springs grow one after the other, and the limbs after the spine. In seconds.
const float sSpineGrowTimes[sSpringCount] = { 0.5f, 0.5f, 1.0f, 1.0f };
const float sLimbGrowTime = 1.0f;
const float sSpineGrowTime = 3.0f;
const float sGrowTime = sSpineGrowTime + sSpringCount * sLimbGrowTime;

struct Attachment
{
    int mSegment;
    unsigned int mMassPoint;
    const char* mJoint;
};

const Attachment sAttachments[] = {
    { 0, 0, "Head" }, { 0, 2, "Neck" }, { 0, 3, "Torso" },
    { 1, 1, "LeftShoulder" }, { 1, 2, "LeftElbow" }, { 1, 3, "LeftHand" },
    { 2, 1, "RightShoulder" }, { 2, 2, "RightElbow" }, { 2, 3, "RightHand" },
    { 3, 1, "LeftHip" }, { 3, 2, "LeftKnee" }, { 3, 3, "LeftFoot" },
    { 4, 1, "RightHip" }, { 4, 2, "RightKnee" }, { 4, 3, "RightFoot" } };

struct HumanoidState
{
    const char* mName;
    float mFadeTime;
    int mSettings;
    bool mGrown;
    bool mAttached; ///< to the joints of the dancer
    bool mSwims;
};

const HumanoidState sStates[] = {
    { "seed", 1.0f, 0, false, false, false },
    { "growing", sGrowTime, 0, true, false, false },
    { "dancer", 2.0f, 0, true, true, false },
    { "calm", 2.0f, 1, true, false, true },
    { "lively", 2.0f, 2, true, false, true },
    { "wild", 2.0f, 3, true, false, true } };

// "settings0" and following. The evolved files of the original scene are lost. These are humanoids from another evolution.
const char* const sSettingsFiles[] = {
    "humanoid_base_soft.json",
    "Generation7_Phenotype4_Handpicked.json",
    "Generation9_Phenotype5_Handpicked.json",
    "Generation5_Phenotype25_Handpicked.json" };

std::string settingsName(int pIndex) { return "settings" + std::to_string(pIndex); }

/// How much of its length a spring has after pTime seconds of growth.
float grown(int pSegment, int pSpring, float pTime)
{
    float duration = sLimbGrowTime;
    float start = sSpineGrowTime + pSpring * sLimbGrowTime;
    if (pSegment == 0)
    {
        duration = sSpineGrowTimes[pSpring];
        start = 0.0f;
        for (int spring = 0; spring < pSpring; ++spring) start += sSpineGrowTimes[spring];
    }

    return std::max(0.0f, std::min(1.0f, (pTime - start) / duration));
}

void setLengths(float pGrowTime)
{
    for (int segmentIndex = 0; segmentIndex < sSegmentCount; ++segmentIndex)
    {
        const BodySegment* segment = BodySimulation::get().bodySegment(sCreature + "_segment" + std::to_string(segmentIndex));
        if (segment == nullptr) continue;
        for (MotorNeuron* motor : segment->motorNeurons())
        {
            LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
            if (lengthMotor == nullptr) continue;
            const auto& springs = segment->springs();
            const int spring = static_cast<int>(std::find(springs.begin(), springs.end(), lengthMotor->spring()) - springs.begin());
            if (spring >= sSpringCount) continue;

            // nearly no influence of the neuron
            lengthMotor->setMinLength(sLengths[segmentIndex][spring] * grown(segmentIndex, spring, pGrowTime));
            lengthMotor->setMaxLength(lengthMotor->minLength() + 0.001f);
        }
    }
}

/// Turns the preferred direction of the first spring by 180 degrees around the z axis.
void turnUpsideDown()
{
    const auto turn = [](const Vectorf<3>& pDirection) { return Vectorf<3>(-pDirection.x(), -pDirection.y(), pDirection.z()); };
    const BodySegment* spine = BodySimulation::get().bodySegment(sCreature + "_segment0");
    const DirSpring* first = spine->springs().front();
    for (MotorNeuron* motor : spine->motorNeurons())
    {
        DirMotor* dirMotor = dynamic_cast<DirMotor*>(motor);
        if (dirMotor == nullptr || dirMotor->spring() != first) continue;
        dirMotor->setMinDirection(turn(dirMotor->minDirection()));
        dirMotor->setMaxDirection(turn(dirMotor->maxDirection()));
    }
    for (SensorNeuron* sensor : spine->sensorNeurons())
    {
        DirSensor* dirSensor = dynamic_cast<DirSensor*>(sensor);
        if (dirSensor == nullptr || dirSensor->spring() != first) continue;
        dirSensor->setMinDirection(turn(dirSensor->minDirection()));
        dirSensor->setMaxDirection(turn(dirSensor->maxDirection()));
    }
}

/// Moves the ends of very short springs to where the springs want them. Otherwise, joints can overtake each other during
/// growth, and a spring that points exactly backwards would stay like this. The movements are too small to be visible.
void straightenShortSprings()
{
    for (int segmentIndex = 0; segmentIndex < sSegmentCount; ++segmentIndex)
    {
        const BodySegment* segment = BodySimulation::get().bodySegment(sCreature + "_segment" + std::to_string(segmentIndex));
        if (segment == nullptr) continue;
        for (MotorNeuron* motor : segment->motorNeurons()) motor->update(); // springs can still have older directions and lengths
        for (DirSpring* spring : segment->springs())
        {
            if (spring->restLength() > 0.01f) continue;

            spring->update(); // the direction depends on the spring before
            spring->massPoint2()->setPosition(spring->massPoint1()->position() + spring->worldRestDir() * spring->restLength());
            spring->massPoint2()->setVelocity(spring->massPoint1()->velocity());
            spring->update();
        }
    }
}

} // namespace

int HumanoidScene::stateCount() const { return static_cast<int>(sizeof(sStates) / sizeof(sStates[0])); }
std::string HumanoidScene::stateName(int pState) const { return sStates[pState].mName; }
float HumanoidScene::fadeTime(int pState) const { return sStates[pState].mFadeTime; }

int HumanoidScene::attachmentCount() { return static_cast<int>(sizeof(sAttachments) / sizeof(sAttachments[0])); }
std::string HumanoidScene::attachmentName(int pIndex) { return std::string("skelAttachment_") + sAttachments[pIndex].mJoint; }

void
HumanoidScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    if (simulation.bodySegment(segmentName(0, 0)) == nullptr) return; // can be removed with OSC commands
    const HumanoidState& from = sStates[pFromState];
    const HumanoidState& to = sStates[pToState];

    const float swim = (from.mSwims ? 1.0f - pMix : 0.0f) + (to.mSwims ? pMix : 0.0f);
    const auto value = [swim](float pStill, float pSwimming) { return pStill + (pSwimming - pStill) * swim; };
    simulation.setSpringSimStepSize(value(0.05f, 0.02f));
    SpringSimulation::get().setPropulsionScale(value(0.0f, 0.2003f));
    SpringSimulation::get().setViscosityScale(value(0.0f, 0.0552f));
    Boundary* front = simulation.boundary("boundary1");
    if (front != nullptr)
    {
        front->setRepulsionDistance(value(0.1f, 0.22f));
        front->setRepulsionAmount(value(0.01f, 0.002f));
    }

    CreatureSettingsManager::get().apply(settingsName(from.mSettings), settingsName(to.mSettings), sCreature, pMix);

    // shrinks in the opposite order
    const float progress = from.mGrown == to.mGrown ? (to.mGrown ? 1.0f : 0.0f) : (to.mGrown ? pMix : 1.0f - pMix);
    setLengths(progress * sGrowTime);
    if (to.mGrown && !from.mGrown) straightenShortSprings();

    for (int index = 0; index < attachmentCount(); ++index)
    {
        SkeletonAttachment* attachment = simulation.skeletonAttachment(attachmentName(index));
        if (!to.mAttached)
        {
            delete attachment;
            continue;
        }

        const Attachment& values = sAttachments[index];
        if (attachment == nullptr)
        {
            if (simulation.bodySegment(segmentName(0, values.mSegment)) == nullptr) continue;
            attachment = new SkeletonAttachment(attachmentName(index), segmentName(0, values.mSegment), values.mMassPoint, 0, values.mJoint);
        }
        attachment->setStiffness(from.mAttached ? 1.0f : pMix * pMix * pMix); // gets there slowly
    }
}

void
HumanoidScene::buildScene(const std::string& pDataFolder) const
{
    BodySimulation& simulation = BodySimulation::get();
    SerializeTools& tools = SerializeTools::get();

    tools.restoreSimulation(pDataFolder + "/ultrastiffNoSwim.json");
    SpringSimulation::get().setDamping(0.115f);
    simulation.setSpringSimStepCount(100);

    addTrackBoundaries(true);

    Boundary stage = stageBoundary("boundary0", 0.0f, width());
    stage.setActive(false);
    simulation.addBoundary(stage);
    Boundary front = stageBoundary("boundary1", 0.0f, 1.0f);
    front.setCollisionActive(true);
    front.setRepulsionActive(true);
    front.setDepth(0.0f, 0.01f);
    simulation.addBoundary(front);
    Boundary back = stageBoundary("boundary2", 1.0f, 2.0f);
    back.setActive(false);
    simulation.addBoundary(back);

    const std::string folder = pDataFolder + "/humanoids/";
    tools.restoreCreature(folder + sSettingsFiles[0], sCreature, Vectorf<3>(0.5f, 0.55f, 0.0f), Vectorf<3>::UnitY(), 0.01f);
    for (int segmentIndex = 0; segmentIndex < sSegmentCount; ++segmentIndex)
    {
        BodySegment* segment = simulation.bodySegment(segmentName(0, segmentIndex));
        if (segment == nullptr) throw SerializeException("the humanoid needs five segments");
        segment->setSpringDamping(-1, 0.05f);
        segment->setSpringDirStiffness(-1, 0.2f);
        segment->setSpringLengthStiffness(-1, 1.0f); // with the 0.1 of the file, joints overtake each other during growth
        simulation.addBoundaryAssignment(segment->name(), "boundary1");
    }

    // all settings get the same size. The creatures in the files stand on their heads, because y points downwards
    CreatureSettingsManager& settings = CreatureSettingsManager::get();
    turnUpsideDown();
    setLengths(sGrowTime);
    settings.storeCreature(settingsName(0), sCreature);
    for (int index = 1; index < static_cast<int>(sizeof(sSettingsFiles) / sizeof(sSettingsFiles[0])); ++index)
    {
        settings.store(settingsName(index), folder + sSettingsFiles[index]);
        settings.apply(settingsName(index), sCreature);
        turnUpsideDown();
        setLengths(sGrowTime);
        settings.storeCreature(settingsName(index), sCreature);
    }

    applyState(0, 0, 1.0f);
}
